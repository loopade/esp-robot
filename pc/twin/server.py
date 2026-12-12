"""孪生对外服务：一个可以被真机替换的 ESP32。

它做三件与固件完全相同的事：
  1. 在 0.0.0.0:8888 收臂指令（字节级同一套解析，见 wire.py）；
  2. 30 Hz 跑固件控制循环（plant.py），遥测 100 ms 发 239.255.42.99:4211 与最近对端；
  3. 每秒发一次 hello 到 4209/4211，让 control_center 的网页能发现它。

所以「仿真」和「真机」的差别只在 IP：把 control_center / servo_driver_node /
RUA 适配层的目标地址从真机 IP 改成 127.0.0.1，其余一行不改。

另外开一个只读 HTTP（默认 8899）给人看：
  /            MJPEG 实时画面（总览相机）
  /state       遥测 + 跟踪误差
  /capture     Astra 视角的 RGB-D（npz，含 K 与 T_world_from_optical）

线程约束：MuJoCo 的渲染上下文是线程绑定的，所以**所有** engine 调用都只在主循环
线程里发生；HTTP 线程只读缓存、或投递请求等主循环回填。
"""
from __future__ import annotations

import argparse
import io
import json
import os
import socket
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np

from twin import Twin, TwinRuntime

MULTICAST_GROUP = '239.255.42.99'
TELEMETRY_PORT = 4211
DISCOVERY_PORT = 4209
CONTROL_PORT = 8888
CHASSIS_CONTROL_PORT = 4210


class TwinService:
    def __init__(self, scene=None, port=CONTROL_PORT, physics=True, chassis_enabled=True):
        default_scene = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'scene.json')
        self.twin = Twin(scene_path=scene or default_scene, physics=physics)
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        self.socket.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, 1)
        self.socket.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_LOOP, 1)
        self.socket.bind(('0.0.0.0', port))
        self.socket.setblocking(False)
        self.port = port
        self.chassis_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.chassis_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.chassis_socket.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_LOOP, 1)
        self.chassis_socket.bind(('0.0.0.0', CHASSIS_CONTROL_PORT))
        self.chassis_socket.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP,
                                       socket.inet_aton(MULTICAST_GROUP) + socket.inet_aton('0.0.0.0'))
        self.chassis_socket.setblocking(False)
        self.runtime = TwinRuntime(self.twin, self.socket, self.chassis_socket, chassis_enabled)
        self.telemetry = None
        self.running = False
        self.last_telemetry_ms = 0.0
        self.last_discovery_ms = 0.0
        self.frames = 0
        self.latest_jpeg = b''
        self.state_cache = {}
        self._capture_request = None
        self._capture_lock = threading.Lock()

    # ---- 主循环 ----
    def run(self):
        self.running = True
        print('twin arm listening on udp://0.0.0.0:%d  chassis on udp://0.0.0.0:%d  enabled=%s'
              % (self.port, CHASSIS_CONTROL_PORT, self.runtime.chassis_enabled), flush=True)
        period = 0.033
        next_at = time.monotonic()
        try:
            while self.running:
                cycle_started = time.monotonic()
                now_ms = cycle_started * 1000.0
                self.telemetry = self.runtime.step_once(now_ms)
                self.twin.plant.note_cycle((time.monotonic() - cycle_started) * 1000.0)
                if now_ms - self.last_telemetry_ms >= 100.0:
                    self._publish_telemetry()
                    self.last_telemetry_ms = now_ms
                if now_ms - self.last_discovery_ms >= 1000.0:
                    self._publish_hello()
                    self.last_discovery_ms = now_ms
                self._service_viewer()
                self._service_capture()
                self.frames += 1
                next_at += period
                delay = next_at - time.monotonic()
                if delay > 0:
                    time.sleep(delay)
                else:
                    next_at = time.monotonic()
        finally:
            self.twin.close()

    def _service_viewer(self):
        self.latest_jpeg = _jpeg(self.twin.overview(640, 480))
        state = dict(self.telemetry or {})
        state['chassis'] = self.twin.chassis.telemetry()
        position, yaw = self.twin.base_pose()
        state['base_pose'] = dict(position=[round(float(v), 4) for v in position],
                                  yaw_deg=round(float(np.degrees(yaw)), 3))
        state['tracking_error_deg'] = self.twin.tracking_error_deg()
        state['objects'] = {name: [round(float(v), 4) for v in position]
                            for name, position in self.twin.object_poses().items()}
        state['stats'] = self.runtime.stats
        state['frames'] = self.frames
        self.state_cache = state

    def _service_capture(self):
        with self._capture_lock:
            request = self._capture_request
            self._capture_request = None
        if request is None:
            return
        camera, box, event = request
        try:
            box['result'] = self.twin.capture(camera)
        except Exception as error:
            box['error'] = str(error)
        event.set()

    def request_capture(self, camera, timeout=5.0):
        box, event = {}, threading.Event()
        with self._capture_lock:
            self._capture_request = (camera, box, event)
        event.wait(timeout)
        if 'error' in box:
            raise RuntimeError(box['error'])
        if 'result' not in box:
            raise TimeoutError('孪生主循环没有响应 capture 请求')
        return box['result']

    def _publish_telemetry(self):
        payload = json.dumps(self.telemetry, separators=(',', ':')).encode('utf-8')
        self._send(payload, (MULTICAST_GROUP, TELEMETRY_PORT))
        if self.runtime.peer_fresh():
            self._send(payload, self.runtime.peer)

    def _publish_hello(self):
        hello = json.dumps({'type': 'hello', 'device': 'arm', 'name': 'arm-twin',
                            'control_port': self.port}, separators=(',', ':')).encode('utf-8')
        for port in (DISCOVERY_PORT, TELEMETRY_PORT):
            self._send(hello, (MULTICAST_GROUP, port))

    def _send(self, payload, address):
        try:
            self.socket.sendto(payload, address)
        except OSError:
            # UDP 发送失败不该有任何后果；真机固件的 sendto 也会这样返回错误码然后继续。
            pass

    def stop(self):
        self.running = False


def _jpeg(image, quality=80):
    ok, buffer = cv2.imencode('.jpg', cv2.cvtColor(image, cv2.COLOR_RGB2BGR),
                              [int(cv2.IMWRITE_JPEG_QUALITY), quality])
    return buffer.tobytes() if ok else b''


def make_http(service, port):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def log_message(self, *_args):
            pass

        def _send(self, code, body, content_type):
            self.send_response(code)
            self.send_header('Content-Type', content_type)
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == '/':
                page = ('<html><body style="margin:0;background:#111">'
                        '<img src="/stream.mjpg" style="width:100%;max-width:960px">'
                        '</body></html>').encode('utf-8')
                self._send(200, page, 'text/html; charset=utf-8')
            elif self.path == '/state':
                self._send(200, json.dumps(service.state_cache, ensure_ascii=False).encode('utf-8'),
                           'application/json')
            elif self.path.startswith('/capture'):
                camera = 'astra'
                if '?' in self.path:
                    camera = self.path.split('?', 1)[1].split('=')[-1] or 'astra'
                capture = service.request_capture(camera)
                buffer = io.BytesIO()
                np.savez_compressed(
                    buffer, rgb=capture['rgb'], depth_m=capture['depth_m'],
                    K=capture['intrinsic_K'], T_world_from_optical=capture['T_world_from_optical'],
                    calibration_id=np.array(capture['calibration_id']),
                    camera=np.array(capture['camera']))
                self._send(200, buffer.getvalue(), 'application/octet-stream')
            elif self.path == '/stream.mjpg':
                self.send_response(200)
                self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
                self.end_headers()
                try:
                    while service.running:
                        frame = service.latest_jpeg
                        if frame:
                            self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\n'
                                             b'Content-Length: ' + str(len(frame)).encode() + b'\r\n\r\n')
                            self.wfile.write(frame)
                            self.wfile.write(b'\r\n')
                        time.sleep(0.1)
                except (BrokenPipeError, ConnectionResetError):
                    pass
            else:
                self._send(404, b'not found', 'text/plain')

    return ThreadingHTTPServer(('127.0.0.1', port), Handler)


def main(argv=None):
    parser = argparse.ArgumentParser(description='ESP 机械臂数字孪生（UDP 8888 同协议）')
    parser.add_argument('--port', type=int, default=CONTROL_PORT)
    parser.add_argument('--view-port', type=int, default=8899)
    parser.add_argument('--scene', default=None)
    parser.add_argument('--no-physics', action='store_true', help='只跑几何与固件逻辑，不做接触/重力')
    parser.add_argument('--disable-chassis', action='store_true',
                        help='屏蔽底盘执行：仍收 AUT1，但不驱动车身（任务 T 反证用）')
    args = parser.parse_args(argv)

    service = TwinService(args.scene, args.port, physics=not args.no_physics,
                          chassis_enabled=not args.disable_chassis)
    server = make_http(service, args.view_port)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print('viewer  http://127.0.0.1:%d' % args.view_port, flush=True)
    try:
        service.run()
    except KeyboardInterrupt:
        pass
    finally:
        service.stop()
        server.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
