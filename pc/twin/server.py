"""孪生对外服务：一个可以被真机替换的 ESP32。

它做三件与固件完全相同的事：
  1. 在 0.0.0.0:8888 收臂指令（字节级同一套解析，见 wire.py）；
  2. 30 Hz 跑固件控制循环（plant.py），遥测 100 ms 发 239.255.42.99:4211 与最近对端；
  3. 每秒发一次 hello 到 4209/4211，让 control_center 的网页能发现它。

所以「仿真」和「真机」的差别只在 IP：把 control_center / servo_driver_node /
RUA 适配层的目标地址从真机 IP 改成 127.0.0.1，其余一行不改。

另外开一个只读 HTTP（默认 8899）给人看：
  /            MJPEG 实时画面（默认总览相机，可切 Astra）
  /stream.mjpg       总览相机 MJPEG
  /stream_astra.mjpg Astra 机器人视角 MJPEG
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

from twin import ASTRA, OVERVIEW, Twin, TwinRuntime

MULTICAST_GROUP = '239.255.42.99'
TELEMETRY_PORT = 4211
DISCOVERY_PORT = 4209
CONTROL_PORT = 8888
CHASSIS_CONTROL_PORT = 4210


class TwinService:
    def __init__(self, scene=None, port=CONTROL_PORT, physics=True, chassis_enabled=True,
                 mirror_from=None):
        default_scene = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'scene.json')
        self.mirror_from = mirror_from
        self.mirror_packets = 0
        self.mirror_at = 0.0
        # 镜像模式只显示真机：不做接触求解（物理会把姿态拖成别的样子），
        # 不接收指令（控制入口只有真机那一个），也不再冒充第二台臂发遥测。
        if mirror_from:
            physics = False
            chassis_enabled = False
        self.twin = Twin(scene_path=scene or default_scene, physics=physics,
                         drop_objects=bool(mirror_from))
        if mirror_from:
            self.socket = _join_telemetry()
        else:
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
        self.runtime = TwinRuntime(self.twin, None if mirror_from else self.socket,
                                   self.chassis_socket, chassis_enabled)
        self.telemetry = None
        self.running = False
        self.last_telemetry_ms = 0.0
        self.last_discovery_ms = 0.0
        self.frames = 0
        self.latest_jpeg = b''
        self.latest_astra_jpeg = b''
        self.state_cache = {}
        self._capture_request = None
        self._capture_lock = threading.Lock()
        self._reset_request = None
        self._reset_lock = threading.Lock()

    # ---- 主循环 ----
    def run(self):
        self.running = True
        if self.mirror_from:
            print('twin 镜像真机 %s：只收遥测显示，不收指令、不发遥测'
                  % self.mirror_from, flush=True)
        else:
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
                if self.mirror_from:
                    self._service_mirror()
                else:
                    if now_ms - self.last_telemetry_ms >= 100.0:
                        self._publish_telemetry()
                        self.last_telemetry_ms = now_ms
                    if now_ms - self.last_discovery_ms >= 1000.0:
                        self._publish_hello()
                        self.last_discovery_ms = now_ms
                self._service_viewer()
                self._service_capture()
                self._service_reset()
                self.frames += 1
                next_at += period
                delay = next_at - time.monotonic()
                if delay > 0:
                    time.sleep(delay)
                else:
                    next_at = time.monotonic()
        finally:
            self.twin.close()

    def _service_mirror(self):
        """把真机上报的姿态搬进孪生。只收不发：不回包、不发遥测、不发 hello。

        只认 mirror_from 这台真机的包——同一组播组里可能还有别的设备在发 joint_state
        （比如另一台孪生），混进来就又变成「状态对不上」。
        """
        while True:
            try:
                payload, peer = self.socket.recvfrom(4096)
            except BlockingIOError:
                return
            except (ConnectionResetError, ConnectionAbortedError):
                return
            if peer[0] != self.mirror_from:
                continue
            try:
                message = json.loads(payload)
            except ValueError:
                continue
            if message.get('type') != 'joint_state':
                continue
            with self.twin.lock:
                self.twin.plant.mirror_to(message['current_deg'],
                                           message.get('min_angle_deg'), message.get('max_angle_deg'))
            self.mirror_packets += 1
            self.mirror_at = time.monotonic()

    def _service_viewer(self):
        self.latest_jpeg = _jpeg(self.twin.overview(640, 480, camera=OVERVIEW))
        self.latest_astra_jpeg = _jpeg(self.twin.overview(640, 480, camera=ASTRA))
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
        if self.mirror_from:
            state['mirror'] = dict(source=self.mirror_from, packets=self.mirror_packets,
                                   age_s=(round(time.monotonic() - self.mirror_at, 2)
                                          if self.mirror_at else None))
        self.state_cache = state

    def _service_capture(self):
        with self._capture_lock:
            request = self._capture_request
            self._capture_request = None
        if request is None:
            return
        camera, include_depth, box, event = request
        try:
            box['result'] = self.twin.capture(camera, include_depth=include_depth)
        except Exception as error:
            box['error'] = str(error)
        event.set()

    def _service_reset(self):
        with self._reset_lock:
            request = self._reset_request
            self._reset_request = None
        if request is None:
            return
        box, event = request
        try:
            self.twin.reset()
            box['ok'] = True
        except Exception as error:
            box['error'] = str(error)
        event.set()

    def request_reset(self, timeout=5.0):
        """复位到一个干净场景：每次对话触发演示前调用，保证从初始状态开始。"""
        box, event = {}, threading.Event()
        with self._reset_lock:
            self._reset_request = (box, event)
        event.wait(timeout)
        if 'error' in box:
            raise RuntimeError(box['error'])
        if 'ok' not in box:
            raise TimeoutError('孪生主循环没有响应 reset 请求')

    def request_capture(self, camera, include_depth=True, timeout=5.0):
        box, event = {}, threading.Event()
        with self._capture_lock:
            self._capture_request = (camera, include_depth, box, event)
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


_LIVE_PAGE = """<!doctype html>
<html lang="zh"><head><meta charset="utf-8"><title>机械臂实时演示</title>
<style>
 body{margin:0;background:#0d1117;color:#e6edf3;font:14px/1.5 -apple-system,Segoe UI,sans-serif}
 .wrap{display:flex;gap:12px;padding:12px;flex-wrap:wrap}
 .video{flex:1 1 640px;min-width:480px}
 .video img{width:100%;border-radius:8px;background:#000;display:block}
 .side{flex:0 1 300px;background:#161b22;border:1px solid #30363d;border-radius:8px;padding:16px}
 h1{font-size:17px;margin:0 0 12px}
 .row{display:flex;justify-content:space-between;padding:5px 0;border-bottom:1px solid #21262d}
 .row span:last-child{font-variant-numeric:tabular-nums;color:#79c0ff}
 .hint{margin-top:14px;color:#8b949e;font-size:12px}
 b{color:#7ee787}
 .tabs{display:flex;gap:6px;margin-bottom:8px}
 .tabs button{flex:1;padding:7px;background:#21262d;color:#c9d1d9;border:1px solid #30363d;
  border-radius:6px;cursor:pointer;font-size:13px}
 .tabs button.on{background:#1f6feb;color:#fff;border-color:#1f6feb}
</style></head><body>
<div class="wrap">
 <div class="video">
  <div class="tabs">
   <button id="b0" class="on" onclick="view(0)">总览相机</button>
   <button id="b1" onclick="view(1)">Astra 相机（机器人眼睛）</button>
  </div>
  <img id="cam" src="/snapshot.jpg?camera=overview">
 </div>
 <div class="side">
  <h1>机械臂 · 实时演示</h1>
  <div class="row"><span>状态</span><span id="st">连接中…</span></div>
  <div class="row"><span>使能</span><span id="en">—</span></div>
  <div class="row"><span>帧数</span><span id="fr">—</span></div>
  <div class="row"><span>物体高度</span><span id="ob">—</span></div>
  <div class="row"><span>夹爪角 J5</span><span id="j5">—</span></div>
  <div class="hint">在左侧对话框说「抓起那个块」即可演示。每轮自动从初始状态开始。</div>
 </div>
</div>
<script>
let cam=0;
function view(i){
 cam=i;
 document.getElementById('b0').className = i ? '' : 'on';
 document.getElementById('b1').className = i ? 'on' : '';
}
// 单帧拉取：普通 JPEG <img> 刷新，任何内置浏览器都能渲染，不依赖 MJPEG 流解析
setInterval(function(){
 const img=document.getElementById('cam');
 img.src=(cam ? '/snapshot.jpg?camera=astra' : '/snapshot.jpg?camera=overview')+'&t='+Date.now();
},200);
async function tick(){try{
 const s=await (await fetch('/state')).json();
 const deg=(s.current_deg||[]); const ob=s.objects&&s.objects.block;
 document.getElementById('st').textContent='运行中';
 document.getElementById('en').textContent=s.output_enabled?'已使能':'未使能';
 document.getElementById('fr').textContent=s.frames||0;
 document.getElementById('ob').textContent=ob?(ob[2]*1000).toFixed(1)+' mm':'—';
 document.getElementById('j5').textContent=(deg[4]!==undefined?deg[4].toFixed(1):'—')+'°';
}catch(e){document.getElementById('st').textContent='离线';}
}
setInterval(tick,500);tick();
</script></body></html>"""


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
                page = _LIVE_PAGE.encode('utf-8')
                self._send(200, page, 'text/html; charset=utf-8')
            elif self.path == '/reset':
                service.request_reset()
                self._send(200, b'{"ok":true}', 'application/json')
            elif self.path == '/state':
                self._send(200, json.dumps(service.state_cache, ensure_ascii=False).encode('utf-8'),
                           'application/json')
            elif self.path.startswith('/capture'):
                from urllib.parse import parse_qs, urlparse
                query = parse_qs(urlparse(self.path).query)
                camera = (query.get('camera') or ['astra'])[0] or 'astra'
                include_depth = (query.get('depth') or ['1'])[0].lower() not in ('0', 'false', 'no')
                capture = service.request_capture(camera, include_depth=include_depth)
                buffer = io.BytesIO()
                payload = dict(
                    rgb=capture['rgb'],
                    K=capture['intrinsic_K'],
                    T_world_from_optical=capture['T_world_from_optical'],
                    T_base_from_optical=capture['T_base_from_optical'],
                    calibration_id=np.array(capture['calibration_id']),
                    camera=np.array(capture['camera']),
                    captured_at=np.float64(capture['captured_at']),
                    capture_clock=np.array(capture.get('capture_clock', 'host_wall_clock')),
                    depth_rendered=np.bool_(capture['depth_m'] is not None))
                if capture['depth_m'] is not None:
                    payload['depth_m'] = capture['depth_m']
                np.savez_compressed(buffer, **payload)
                self._send(200, buffer.getvalue(), 'application/octet-stream')
            elif self.path.startswith('/snapshot.jpg'):
                astra = 'camera=astra' in self.path
                frame = service.latest_astra_jpeg if astra else service.latest_jpeg
                if not frame:
                    frame = _jpeg(np.zeros((480, 640, 3), dtype=np.uint8))
                self.send_response(200)
                self.send_header('Content-Type', 'image/jpeg')
                self.send_header('Cache-Control', 'no-store, no-cache, must-revalidate')
                self.send_header('Pragma', 'no-cache')
                self.send_header('Content-Length', str(len(frame)))
                self.end_headers()
                self.wfile.write(frame)
            elif self.path in ('/stream.mjpg', '/stream_astra.mjpg'):
                astra = self.path == '/stream_astra.mjpg'
                self.send_response(200)
                self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
                self.end_headers()
                try:
                    while service.running:
                        frame = service.latest_astra_jpeg if astra else service.latest_jpeg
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


def _join_telemetry(group=MULTICAST_GROUP, port=TELEMETRY_PORT):
    """只读加入臂遥测组播（与固件 control.rs 的遥测出口同一个组）。"""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(('', port))
    sock.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP,
                    socket.inet_aton(group) + socket.inet_aton('0.0.0.0'))
    sock.setblocking(False)
    return sock


def main(argv=None):
    parser = argparse.ArgumentParser(description='ESP 机械臂数字孪生（UDP 8888 同协议）')
    parser.add_argument('--port', type=int, default=CONTROL_PORT)
    parser.add_argument('--view-port', type=int, default=8899)
    parser.add_argument('--scene', default=None)
    parser.add_argument('--no-physics', action='store_true', help='只跑几何与固件逻辑，不做接触/重力')
    parser.add_argument('--disable-chassis', action='store_true',
                        help='屏蔽底盘执行：仍收 AUT1，但不驱动车身（任务 T 反证用）')
    parser.add_argument('--mirror-from', default=None, metavar='IP',
                        help='镜像这台真机：跟随它的遥测姿态显示，不收指令、不发遥测')
    args = parser.parse_args(argv)

    service = TwinService(args.scene, args.port, physics=not args.no_physics,
                          chassis_enabled=not args.disable_chassis, mirror_from=args.mirror_from)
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
