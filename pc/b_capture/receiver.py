"""接收 S22+ Goose Capture 的 esp_bcapture_v1 流，录制为 observation.py 可回放会话。

协议与操作见同目录 README.md。默认输出符合 pc/rua_esp/observation.py 的
esp_observation_session_v1：manifest.json + frames/*.png + frames/*.npy。
可选同时写 TUM 格式供 J（RTAB-Map）使用。

    python pc/b_capture/receiver.py --out A:/Develop/esp-robot/.workbuddy/tmp/b_run01
"""
from __future__ import annotations

import argparse
import datetime
import hashlib
import http.server
import json
import os
import shutil
import signal
import socket
import struct
import sys
import threading
import time
import zlib

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, '..', '..'))
DEFAULT_CALIBRATION = os.path.join(ROOT, 'pc', 'calibration', 'astra_pro_plus_060F.json')
SESSION_SCHEMA = 'esp_observation_session_v1'
WIRE_SCHEMA = 'esp_bcapture_v1'
DISCOVERY_GROUP = '239.255.42.99'  # 复用项目既有 IPv4 多播组（chassis/README.md 第 6 节）
DISCOVERY_PORT = 4212              # 独立于 4210 指令与 4211 遥测/发现，避免污染控制台设备列表
PREVIEW_PORT = 8897                # 本地预览/控制 HTTP；8899 归孪生服务，见 CONTROL_BASELINE.md 第 3 节
MAGIC = b'ESPB'
HEADER_STRUCT = struct.Struct('>4sI')  # magic, header_len
CRC_STRUCT = struct.Struct('>I')


def recv_exact(conn, n):
    buf = bytearray()
    while len(buf) < n:
        part = conn.recv(n - len(buf))
        if not part:
            return None
        buf.extend(part)
    return bytes(buf)


def read_message(conn):
    """读一条 esp_bcapture_v1 消息；失步时按 MAGIC 重新对齐。"""
    while True:
        prefix = recv_exact(conn, HEADER_STRUCT.size)
        if prefix is None:
            return None
        magic, header_len = HEADER_STRUCT.unpack(prefix)
        if magic != MAGIC:
            # 丢弃到下一个 MAGIC（最多 64 KiB 防止无界扫描）
            scan = bytearray(prefix[1:])
            while len(scan) < 65536:
                b = conn.recv(1)
                if not b:
                    return None
                scan.extend(b)
                if scan.endswith(MAGIC[:1]) and len(scan) >= 4 and scan[-4:] == MAGIC:
                    break
            continue
        if header_len <= 0 or header_len > 65536:
            raise ValueError('非法 header_len: %d' % header_len)
        head_bytes = recv_exact(conn, header_len)
        if head_bytes is None:
            return None
        header = json.loads(head_bytes.decode('utf-8'))
        payload_len = int(header.get('payload_len', 0))
        if payload_len < 0 or payload_len > 64 * 1024 * 1024:
            raise ValueError('非法 payload_len: %d' % payload_len)
        payload = recv_exact(conn, payload_len) if payload_len else b''
        if payload is None:
            return None
        crc_bytes = recv_exact(conn, CRC_STRUCT.size)
        if crc_bytes is None:
            return None
        crc = CRC_STRUCT.unpack(crc_bytes)[0]
        calc = zlib.crc32(head_bytes + payload) & 0xFFFFFFFF
        if crc != calc:
            raise ValueError('CRC32 不符: 期望 %08x 实际 %08x' % (crc, calc))
        return header, payload


def opencv_distortion(raw):
    """SDK 8 元组 [k1,k2,k3,k4,k5,k6,p1,p2] → OpenCV [k1,k2,p1,p2,k3(,k4,k5,k6)]。"""
    k1, k2, k3, k4, k5, k6, p1, p2 = raw
    if k4 == k5 == k6 == 0:
        return [k1, k2, p1, p2, k3]
    return [k1, k2, p1, p2, k3, k4, k5, k6]


class SessionWriter:
    def __init__(self, out_dir, calibration, depth_mirror_mode='auto', tum=False):
        self.out_dir = os.path.abspath(out_dir)
        if os.path.exists(self.out_dir) and os.listdir(self.out_dir):
            raise FileExistsError('录制目录必须为空或不存在: %s' % self.out_dir)
        os.makedirs(os.path.join(self.out_dir, 'frames'), exist_ok=True)
        if tum:
            os.makedirs(os.path.join(self.out_dir, 'rgb'), exist_ok=True)
            os.makedirs(os.path.join(self.out_dir, 'depth'), exist_ok=True)
        with open(calibration, 'r', encoding='utf-8') as f:
            self.calib = json.load(f)
        self.calib_id = self.calib['calibration_id']
        c = self.calib['color']
        self.width, self.height = int(c['width']), int(c['height'])
        self.K = [[c['fx'], 0.0, c['cx']], [0.0, c['fy'], c['cy']], [0.0, 0.0, 1.0]]
        self.distortion = opencv_distortion(c['distortion'])
        self.depth_mirror_mode = depth_mirror_mode
        self.tum = tum
        self.frames = []
        self.telemetry = []
        self.hello = None
        self.stats = {'rgb_rx': 0, 'depth_rx': 0, 'pairs': 0, 'rgb_only': 0,
                      'reject': 0, 'pair_timeout': 0, 'telemetry': 0}
        self.started_at = None
        self.tum_rgb_lines = []
        self.tum_depth_lines = []
        self._last_manifest_write = 0
        self.bytes_written = 0

    def set_hello(self, header, payload):
        try:
            body = json.loads(payload.decode('utf-8')) if payload else {}
        except Exception:
            body = {}
        if not isinstance(body, dict) or not body:
            body = header.get('device') if isinstance(header.get('device'), dict) else {}
        self.hello = body
        self.stats['hello_session'] = header.get('session_id')
        self.stats['hello_device'] = body

    def _depth_mirror(self, header):
        if self.depth_mirror_mode in ('none', 'horizontal'):
            return self.depth_mirror_mode
        value = str(header.get('depth_mirror', 'unknown')).lower()
        return value if value in ('none', 'horizontal') else 'none'

    def decode_rgb(self, header, payload):
        if header.get('calibration_id') != self.calib_id:
            raise ValueError('RGB calibration_id 不符: %s' % header.get('calibration_id'))
        if int(header.get('width', 0)) != self.width or int(header.get('height', 0)) != self.height:
            raise ValueError('RGB 尺寸与标定不符: %sx%s' % (header.get('width'), header.get('height')))
        if header.get('encoding') != 'jpeg':
            raise ValueError('RGB 编码不支持: %s' % header.get('encoding'))
        rgb = cv2.imdecode(np.frombuffer(payload, dtype=np.uint8), cv2.IMREAD_COLOR)
        if rgb is None or rgb.shape[:2] != (self.height, self.width):
            raise ValueError('RGB JPEG 解码失败或尺寸不符')
        return np.ascontiguousarray(rgb[:, :, ::-1])  # BGR -> RGB

    def decode_depth(self, header, payload):
        width, height = int(header.get('width', 0)), int(header.get('height', 0))
        if width != self.width or height != self.height:
            raise ValueError('深度尺寸与彩色标定不符: %sx%s' % (width, height))
        if header.get('encoding') != 'u16le_zlib' or header.get('depth_units') != 'mm':
            raise ValueError('深度编码/单位不支持: %s / %s'
                             % (header.get('encoding'), header.get('depth_units')))
        raw = zlib.decompress(payload)
        if len(raw) != width * height * 2:
            raise ValueError('深度字节数不符: %d' % len(raw))
        u16 = np.frombuffer(raw, dtype='<u2').reshape((height, width))
        if self._depth_mirror(header) == 'horizontal':
            u16 = u16[:, ::-1]
        return u16.astype(np.float32) * 0.001  # mm -> m，uint16 值在 float32 中精确

    def write_pair(self, rgb, rgb_h, depth, depth_h, pair_delta_s=None, reason=None,
                   rgb_jpeg=None):
        idx = len(self.frames)
        stem = 'frame-%06d' % idx
        # 手机端已做 JPEG 编码：直接落原始 JPEG，避免解码后重新 PNG 编码造成 7 倍体积膨胀；
        # rgb_sha256 仍按解码后的 RGB 数组计算，回放证据口径不变。
        ext = 'jpg' if rgb_jpeg else 'png'
        rgb_rel = 'frames/%s.%s' % (stem, ext)
        if rgb_jpeg is not None:
            rgb_bytes = rgb_jpeg
        else:
            ok, buf = cv2.imencode('.png', rgb[:, :, ::-1])
            if not ok:
                raise RuntimeError('RGB PNG 编码失败')
            rgb_bytes = buf.tobytes()
        with open(os.path.join(self.out_dir, rgb_rel), 'wb') as f:
            f.write(rgb_bytes)
        self.bytes_written += len(rgb_bytes)
        depth_rel = None
        valid_ratio = None
        if depth is not None:
            depth_rel = 'frames/%s.npy' % stem
            depth_path = os.path.join(self.out_dir, depth_rel)
            with open(depth_path, 'wb') as f:
                np.save(f, depth.astype(np.float32, copy=False))
            self.bytes_written += os.path.getsize(depth_path)
            valid_ratio = float(np.count_nonzero(depth > 0)) / depth.size
        captured_at_ns = int(rgb_h.get('captured_at_ns', 0))
        if self.started_at is None:
            self.started_at = captured_at_ns
        meta = {
            'frame_id': 'phone-%06d' % idx,
            'rgb': rgb_rel, 'depth': depth_rel,
            'captured_at': (captured_at_ns - self.started_at) / 1e9,
            'capture_clock': 'phone_monotonic_elapsed_realtime',
            'intrinsic_K': self.K,
            'T_base_from_optical': None,
            'extrinsics_id': None,
            'extrinsics_status': 'missing',
            'calibration_id': self.calib_id,
            'calibration_mode': 'astra_color',
            'distortion': self.distortion,
            'camera': 'astra',
            'depth_rendered': False,
            'depth_units': 'm' if depth is not None else None,
            'rgb_sha256': hashlib.sha256(np.ascontiguousarray(rgb).tobytes()).hexdigest(),
            # 架构第 6 节要求的来源与时间信息
            'phone_captured_at_ns': captured_at_ns,
            'wall_clock_ms': rgb_h.get('wall_clock_ms'),
            'pc_received_perf_s': time.perf_counter(),
            'generation': rgb_h.get('generation'),
            'rgb_seq': rgb_h.get('seq'),
            'depth_seq': None if depth_h is None else depth_h.get('seq'),
            'device_clock_ns': None if depth_h is None else depth_h.get('device_clock_ns'),
            'pair_delta_s': pair_delta_s,
            'depth_mirror': None if depth_h is None else self._depth_mirror(depth_h),
            'depth_valid_ratio': valid_ratio,
            'depth_disabled_reason': reason,
        }
        self.frames.append(meta)
        if depth is not None:
            self.stats['pairs'] += 1
        else:
            self.stats['rgb_only'] += 1
        if self.tum:
            ts = '%.6f' % meta['captured_at']
            self.tum_rgb_lines.append('%s rgb/%s.%s\n' % (ts, ts, ext))
            # TUM 的 RGB 与 esp_observation_session_v1 的帧内容完全相同，
            # 同卷硬链接避免每帧重复写一份彩色图（不改变格式或路径约定）。
            os.link(os.path.join(self.out_dir, rgb_rel),
                    os.path.join(self.out_dir, 'rgb', '%s.%s' % (ts, ext)))
            if depth is not None:
                dep_tum = np.round(depth * 5000.0).astype(np.uint16)  # TUM: 5000 = 1 m
                self.tum_depth_lines.append('%s depth/%s.png\n' % (ts, ts))
                tum_depth_path = os.path.join(self.out_dir, 'depth', ts + '.png')
                cv2.imwrite(tum_depth_path, dep_tum)
                self.bytes_written += os.path.getsize(tum_depth_path)
        if len(self.frames) - self._last_manifest_write >= 10:
            self._write_manifest()
            self._last_manifest_write = len(self.frames)

    def write_telemetry(self, header, payload):
        try:
            values = json.loads(payload.decode('utf-8'))
        except Exception:
            return
        values['captured_at_ns'] = header.get('captured_at_ns')
        values['wall_clock_ms'] = header.get('wall_clock_ms')
        values['generation'] = header.get('generation')
        values['pc_received_perf_s'] = time.perf_counter()
        self.telemetry.append(values)
        with open(os.path.join(self.out_dir, 'telemetry.jsonl'), 'a', encoding='utf-8') as f:
            f.write(json.dumps(values, ensure_ascii=False) + '\n')
        self.stats['telemetry'] += 1

    def _write_manifest(self, pretty=False):
        manifest = {
            'schema': SESSION_SCHEMA,
            'session_id': (self.hello or {}).get('session_id')
                          or self.stats.get('hello_session')
                          or os.path.basename(self.out_dir),
            'recorded_at': time.time(),
            'source': {
                'kind': 'phone',
                'origin_kind': 'robot',
                'session_id': self.stats.get('hello_session'),
                'device': self.stats.get('hello_device'),
                'note': 'S22+ + Astra Pro Plus via esp_bcapture_v1 (B 任务真实环境采集)',
            },
            'depth_mirror_mode': self.depth_mirror_mode,
            'stats': self.stats,
            'frames': self.frames,
        }
        # 采集期写紧凑 JSON 降低每 10 帧重写整份清单的磁盘 I/O；收尾时再美化输出。
        with open(os.path.join(self.out_dir, 'manifest.json'), 'w', encoding='utf-8') as f:
            json.dump(manifest, f, ensure_ascii=False, indent=2 if pretty else None,
                      separators=None if pretty else (',', ':'))
        if pretty:
            with open(os.path.join(self.out_dir, 'telemetry.jsonl'), 'w', encoding='utf-8') as f:
                for item in self.telemetry:
                    f.write(json.dumps(item, ensure_ascii=False) + '\n')
        if self.tum:
            with open(os.path.join(self.out_dir, 'rgb.txt'), 'w', encoding='ascii') as f:
                f.writelines(self.tum_rgb_lines)
            with open(os.path.join(self.out_dir, 'depth.txt'), 'w', encoding='ascii') as f:
                f.writelines(self.tum_depth_lines)
            d = self.calib['depth']
            with open(os.path.join(self.out_dir, 'calib.yaml'), 'w', encoding='ascii') as f:
                f.write('%%YAML:1.0\n---\ncamera_name: %s\nimage_width: %d\nimage_height: %d\n'
                        'camera_matrix:\n   rows: 3\n   cols: 3\n'
                        '   data: [ %.6f, 0., %.6f, 0., %.6f, %.6f, 0., 0., 1. ]\n'
                        'local_transform:\n   rows: 3\n   cols: 4\n'
                        '   data: [ 0., 0., 1., 0., -1., 0., 0., 0., 0., -1., 0., 0. ]\n'
                        % (self.calib_id, self.width, self.height,
                           d['fx'], d['cx'], d['fy'], d['cy']))

    def finish(self):
        self._write_manifest(pretty=True)
        return self.stats


class CaptureBridge:
    """TCP 采集线程与本地预览/控制 HTTP 之间的共享状态。

    写会话目录只在 TCP 线程执行，HTTP 线程只读状态或投递命令，避免帧写入竞态。
    """
    def __init__(self, writer, calibration, depth_mirror, tum):
        self.lock = threading.Lock()
        self.writer = writer
        self.calibration = calibration
        self.depth_mirror = depth_mirror
        self.tum = tum
        self.conn = None
        self.remote_control = False
        self.capture_active = False
        self.latest_jpeg = None
        self.latest_at = 0.0
        self.latest_header = None
        self.pending_command = None

    def set_conn(self, conn):
        with self.lock:
            self.conn = conn
            if conn is None:
                self.remote_control = False
                self.capture_active = False

    def set_preview(self, jpeg, header):
        with self.lock:
            self.latest_jpeg = jpeg
            self.latest_at = time.monotonic()
            self.latest_header = header

    def set_hello(self, header, payload):
        try:
            device = json.loads(payload.decode('utf-8')) if payload else {}
        except Exception:
            device = {}
        with self.lock:
            self.remote_control = bool(device.get('remote_control'))
            self.capture_active = bool(device.get('capture_active'))

    def request(self, action):
        with self.lock:
            if action not in ('start', 'stop'):
                return False, 'action must be start or stop'
            if self.conn is None:
                return False, '手机未连接'
            if not self.remote_control:
                return False, '手机端不支持远程控制'
            self.pending_command = action
            return True, ''

    def take_command(self):
        with self.lock:
            cmd = self.pending_command
            self.pending_command = None
            return cmd

    def rotate_session(self):
        """远程开始时切换到一个新的空会话目录；首次开始可复用初始目录。"""
        current = self.writer
        if not current.frames and not current.hello:
            return current.out_dir
        current.finish()
        parent = os.path.dirname(os.path.abspath(current.out_dir))
        stamp = datetime.datetime.now().strftime('b-%Y%m%d-%H%M%S')
        candidate = os.path.join(parent, stamp)
        n = 2
        while os.path.exists(candidate):
            candidate = os.path.join(parent, '%s-%d' % (stamp, n))
            n += 1
        self.writer = SessionWriter(candidate, self.calibration,
                                    self.depth_mirror, self.tum)
        return self.writer.out_dir

    def status(self):
        with self.lock:
            w = self.writer
            age_ms = None if self.latest_jpeg is None else int((time.monotonic() - self.latest_at) * 1000)
            return {
                'available': True,
                'connected': self.conn is not None,
                'remote_control': self.remote_control,
                'capture_active': self.capture_active,
                'session_id': w.stats.get('hello_session'),
                'session_dir': w.out_dir,
                'frames': len(w.frames),
                'latest_age_ms': age_ms,
                'preview_available': self.latest_jpeg is not None and age_ms < 3000,
                'hello': w.stats.get('hello_device'),
                'stats': dict(w.stats),
                'pending_command': self.pending_command,
            }

    def preview(self):
        with self.lock:
            if self.latest_jpeg is None or time.monotonic() - self.latest_at > 3.0:
                return None
            return self.latest_jpeg


class _PreviewHandler(http.server.BaseHTTPRequestHandler):
    protocol_version = 'HTTP/1.1'

    def _json(self, obj, code=200):
        body = json.dumps(obj, ensure_ascii=False, separators=(',', ':')).encode('utf-8')
        self.send_response(code)
        self.send_header('Content-Type', 'application/json; charset=utf-8')
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        path = self.path.split('?', 1)[0]
        bridge = self.server.bridge
        if path == '/api/status':
            self._json(bridge.status())
        elif path == '/api/preview.jpg':
            jpeg = bridge.preview()
            if jpeg is None:
                self.send_response(204)
                self.end_headers()
            else:
                self.send_response(200)
                self.send_header('Content-Type', 'image/jpeg')
                self.send_header('Content-Length', str(len(jpeg)))
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()
                self.wfile.write(jpeg)
        else:
            self._json({'error': 'not found'}, 404)

    def do_POST(self):
        path = self.path.split('?', 1)[0]
        bridge = self.server.bridge
        if path != '/api/control':
            self._json({'error': 'not found'}, 404)
            return
        try:
            length = int(self.headers.get('Content-Length', '0'))
            body = json.loads(self.rfile.read(min(length, 4096)).decode('utf-8'))
        except Exception:
            self._json({'ok': False, 'error': 'invalid json'}, 400)
            return
        action = body.get('action') if isinstance(body, dict) else None
        ok, msg = bridge.request(action)
        if not ok:
            self._json({'ok': False, 'error': msg}, 409)
        else:
            self._json({'ok': True, 'sent': action})

    def log_message(self, fmt, *args):
        pass


def start_preview_http(bridge, host, port):
    """仅监听本机回环地址；控制中心经固定同源代理访问，不向局域网开放写接口。"""
    class Server(http.server.ThreadingHTTPServer):
        daemon_threads = True
        allow_reuse_address = True

    srv = Server((host, port), _PreviewHandler)
    srv.bridge = bridge
    thread = threading.Thread(target=srv.serve_forever, daemon=True)
    thread.start()
    print('[预览] 本机 http://%s:%d/api/status' % (host, port), flush=True)
    return srv, thread


def local_ip_towards(peer_ip):
    """取与手机同网段的本机 IPv4；不依赖外网或 8.8.8.8 路由。"""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect((peer_ip, DISCOVERY_PORT))
        return s.getsockname()[0]
    finally:
        s.close()


def discovery_loop(discovery_port, tcp_port, stop_event, discovered=None):
    """监听手机 App 的 bcapture_probe，单播回 bcapture_offer 告知 PC 地址与端口。"""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
    try:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind(('', discovery_port))
        mreq = struct.pack('4s4s', socket.inet_aton(DISCOVERY_GROUP), socket.inet_aton('0.0.0.0'))
        sock.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, mreq)
    except Exception:
        sock.close()
        raise
    sock.settimeout(0.5)
    print('[发现] 监听多播 %s:%d，等待手机 App 上报...' % (DISCOVERY_GROUP, discovery_port), flush=True)
    seen = set() if discovered is None else discovered
    try:
        while not stop_event.is_set():
            try:
                data, addr = sock.recvfrom(2048)
            except socket.timeout:
                continue
            try:
                msg = json.loads(data.decode('utf-8'))
            except Exception:
                continue
            if msg.get('type') != 'bcapture_probe' or msg.get('schema') != WIRE_SCHEMA:
                continue
            host = local_ip_towards(addr[0])
            offer = {'type': 'bcapture_offer', 'schema': WIRE_SCHEMA,
                     'host': host, 'port': tcp_port}
            sock.sendto(json.dumps(offer, separators=(',', ':')).encode('utf-8'), addr)
            if addr[0] not in seen:
                seen.add(addr[0])
                print('[发现] 手机 %s 自报，已应答 %s:%d' % (addr[0], host, tcp_port), flush=True)
    finally:
        sock.close()


def run_server(writer, host, port, pair_tolerance, max_frames, seconds, stop_event, bridge=None,
               max_bytes=0, min_free_bytes=0):
    if bridge is None:
        bridge = CaptureBridge(writer, DEFAULT_CALIBRATION, 'auto', False)
    W = lambda: bridge.writer
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((host, port))
    srv.listen(1)
    srv.settimeout(0.5)
    print('[接收] 监听 %s:%d，等待 S22+ 连接...' % (host, port), flush=True)
    t0 = time.monotonic()
    last_free_check = 0.0
    free_ok = True
    try:
        while not stop_event.is_set():
            try:
                conn, addr = srv.accept()
            except socket.timeout:
                if seconds and time.monotonic() - t0 > seconds:
                    break
                continue
            print('[接收] 已连接 %s' % (addr,), flush=True)
            conn.settimeout(0.2)
            bridge.set_conn(conn)
            pending_rgb = None  # (arrival_perf_s, ns, header, rgb)
            depth_cache = []  # 最近到达的深度帧，按 captured_at_ns 做有界最近邻配对
            expiry_s = max(0.08, pair_tolerance * 3)
            tol_ns = pair_tolerance * 1e9

            def nearest_depth(ns):
                best = None
                for i, item in enumerate(depth_cache):
                    delta = abs(item[1] - ns)
                    if best is None or delta < best[0]:
                        best = (delta, i, item)
                return best if (best is not None and best[0] <= tol_ns) else None

            def flush_expired():
                nonlocal pending_rgb
                now = time.perf_counter()
                if pending_rgb is not None and now - pending_rgb[0] > expiry_s:
                    _, _, rh, rgb, jpeg = pending_rgb
                    W().stats['pair_timeout'] += 1
                    W().write_pair(rgb, rh, None, None, reason='pair_timeout',
                                   rgb_jpeg=jpeg)
                    pending_rgb = None
                depth_cache[:] = [d for d in depth_cache if now - d[0] <= expiry_s]

            try:
                while not stop_event.is_set():
                    # PC 网页下发的 start/stop：先轮换会话再发命令，避免前几帧落入旧目录
                    cmd = bridge.take_command()
                    if cmd is not None:
                        try:
                            if cmd == 'start':
                                new_dir = bridge.rotate_session()
                                conn.sendall(b'{"cmd":"start"}\n')
                                print('[命令] 远程开始采集，会话 %s' % new_dir, flush=True)
                            else:
                                conn.sendall(b'{"cmd":"stop"}\n')
                                W().finish()
                                print('[命令] 远程停止采集', flush=True)
                        except OSError as e:
                            print('[命令] 下发失败: %s' % e, flush=True)
                    if seconds and time.monotonic() - t0 > seconds:
                        break
                    if max_frames and len(W().frames) >= max_frames:
                        break
                    # 磁盘预算保护：到达上限即正常收尾，避免无人值守录满磁盘
                    if max_bytes and W().bytes_written >= max_bytes:
                        print('[预算] 会话已写 %.0f MB，达到上限 %.0f MB，正常收尾'
                              % (W().bytes_written / 1e6, max_bytes / 1e6), flush=True)
                        stop_event.set()
                        break
                    if min_free_bytes and time.monotonic() - last_free_check >= 1.0:
                        last_free_check = time.monotonic()
                        free_ok = shutil.disk_usage(W().out_dir).free >= min_free_bytes
                        if not free_ok:
                            print('[预算] 磁盘剩余低于 %.2f GB，正常收尾'
                                  % (min_free_bytes / 1e9), flush=True)
                            stop_event.set()
                            break
                    try:
                        msg = read_message(conn)
                    except socket.timeout:
                        flush_expired()
                        continue
                    except (ValueError, json.JSONDecodeError, zlib.error) as e:
                        W().stats['reject'] += 1
                        print('[拒绝] %s' % e, flush=True)
                        continue
                    except (ConnectionResetError, ConnectionAbortedError, BrokenPipeError) as e:
                        print('[接收] 连接中断（继续等待重连）: %s' % e, flush=True)
                        W()._write_manifest()
                        break
                    if msg is None:
                        break
                    header, payload = msg
                    if header.get('schema') != WIRE_SCHEMA:
                        W().stats['reject'] += 1
                        print('[拒绝] schema 不符: %s' % header.get('schema'), flush=True)
                        continue
                    kind = header.get('kind')
                    if kind == 'hello':
                        W().set_hello(header, payload)
                        bridge.set_hello(header, payload)
                        print('[会话] %s  device=%s' % (
                            header.get('session_id'), W().stats.get('hello_device')), flush=True)
                        continue
                    if kind == 'bye':
                        W()._write_manifest()
                        break
                    if kind == 'telemetry':
                        W().write_telemetry(header, payload)
                        continue
                    if kind == 'rgb':
                        W().stats['rgb_rx'] += 1
                        try:
                            rgb = W().decode_rgb(header, payload)
                        except (ValueError, cv2.error) as e:
                            W().stats['reject'] += 1
                            print('[拒绝 RGB] %s' % e, flush=True)
                            continue
                        bridge.set_preview(payload, header)
                        ns = int(header.get('captured_at_ns', 0))
                        arrival = time.perf_counter()
                        mode = (W().hello or {}).get('mode', 'rgb')
                        if mode == 'rgb':
                            W().write_pair(rgb, header, None, None,
                                           reason='depth_not_recorded', rgb_jpeg=payload)
                        else:
                            hit = nearest_depth(ns)
                            if hit is not None:
                                delta, idx, (_, dns, dh, dep) = hit
                                depth_cache.pop(idx)
                                W().write_pair(rgb, header, dep, dh,
                                               pair_delta_s=delta / 1e9, rgb_jpeg=payload)
                            else:
                                pending_rgb = (arrival, ns, header, rgb, payload)
                        continue
                    if kind == 'depth':
                        W().stats['depth_rx'] += 1
                        try:
                            dep = W().decode_depth(header, payload)
                        except (ValueError, zlib.error) as e:
                            W().stats['reject'] += 1
                            print('[拒绝深度] %s' % e, flush=True)
                            continue
                        ns = int(header.get('captured_at_ns', 0))
                        arrival = time.perf_counter()
                        if pending_rgb is not None:
                            _, rns, rh, rgb, jpeg = pending_rgb
                            pending_rgb = None
                            if abs(rns - ns) <= tol_ns:
                                W().write_pair(rgb, rh, dep, header,
                                               pair_delta_s=abs(rns - ns) / 1e9,
                                               rgb_jpeg=jpeg)
                                continue
                            W().stats['pair_timeout'] += 1
                            W().write_pair(rgb, rh, None, None, reason='pair_timeout',
                                           rgb_jpeg=jpeg)
                        depth_cache.append((arrival, ns, header, dep))
                        if len(depth_cache) > 4:
                            depth_cache.pop(0)
                        continue
                    W().stats['reject'] += 1
                    print('[拒绝] 未知 kind: %s' % kind, flush=True)
            finally:
                if pending_rgb is not None:
                    _, _, rh, rgb, jpeg = pending_rgb
                    W().write_pair(rgb, rh, None, None, reason='pair_timeout_on_close',
                                   rgb_jpeg=jpeg)
                bridge.set_conn(None)
                conn.close()
                print('[接收] 连接关闭', flush=True)
        return 0
    finally:
        srv.close()


def main(argv=None):
    ap = argparse.ArgumentParser(description='S22+ Astra Pro Plus 采集接收与录制')
    ap.add_argument('--out', required=True, help='会话输出目录（必须为空或不存在）')
    ap.add_argument('--host', default='0.0.0.0')
    ap.add_argument('--port', type=int, default=8898)
    ap.add_argument('--calibration', default=DEFAULT_CALIBRATION)
    ap.add_argument('--pair-tolerance', type=float, default=0.02,
                    help='RGB/深度单调时钟配对最大时差（秒），默认 0.02')
    ap.add_argument('--depth-mirror', choices=['auto', 'none', 'horizontal'], default='auto',
                    help='深度水平镜像纠正；auto 使用手机上报值（unknown 视为 none）')
    ap.add_argument('--tum', action='store_true', help='同时导出 TUM 格式供 J / RTAB-Map')
    ap.add_argument('--discovery-port', type=int, default=DISCOVERY_PORT,
                    help='手机自动发现 UDP 端口，默认 4212')
    ap.add_argument('--no-discovery', action='store_true', help='关闭手机自动发现')
    ap.add_argument('--preview-host', default='127.0.0.1',
                    help='预览/控制 HTTP 绑定地址，默认仅本机回环')
    ap.add_argument('--preview-port', type=int, default=PREVIEW_PORT,
                    help='预览/控制 HTTP 端口，默认 8897；0 表示关闭')
    ap.add_argument('--max-frames', type=int, default=0)
    ap.add_argument('--seconds', type=float, default=0.0)
    ap.add_argument('--max-gb', type=float, default=10.0,
                    help='单个会话落盘上限（GB），默认 10，达到即正常收尾')
    ap.add_argument('--min-free-gb', type=float, default=5.0,
                    help='目标盘剩余空间下限（GB），默认 5，低于即正常收尾')
    args = ap.parse_args(argv)

    writer = SessionWriter(args.out, args.calibration, args.depth_mirror, args.tum)
    bridge = CaptureBridge(writer, args.calibration, args.depth_mirror, args.tum)
    stop = threading.Event()

    def handle_sig(signum, frame):
        stop.set()

    signal.signal(signal.SIGINT, handle_sig)
    signal.signal(signal.SIGTERM, handle_sig)
    discovery_thread = None
    if not args.no_discovery:
        def run_discovery():
            try:
                discovery_loop(args.discovery_port, args.port, stop)
            except Exception as e:
                print('[发现] 不可用（可手填 PC IP 兜底）: %s' % e, flush=True)
        discovery_thread = threading.Thread(target=run_discovery, daemon=True)
        discovery_thread.start()
    preview_srv = None
    if args.preview_port > 0:
        preview_srv, _ = start_preview_http(bridge, args.preview_host, args.preview_port)
    try:
        run_server(writer, args.host, args.port, args.pair_tolerance,
                   args.max_frames, args.seconds, stop, bridge,
                   max_bytes=int(args.max_gb * 1e9) if args.max_gb > 0 else 0,
                   min_free_bytes=int(args.min_free_gb * 1e9) if args.min_free_gb > 0 else 0)
    finally:
        stop.set()
        if preview_srv is not None:
            preview_srv.shutdown()
            preview_srv.server_close()
        if discovery_thread is not None:
            discovery_thread.join(timeout=2)
        stats = bridge.writer.finish()
        print('[完成] %s' % json.dumps(stats, ensure_ascii=False), flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
