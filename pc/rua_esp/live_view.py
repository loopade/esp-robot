"""三路实时画面汇聚：数字孪生总览 + 上帝视角 + 第一人称（鹅头）。

    python live_view.py                 # 起在 8892，浏览器/预览面板打开 http://127.0.0.1:8892

抓取执行时，右侧预览面板持续刷新这三路，边跑边看，不靠逐工具截图、不靠事后回放。

三路来源（都是"持续出帧"的流，不是单帧文件）：
  * 数字孪生  代理 twin 8899 的 /stream.mjpg（MuJoCo 总览）
  * 上帝视角  0401 OpenNI 彩色（OBS 的 astra_openni_color 同源，能看到大鹅+夹爪+雪人）
  * 第一人称  鹅头 UVC 彩色（060F 复合设备的彩色口 PID_050F）；拿不到就标不可用

第一人称这台就是挂在 joint_6 上的 Astra（xacro：joint_6 → 支架 → Astra，见 FACTS.md），
所以它会随 J6 俯仰；真机 J6 动了这路画面就跟着变，孪生那路不会（场景把相机锁在 base_link）。

为什么真实相机放本进程独占采集：OpenNI/UVC 设备是独占的，一个进程开了别的就打不开。
本进程一次开好、后台线程持续抓帧，HTTP 层只读帧队列，避免每个请求抢设备。

颜色：OpenNI 0401 彩色是 RGB888，读进来是 RGB，JPEG 编码前按 BGR 处理（见 _enc）。

OpenNI 运行库目录是本机路径，用环境变量 OPENNI_DIR 覆盖（默认见 ONI_DIR）。
"""
from __future__ import annotations

import base64
import ctypes
import json
import os
import threading
import time
import urllib.request
from ctypes import POINTER, byref, c_int, c_void_p, c_uint64, c_char, c_char_p, c_uint16, string_at
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np

ONI_DIR = os.environ.get(
    'OPENNI_DIR',
    r"A:\工具\astra\OpenNI_2.3.0.86_202210111950_4c8f5aa4_beta6_windows\Win64-Release\tools\NiViewer")
ONI_MAX_STR_LEN = 256
ONI_SENSOR_COLOR = 2


class VideoMode(ctypes.Structure):
    _fields_ = [("pixelFormat", c_int), ("resX", c_int), ("resY", c_int), ("fps", c_int)]


class Frame(ctypes.Structure):
    _fields_ = [("dataSize", c_int), ("data", c_void_p), ("sensorType", c_int),
                ("timestamp", c_uint64), ("frameIndex", c_int), ("width", c_int),
                ("height", c_int), ("videoMode", VideoMode), ("croppingEnabled", c_int),
                ("cropOriginX", c_int), ("cropOriginY", c_int), ("stride", c_int)]


class DeviceInfo(ctypes.Structure):
    _fields_ = [("uri", c_char * ONI_MAX_STR_LEN), ("vendor", c_char * ONI_MAX_STR_LEN),
                ("name", c_char * ONI_MAX_STR_LEN), ("serialNumber", c_char * ONI_MAX_STR_LEN),
                ("usbVendorId", c_uint16), ("usbProductId", c_uint16)]


PORT = 8892
TWIN_STREAM = 'http://127.0.0.1:8899/stream.mjpg'
TWIN_STATE = 'http://127.0.0.1:8899/state'
FPS = 12

# 每路一个 {frame: jpeg bytes, ts: float, note: str}，线程写、HTTP 读。
_latest = {
    'twin': {'frame': b'', 'ts': 0.0, 'note': '等待孪生 8899'},
    'god': {'frame': b'', 'ts': 0.0, 'note': '上帝视角 0401 初始化中'},
    'fpv': {'frame': b'', 'ts': 0.0, 'note': '第一人称鹅头相机初始化中'},
}


def _enc(rgb):
    ok, buf = cv2.imencode('.jpg', cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR),
                           [int(cv2.IMWRITE_JPEG_QUALITY), 82])
    return buf.tobytes() if ok else b''


def _publish(name, frame, note=''):
    slot = _latest[name]
    slot['frame'] = frame
    slot['ts'] = time.time()
    if note:
        slot['note'] = note


# ---- 数字孪生：直接代理 8899 的 MJPEG ----
def _twin_thread():
    while True:
        try:
            with urllib.request.urlopen(TWIN_STREAM, timeout=3) as reply:
                buf = b''
                while True:
                    chunk = reply.read(4096)
                    if not chunk:
                        break
                    buf += chunk
                    # 从 multipart 里切出每个 jpeg
                    while b'\r\n\r\n' in buf:
                        head, rest = buf.split(b'\r\n\r\n', 1)
                        if b'\xff\xd8' not in rest:
                            break
                        start = rest.find(b'\xff\xd8')
                        end = rest.find(b'\xff\xd9', start)
                        if end < 0:
                            break
                        jpeg = rest[start:end + 2]
                        _publish('twin', jpeg, '数字孪生 · MuJoCo 总览')
                        buf = rest[end + 2:]
                        if len(buf) > 1_000_000:
                            buf = buf[-200000:]
        except Exception as exc:
            _publish('twin', b'', '孪生 8899 不可用：%s' % exc)
        time.sleep(0.5)


# ---- 上帝视角：0401 OpenNI 彩色（与 OBS astra_openni_color 同源）----
def _god_thread():
    try:
        os.add_dll_directory(ONI_DIR)
        lib = ctypes.WinDLL(os.path.join(ONI_DIR, 'OpenNI2.dll'))
        lib.oniInitialize.argtypes = [c_char_p]; lib.oniInitialize.restype = c_int
        lib.oniSetLogMinSeverity.argtypes = [c_int]
        lib.oniGetDeviceList.argtypes = [POINTER(POINTER(DeviceInfo)), POINTER(c_int)]
        lib.oniDeviceOpen.argtypes = [c_char_p, POINTER(c_void_p)]
        lib.oniDeviceCreateStream.argtypes = [c_void_p, c_int, POINTER(c_void_p)]
        lib.oniStreamStart.argtypes = [c_void_p]
        lib.oniStreamReadFrame.argtypes = [c_void_p, POINTER(POINTER(Frame))]
        lib.oniFrameRelease.argtypes = [POINTER(Frame)]
        if lib.oniInitialize(ONI_DIR.encode()) != 0:
            raise RuntimeError('oniInitialize 失败')
        lib.oniSetLogMinSeverity(3)
        infos, count = POINTER(DeviceInfo)(), c_int()
        lib.oniGetDeviceList(byref(infos), byref(count))
        pick = next(i for i in range(count.value) if infos[i].usbProductId == 0x0401)
        dev = c_void_p()
        if lib.oniDeviceOpen(infos[pick].uri, byref(dev)) != 0:
            raise RuntimeError('0401 打开失败（被 OBS/别的进程占用？）')
        st = c_void_p()
        # fmt=200 是 RGB888（0401 实测）
        if lib.oniDeviceCreateStream(dev, ONI_SENSOR_COLOR, byref(st)) != 0 or lib.oniStreamStart(st) != 0:
            raise RuntimeError('0401 彩色流创建/启动失败')
        ptr = POINTER(Frame)()
        while True:
            if lib.oniStreamReadFrame(st, byref(ptr)) == 0 and ptr:
                f = ptr.contents
                raw = np.frombuffer(string_at(f.data, f.dataSize), dtype=np.uint8)
                rgb = raw[:f.height * f.stride].reshape(f.height, f.stride)[:, :f.width * 3].reshape(f.height, f.width, 3).copy()
                _publish('god', _enc(rgb), '上帝视角 · Astra 0401 OpenNI 彩色')
                lib.oniFrameRelease(ptr)
            else:
                time.sleep(1.0 / FPS)
    except Exception as exc:
        _publish('god', b'', '上帝视角不可用：%s' % exc)
        while True:
            time.sleep(1)


# ---- 第一人称：鹅头 UVC 彩色（060F 的彩色口 050F）----
def _fpv_thread():
    # index 0 就是 050F 的 UVC 彩色口（本机实测）。不在启动时预读一帧——
    # 那次 read 在 OpenNI 同进程初始化期间会阻塞，把整个采集线程卡死。
    cap = cv2.VideoCapture(0, cv2.CAP_MSMF)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    while True:
        ok, bgr = cap.read()
        if ok and bgr is not None:
            _publish('fpv', _enc(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)),
                     '第一人称 · 鹅头 UVC 彩色（index 0）')
        else:
            time.sleep(1.0 / FPS)


_PAGE = """<!doctype html><html lang="zh"><head><meta charset="utf-8">
<title>实时三路画面</title>
<style>
body{margin:0;background:#0b1117;color:#d8e2ea;font:14px system-ui,sans-serif}
h1{font-size:15px;margin:10px 14px;font-weight:600}
.grid{display:grid;grid-template-columns:1fr 1fr;gap:10px;padding:0 12px 14px}
.cell{background:#121c25;border:1px solid #25384a;border-radius:6px;overflow:hidden}
.cell.wide{grid-column:1/-1}
.cell .cap{padding:6px 10px;font-size:12px;color:#8fb6cf;background:#14212d}
.cell img{display:block;width:100%;height:auto;aspect-ratio:4/3;object-fit:contain;background:#000}
</style></head><body>
<h1>实时三路画面 · 抓取执行时持续刷新</h1>
<div class="grid">
  <div class="cell wide"><div class="cap" id="cap-twin">数字孪生</div><img id="twin"></div>
  <div class="cell"><div class="cap" id="cap-god">上帝视角</div><img id="god"></div>
  <div class="cell"><div class="cap" id="cap-fpv">第一人称（鹅头）</div><img id="fpv"></div>
</div>
<script>
for (const k of ['twin','god','fpv']) {
  const img = document.getElementById(k), cap = document.getElementById('cap-'+k);
  function tick(){
    fetch('/api/' + k + '?t=' + Date.now()).then(r=>r.json()).then(j=>{
      cap.textContent = j.note + (j.ts ? '  (' + j.age + 's 前)' : '');
      if (j.frame) img.src = 'data:image/jpeg;base64,' + j.frame;
    });
    setTimeout(tick, 250);
  }
  tick();
}
</script></body></html>"""


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *_args):
        pass

    def do_GET(self):
        path = self.path.split('?', 1)[0]
        if path == '/':
            body = _PAGE.encode('utf-8')
            self.send_response(200)
            self.send_header('Content-Type', 'text/html; charset=utf-8')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return
        if path.startswith('/api/'):
            name = path[5:]
            if name not in _latest:
                self.send_error(404)
                return
            slot = _latest[name]
            age = round(time.time() - slot['ts'], 1) if slot['ts'] else None
            body = json.dumps({'frame': base64.b64encode(slot['frame']).decode() if slot['frame'] else '',
                               'note': slot['note'], 'age': age, 'ts': slot['ts']}).encode()
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)
            return
        self.send_error(404)


def main():
    for target in (_twin_thread, _god_thread, _fpv_thread):
        threading.Thread(target=target, daemon=True).start()
    server = ThreadingHTTPServer(('127.0.0.1', PORT), Handler)
    print('实时三路画面: http://127.0.0.1:%d' % PORT, flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()


if __name__ == '__main__':
    main()
