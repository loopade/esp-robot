"""B 采集链路的软件自测：协议、无损深度、配对与 observation.py 回放兼容性。

只验证软件契约，不替代真实 S22+/Astra 设备验收。包含「若根假设错误则失败」的检查：
错误标定 ID、错误尺寸、CRC 损坏、深度尺寸不符必须被拒绝。

    python pc/b_capture/verify_receiver.py
"""
from __future__ import annotations

import json
import os
import shutil
import socket
import struct
import sys
import tempfile
import threading
import time
import urllib.error
import urllib.request
import zlib

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, '..', '..'))
sys.path.insert(0, os.path.join(ROOT, 'pc', 'rua_esp'))
sys.path.insert(0, HERE)

import observation  # noqa: E402
import receiver  # noqa: E402


def make_msg(header, payload):
    header = dict(header)
    header['payload_len'] = len(payload)
    head = json.dumps(header, separators=(',', ':')).encode('utf-8')
    crc = zlib.crc32(head + payload) & 0xFFFFFFFF
    return (receiver.MAGIC + struct.pack('>I', len(head)) + head + payload
            + struct.pack('>I', crc))


def hello_msg(session_id, mode):
    return make_msg({
        'schema': receiver.WIRE_SCHEMA, 'kind': 'hello', 'session_id': session_id,
        'generation': 1, 'seq': 0, 'captured_at_ns': 0, 'wall_clock_ms': 0,
    }, json.dumps({'mode': mode, 'phone': 'synthetic', 'android': 'test'}).encode('utf-8'))


def rgb_msg(seq, ns, width=640, height=480, color=(30, 60, 180),
            calib_id='astra_pro_plus_060F'):
    img = np.zeros((height, width, 3), dtype=np.uint8)
    img[:] = color
    ok, jpeg = cv2.imencode('.jpeg', img)
    assert ok
    return make_msg({
        'schema': receiver.WIRE_SCHEMA, 'kind': 'rgb', 'session_id': 'syn',
        'generation': 1, 'seq': seq, 'captured_at_ns': ns, 'wall_clock_ms': 1000 + seq,
        'camera': 'astra_pro_plus_060F', 'calibration_id': calib_id,
        'width': width, 'height': height, 'stride': width, 'encoding': 'jpeg',
        'depth_mirror': 'none',
    }, jpeg.tobytes())


def depth_msg(seq, ns, width=640, height=480, base_mm=1000, mirror='none',
              calib_id='astra_pro_plus_060F'):
    u16 = np.full((height, width), base_mm, dtype='<u2')
    u16[:, :80] = 2000  # 左边缘高值，用于核验镜像是否生效
    return make_msg({
        'schema': receiver.WIRE_SCHEMA, 'kind': 'depth', 'session_id': 'syn',
        'generation': 1, 'seq': seq, 'captured_at_ns': ns, 'wall_clock_ms': 1000 + seq,
        'device_clock_ns': ns + 123, 'camera': 'astra_pro_plus_060F',
        'calibration_id': calib_id, 'width': width, 'height': height,
        'stride': width * 2, 'encoding': 'u16le_zlib', 'depth_units': 'mm',
        'depth_mirror': mirror,
    }, zlib.compress(u16.tobytes(), 1))


def send_to_port(port, messages, pause=0.0):
    with socket.create_connection(('127.0.0.1', port), timeout=5) as s:
        for msg in messages:
            s.sendall(msg)
            if pause:
                time.sleep(pause)
        time.sleep(0.15)


def start_server(out_dir, extra_args=()):
    port = 19000 + (os.getpid() % 1000)
    stop = threading.Event()
    writer = receiver.SessionWriter(out_dir, receiver.DEFAULT_CALIBRATION, *extra_args)
    t = threading.Thread(target=receiver.run_server,
                         args=(writer, '127.0.0.1', port, 0.02, 0, 0.0, stop),
                         daemon=True)
    t.start()
    for _ in range(50):
        try:
            with socket.create_connection(('127.0.0.1', port), timeout=0.2):
                pass
            break
        except OSError:
            time.sleep(0.02)
    return port, stop, writer, t


def check_replay(session_dir, expect_depth, mirror='none'):
    src = observation.ReplayFrameSource(session_dir, depth_enabled=True)
    unit = observation.ObservationUnit(src)
    unit.look('rgbd' if expect_depth else 'rgb')
    frame = unit.last_frame
    assert frame is not None
    assert frame.rgb.shape == (480, 640, 3)
    assert frame.calibration_mode == 'astra_color'
    assert frame.calibration_id == 'astra_pro_plus_060F'
    assert frame.origin_kind == 'robot'
    assert (frame.depth_m is not None) == expect_depth
    if expect_depth:
        assert frame.depth_m.shape == (480, 640)
        assert abs(float(frame.depth_m[240, 320]) - 1.0) < 1e-6
        edge_x = 629 if mirror == 'horizontal' else 10
        assert abs(float(frame.depth_m[240, edge_x]) - 2.0) < 1e-6
    # 未核验安装外参时，不得发布车身三维点（FACTS.md「只读观测」）
    receipt = unit.locate(point=[320, 240])
    assert receipt.get('point_base') is None
    if expect_depth:
        assert receipt['status'] == 'located_3d'
        assert receipt['point_optical'] is not None
    else:
        assert receipt['status'] == '2d_only'
        assert receipt.get('point_optical') is None
    return frame, receipt


def check_discovery():
    """手机自报 probe → PC 应答 offer；非本服务包不应触发应答。"""
    stop = threading.Event()
    disc_port = 24000 + (os.getpid() % 1000)
    tcp_port = 19000 + (os.getpid() % 1000)
    seen = set()
    t = threading.Thread(target=receiver.discovery_loop,
                         args=(disc_port, tcp_port, stop, seen), daemon=True)
    t.start()
    time.sleep(0.2)
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        tx.bind(('127.0.0.1', 0))
        tx.settimeout(0.2)
        tx.sendto(b'{"type":"other_service"}', ('127.0.0.1', disc_port))
        try:
            tx.recvfrom(2048)
            raise AssertionError('非本服务包不应收到 offer')
        except socket.timeout:
            pass
        probe = {'type': 'bcapture_probe', 'schema': receiver.WIRE_SCHEMA,
                 'app': 'esp_robot_capture', 'phone': 'synthetic'}
        tx.settimeout(2)
        tx.sendto(json.dumps(probe).encode('utf-8'), ('127.0.0.1', disc_port))
        data, _ = tx.recvfrom(2048)
        offer = json.loads(data.decode('utf-8'))
        assert offer['type'] == 'bcapture_offer', offer
        assert offer['schema'] == receiver.WIRE_SCHEMA, offer
        assert offer['port'] == tcp_port, offer
        assert offer['host'] == receiver.local_ip_towards('127.0.0.1'), offer
        assert '127.0.0.1' in seen, seen
    finally:
        stop.set()
        t.join(timeout=2)
        tx.close()
    print('[PASS] 手机自报 probe 与 PC 自动发现应答 offer（含非本服务包过滤）')


def http_req(port, path, body=None):
    data = json.dumps(body).encode('utf-8') if body is not None else None
    req = urllib.request.Request('http://127.0.0.1:%d%s' % (port, path), data=data,
                                 headers={'Content-Type': 'application/json'} if data else {})
    try:
        with urllib.request.urlopen(req, timeout=3) as r:
            return r.status, r.read()
    except urllib.error.HTTPError as e:
        return e.code, e.read()


def remote_hello(session_id, active):
    device = {'mode': 'rgb', 'phone': 'synthetic', 'remote_control': True,
              'capture_active': active}
    return make_msg({
        'schema': receiver.WIRE_SCHEMA, 'kind': 'hello', 'session_id': session_id,
        'generation': 1, 'seq': 0, 'captured_at_ns': 0, 'wall_clock_ms': 0,
    }, json.dumps(device).encode('utf-8'))


def check_remote_control(base):
    """PC 网页远程启停、预览与会话轮换（含根假设失败检查）。"""
    out = os.path.join(base, 'remote')
    port = 21000 + (os.getpid() % 1000)
    preview_port = port + 1
    stop = threading.Event()
    writer = receiver.SessionWriter(out, receiver.DEFAULT_CALIBRATION)
    bridge = receiver.CaptureBridge(writer, receiver.DEFAULT_CALIBRATION, 'auto', False)
    srv, _ = receiver.start_preview_http(bridge, '127.0.0.1', preview_port)
    t = threading.Thread(target=receiver.run_server,
                         args=(writer, '127.0.0.1', port, 0.02, 0, 0.0, stop, bridge),
                         daemon=True)
    t.start()
    try:
        for _ in range(50):
            try:
                with socket.create_connection(('127.0.0.1', port), timeout=0.2):
                    break
            except OSError:
                time.sleep(0.02)

        code, _ = http_req(preview_port, '/api/control', {'action': 'start'})
        assert code == 409, code  # 手机未连接时必须拒绝

        with socket.create_connection(('127.0.0.1', port), timeout=3) as phone:
            phone.settimeout(3)
            reader = phone.makefile('rb')
            phone.sendall(remote_hello('syn-remote-1', False))
            for _ in range(50):
                code, body = http_req(preview_port, '/api/status')
                st = json.loads(body)
                if st['connected'] and st['remote_control']:
                    break
                time.sleep(0.02)
            assert st['connected'] and st['remote_control'] and not st['capture_active'], st
            # 控制中心网页按 !s.available 判定「采集端未连接」，接收端必须提供该字段。
            assert st.get('available') is True, st

            code, body = http_req(preview_port, '/api/control', {'action': 'start'})
            assert code == 200, (code, body)
            assert json.loads(reader.readline()) == {'cmd': 'start'}

            phone.sendall(remote_hello('syn-remote-1', True))
            phone.sendall(rgb_msg(1, 4_000_000_000))
            for _ in range(50):
                code, body = http_req(preview_port, '/api/status')
                st = json.loads(body)
                if st['preview_available'] and st['frames'] >= 1:
                    break
                time.sleep(0.02)
            assert st['preview_available'] and st['capture_active'] and st['frames'] >= 1, st
            first_dir = st['session_dir']

            code, jpeg = http_req(preview_port, '/api/preview.jpg')
            assert code == 200 and len(jpeg) > 100, code
            img = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
            assert img is not None and img.shape[:2] == (480, 640)

            code, body = http_req(preview_port, '/api/control', {'action': 'stop'})
            assert code == 200, (code, body)
            assert json.loads(reader.readline()) == {'cmd': 'stop'}

            code, body = http_req(preview_port, '/api/control', {'action': 'bogus'})
            assert code == 409, code  # 非法命令必须拒绝

            code, body = http_req(preview_port, '/api/control', {'action': 'start'})
            assert code == 200, (code, body)
            assert json.loads(reader.readline()) == {'cmd': 'start'}
            for _ in range(50):
                code, body = http_req(preview_port, '/api/status')
                st = json.loads(body)
                if st['session_dir'] != first_dir:
                    break
                time.sleep(0.02)
            assert st['session_dir'] != first_dir, '远程再次开始应轮换到新会话目录'
            phone.sendall(remote_hello('syn-remote-2', True))
            phone.sendall(rgb_msg(2, 5_000_000_000))
            time.sleep(0.2)
        print('[PASS] PC 网页远程启停、实时 JPEG 预览、非法命令拒绝与会话轮换')
    finally:
        stop.set()
        srv.shutdown()
        srv.server_close()
        t.join(timeout=3)
        bridge.writer.finish()


def check_nearest_pairing(base):
    """异步 30fps 深度 + 17fps RGB 的最近邻有界配对；旧单槽算法在此必失败。"""
    out = os.path.join(base, 'nearest_pair')
    port, stop, writer, t = start_server(out, ('auto', False))
    msgs = [hello_msg('syn-nearest', 'rgbd')]
    depth_ns = [i * 33_333_333 for i in range(75)]
    rgb_ns = [16_667_000 + i * 58_823_529 for i in range(42)]
    events = [(ns, 'depth', i) for i, ns in enumerate(depth_ns)]
    events += [(ns, 'rgb', i) for i, ns in enumerate(rgb_ns)]
    events.sort()
    for ns, kind, seq in events:
        msgs.append(depth_msg(seq, ns) if kind == 'depth' else rgb_msg(seq, ns))
    send_to_port(port, msgs)
    stop.set()
    t.join(timeout=3)
    stats = writer.finish()
    assert stats['rgb_rx'] == len(rgb_ns), stats
    assert stats['pairs'] == len(rgb_ns), stats
    assert stats['pair_timeout'] == 0, stats
    print('[PASS] 异步 30fps 深度 + 17fps RGB 双向最近邻有界配对：%d/%d 无超时' % (
        stats['pairs'], stats['rgb_rx']))


def check_manifest_io(base):
    """采集期清单紧凑写、遥测逐行追加；收尾再美化，且回放仍可读。"""
    out = os.path.join(base, 'manifest-io')
    w = receiver.SessionWriter(out, receiver.DEFAULT_CALIBRATION)
    rgb = np.full((480, 640, 3), 128, dtype=np.uint8)
    dep = np.full((480, 640), 1.0, dtype=np.float32)
    w.write_pair(rgb, {'captured_at_ns': 3_000_000_000}, dep,
                 {'captured_at_ns': 3_000_004_000}, pair_delta_s=0.004)
    w.write_telemetry({'captured_at_ns': 3_000_000_000},
                      json.dumps({'elapsed_s': 1.0, 'rgb_fps': 17}).encode('utf-8'))
    w._write_manifest()  # 采集期每 10 帧的紧凑写
    raw = open(os.path.join(out, 'manifest.json'), 'r', encoding='utf-8').read()
    assert '\n  "schema"' not in raw, '采集期清单仍按缩进美化写，I/O 过大'
    assert len(open(os.path.join(out, 'telemetry.jsonl'), 'r', encoding='utf-8').readlines()) == 1
    w.finish()
    pretty = open(os.path.join(out, 'manifest.json'), 'r', encoding='utf-8').read()
    assert '\n  "schema"' in pretty, '收尾清单未美化'
    assert len(open(os.path.join(out, 'telemetry.jsonl'), 'r', encoding='utf-8').readlines()) == 1
    unit = observation.ObservationUnit(observation.ReplayFrameSource(out, depth_enabled=True))
    unit.look('rgbd')
    frame = unit.last_frame
    assert frame.depth_m is not None and abs(float(frame.depth_m[240, 320]) - 1.0) < 1e-6
    print('[PASS] 采集期紧凑清单与遥测增量追加，收尾美化且回放一致')


def check_disk_budget(base):
    """磁盘预算上限/剩余空间下限触发正常收尾；无保护时该例会录满 20 帧。"""
    out = os.path.join(base, 'budget')
    port = 22000 + (os.getpid() % 1000)
    stop = threading.Event()
    writer = receiver.SessionWriter(out, receiver.DEFAULT_CALIBRATION)
    t = threading.Thread(target=receiver.run_server,
                         args=(writer, '127.0.0.1', port, 0.02, 0, 0.0, stop),
                         kwargs={'max_bytes': 20_000}, daemon=True)
    t.start()
    for _ in range(50):
        try:
            with socket.create_connection(('127.0.0.1', port), timeout=0.2):
                break
        except OSError:
            time.sleep(0.02)
    msgs = [hello_msg('syn-budget', 'rgb')] + [rgb_msg(i, i * 33_333_333)
                                              for i in range(1, 21)]
    try:
        send_to_port(port, msgs)
    except OSError:
        pass  # 收端达到预算后提前关闭连接
    t.join(timeout=3)
    assert stop.is_set(), '磁盘预算未触发收尾'
    stats = writer.finish()
    assert 1 <= stats['rgb_only'] < 20, stats
    check_replay(out, expect_depth=False)
    print('[PASS] 会话落盘上限触发正常收尾且清单可回放：%d/20 帧' % stats['rgb_only'])

    out2 = os.path.join(base, 'free-space')
    port2 = port + 1
    stop2 = threading.Event()
    writer2 = receiver.SessionWriter(out2, receiver.DEFAULT_CALIBRATION)
    t2 = threading.Thread(target=receiver.run_server,
                          args=(writer2, '127.0.0.1', port2, 0.02, 0, 0.0, stop2),
                          kwargs={'min_free_bytes': 10**15}, daemon=True)
    t2.start()
    for _ in range(50):
        try:
            with socket.create_connection(('127.0.0.1', port2), timeout=0.2):
                break
        except OSError:
            time.sleep(0.02)
    try:
        send_to_port(port2, [hello_msg('syn-free', 'rgb'), rgb_msg(1, 1_000_000_000)])
    except OSError:
        pass
    t2.join(timeout=3)
    assert stop2.is_set(), '磁盘剩余下限未触发收尾'
    assert writer2.finish()['rgb_only'] == 0
    assert os.path.exists(os.path.join(out2, 'manifest.json'))
    print('[PASS] 目标盘剩余空间下限触发正常收尾，不写入任何帧')


def main():
    base = tempfile.mkdtemp(prefix='b_capture_verify_')
    try:
        # B1：RGB 单流 → observation.py 回放
        out1 = os.path.join(base, 'b1')
        port, stop, writer, t = start_server(out1, ('auto', False))
        send_to_port(port, [hello_msg('syn-b1', 'rgb'),
                            rgb_msg(1, 1_000_000_000), rgb_msg(2, 1_033_333_333)])
        stop.set()
        t.join(timeout=3)
        stats1 = writer.finish()
        assert stats1['rgb_only'] == 2, stats1
        check_replay(out1, expect_depth=False)
        print('[PASS] B1 RGB 单流录制与 observation.py 回放')

        # B2：RGB-D 配对 + 无损深度 + 镜像开关 + TUM
        out2 = os.path.join(base, 'b2')
        port, stop, writer, t = start_server(out2, ('horizontal', True))
        t0 = 2_000_000_000
        send_to_port(port, [hello_msg('syn-b2', 'rgbd'),
                            rgb_msg(1, t0), depth_msg(1, t0 + 5_000_000, mirror='none'),
                            rgb_msg(2, t0 + 100_000_000),
                            depth_msg(2, t0 + 105_000_000, mirror='none'),
                            make_msg({'schema': receiver.WIRE_SCHEMA, 'kind': 'telemetry',
                                      'session_id': 'syn', 'generation': 1, 'seq': 1,
                                      'captured_at_ns': t0, 'wall_clock_ms': 1000},
                                     b'{"rgb_fps": 10, "battery_pct": 80}')])
        stop.set()
        t.join(timeout=3)
        stats2 = writer.finish()
        assert stats2['pairs'] == 2, stats2
        assert stats2['telemetry'] == 1, stats2
        assert stats2['pair_timeout'] == 0, stats2
        check_replay(out2, expect_depth=True, mirror='horizontal')
        with open(os.path.join(out2, 'manifest.json'), 'r', encoding='utf-8') as f:
            manifest = json.load(f)
        assert manifest['frames'][0]['pair_delta_s'] == 0.005
        assert os.path.exists(os.path.join(out2, 'rgb.txt'))
        assert os.path.exists(os.path.join(out2, 'depth.txt'))
        assert os.path.exists(os.path.join(out2, 'calib.yaml'))
        with open(os.path.join(out2, 'rgb.txt'), 'r', encoding='ascii') as f:
            tum_rgb = f.readline().strip().split()[1]
        src_rgb = os.path.join(out2, manifest['frames'][0]['rgb'])
        tum_path = os.path.join(out2, tum_rgb)
        st_src, st_tum = os.stat(src_rgb), os.stat(tum_path)
        assert st_src.st_ino == st_tum.st_ino and st_src.st_nlink >= 2, (
            'TUM RGB 未与会话帧共享同一 inode，会重复占用磁盘')
        assert src_rgb.endswith('.jpg') and open(src_rgb, 'rb').read(2) == b'\xff\xd8', (
            'RGB 未直接保存手机原始 JPEG')
        print('[PASS] B2 RGB-D 成对录制、无损深度、镜像纠正、原始 JPEG 与 TUM 硬链接导出')

        # 根假设失败检查：错误标定 / 错误尺寸 / CRC 损坏 / 深度尺寸不符必须拒绝
        out3 = os.path.join(base, 'bad')
        port, stop, writer, t = start_server(out3, ('auto', False))
        crc_bad = bytearray(rgb_msg(1, 3_000_000_000))
        crc_bad[-1] ^= 0xFF
        send_to_port(port, [
            hello_msg('syn-bad', 'rgb'),
            rgb_msg(1, 3_000_000_000, calib_id='wrong_camera'),
            rgb_msg(2, 3_033_333_333, width=640, height=400),
            bytes(crc_bad),
            depth_msg(1, 3_000_000_000, width=320, height=240),
        ])
        stop.set()
        t.join(timeout=3)
        stats3 = writer.finish()
        assert stats3['reject'] == 4, stats3
        assert stats3['rgb_rx'] == 2 and stats3['depth_rx'] == 1, stats3
        assert stats3['rgb_only'] == 0 and stats3['pairs'] == 0, stats3
        print('[PASS] 反例拒绝：标定ID/尺寸/CRC/深度尺寸错误共 4 条全部拒绝')

        check_discovery()
        check_remote_control(base)
        check_nearest_pairing(base)
        check_manifest_io(base)
        check_disk_budget(base)

        print('全部软件自测通过；该结果不替代 S22+ 真实设备验收。')
        return 0
    finally:
        shutil.rmtree(base, ignore_errors=True)


if __name__ == '__main__':
    sys.exit(main())
