"""F1 + P 只读观测返工的永久回归（不依赖 uni_robot_agent）。

    <python with numpy/cv2/mujoco> pc/rua_esp/verify_observation_regression.py

覆盖 GOOSE_ARCHITECTURE.md 第 5.4、6、7 节与 pc/rua_esp/README.md「只读观测复验」：
  * 选点归属：1 m 背景中 3×3 的 0.65 m 前景只能定位到前景或明确拒绝；中心换成
    深度洞只回二维；保留清晰平面成功对照；
  * 时效：采集延迟（同基注入采集后 2 s 才到 → 到达即拒 stale）与接收后过期分开
    记录与测试；回放使用回放时钟；
  * 外参：实机来源配 simulation_assumed 外参扣留车身点；回放核对录制时的原始来源；
    孪生正例保留；
  * 证据校验：尺寸减半沿用原内参、清单 rgb_sha256 与实际 RGB 不符时不发布三维点；
  * 实时层：新证据帧绑定后旧帧三维点退到历史（invalidations），不再作为当前有效点；
  * 进程与输出安全：占用端口时自动换端口、不终止占位服务；预置文件不被递归删除或
    覆盖；启动失败收尾自己的子进程；显式端口被占用时明确报错。

输出写在工作区 .workbuddy/tmp/observation_fp/regression-* 唯一目录，不写桌面。
"""
from __future__ import annotations

import copy
import json
import os
import shutil
import socket
import sys
import tempfile
import threading
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
sys.path.insert(0, str(HERE))

import observation as obs  # noqa: E402
import verify_observation as vo  # noqa: E402

CAL = obs.load_calibration_profiles()
TWIN = CAL['profiles']['twin_render']
COLOR = CAL['profiles']['astra_color']
CAL_ID = CAL['calibration_id']
TARGET = [320, 240]


class ManualClock:
    clock_kind = 'injected_clock'

    def __init__(self, start=0.0):
        self.t = float(start)

    def __call__(self):
        return self.t

    def advance(self, seconds):
        self.t += float(seconds)
        return self.t


class _StaticSource:
    """一次或多次返回构造好的帧；capture 时按当前时钟刷新 captured_at。"""

    def __init__(self, frames, clock=None):
        self.frames = list(frames)
        self.clock = clock
        self.kind = frames[0].source_kind

    def capture(self, include_depth):
        frame = copy.deepcopy(self.frames.pop(0) if len(self.frames) > 1 else self.frames[0])
        if self.clock is not None:
            frame.captured_at = float(self.clock())
        return frame


def _frame(frame_id='f-000001', profile='astra_color', size=(480, 640), depth_fill=1.0,
           depth_enabled=True, source_kind='robot', origin_kind=None,
           extrinsics_status='missing', T=None, captured_at=None,
           capture_clock='injected_clock', depth_disabled_reason=None):
    h, w = size
    prof = COLOR if profile == 'astra_color' else TWIN
    rgb = np.zeros((h, w, 3), dtype=np.uint8)
    depth = np.full((h, w), np.float32(depth_fill), dtype=np.float32) if depth_enabled else None
    return obs.Frame(
        frame_id, source_kind, 'regression', rgb, depth, prof['K'],
        np.eye(4) if T is None and extrinsics_status in ('simulation_assumed', 'verified') else T,
        CAL_ID, profile, distortion=prof['distortion'],
        extrinsics_id='regression_mount', extrinsics_status=extrinsics_status,
        origin_kind=origin_kind, captured_at=captured_at, capture_clock=capture_clock,
        depth_disabled_reason=depth_disabled_reason)


class Report:
    def __init__(self):
        self.cases = []

    def check(self, name, passed, detail=None):
        self.cases.append({'name': name, 'pass': bool(passed),
                           'detail': detail if detail is not None else {}})
        print('[%s] %s  %s' % ('PASS' if passed else 'FAIL', name,
                               json.dumps(detail or {}, ensure_ascii=False)[:200]))
        return bool(passed)


def component_cases(work, report):
    # ---- 1. 选点归属 ----
    clock = ManualClock(0.0)
    frame = _frame(captured_at=0.0)
    depth = frame.depth_m.copy()
    depth[239:242, 319:322] = 0.65
    small_src = _StaticSource([_frame(captured_at=0.0)], clock=clock)
    small_src.frames[0].depth_m = depth.copy()
    small_src.frames[0].__post_init__()
    unit = obs.ObservationUnit(small_src, clock=clock)
    unit.look('rgbd')
    r_small = unit.locate(point=TARGET, target_id='small_foreground')
    z_small = r_small['point_3d']['xyz'][2] if r_small['point_3d'] else None
    report.check('small_foreground_in_background_not_background_depth',
                 (z_small is not None and abs(z_small - 0.65) < 1e-4
                  and abs(z_small - 1.0) > 0.1)
                 or (r_small['status'] == '2d_only' and r_small['reject_reason']),
                 {'status': r_small['status'], 'reject_reason': r_small['reject_reason'],
                  'z': z_small, 'depth': r_small['depth']})

    hole_depth = depth.copy()
    hole_depth[239:242, 319:322] = 0.0
    hole_src = _StaticSource([_frame(captured_at=0.0)], clock=clock)
    hole_src.frames[0].depth_m = hole_depth
    hole_src.frames[0].__post_init__()
    unit_hole = obs.ObservationUnit(hole_src, clock=clock)
    unit_hole.look('rgbd')
    r_hole = unit_hole.locate(point=TARGET, target_id='hole')
    report.check('hole_center_returns_2d_only_not_background',
                 r_hole['status'] == '2d_only'
                 and r_hole['reject_reason'] == 'no_valid_depth_roi'
                 and r_hole['point_3d'] is None and r_hole['point_base'] is None
                 and r_hole['pixel_region'] is not None,
                 {'status': r_hole['status'], 'reject_reason': r_hole['reject_reason']})

    unit_plane = obs.ObservationUnit(_StaticSource([_frame(captured_at=0.0)], clock=clock),
                                     clock=clock)
    unit_plane.look('rgbd')
    r_plane = unit_plane.locate(point=TARGET, target_id='plane')
    report.check('clear_plane_control_locates_3d',
                 r_plane['status'] == 'located_3d'
                 and r_plane['point_3d'] is not None
                 and abs(r_plane['point_3d']['xyz'][2] - 1.0) < 1e-4
                 and r_plane['depth']['valid_ratio'] == 1.0
                 and r_plane['depth']['clusters'] == 1,
                 {'xyz': r_plane['point_3d']['xyz'] if r_plane['point_3d'] else None})

    # ---- 2. 时效：采集延迟与接收后过期分开 ----
    delayed = _frame(captured_at=time.monotonic() - 2.0, capture_clock='host_monotonic')
    unit_delayed = obs.ObservationUnit(_StaticSource([delayed]))
    look_delayed = unit_delayed.look('rgbd')
    r_delayed = unit_delayed.locate(point=TARGET, target_id='delayed')
    report.check('capture_delay_rejected_on_arrival',
                 r_delayed['status'] == 'rejected'
                 and r_delayed['reject_reason'] == 'stale_frame'
                 and r_delayed['point_3d'] is None
                 and 1.95 <= r_delayed['time']['capture_latency_s'] <= 2.5
                 and r_delayed['time']['post_receipt_s'] < 0.1
                 and r_delayed['time']['age_s'] >= 1.95
                 and look_delayed['time']['capture_latency_s'] >= 1.95
                 and look_delayed['time']['capture_clock'] == 'host_monotonic',
                 {'time': r_delayed['time']})

    clock_exp = ManualClock(100.0)
    unit_exp = obs.ObservationUnit(_StaticSource([_frame(captured_at=100.0)], clock=clock_exp),
                                   clock=clock_exp)
    unit_exp.look('rgbd')
    r_fresh_before = unit_exp.locate(point=TARGET, target_id='post_receipt')
    clock_exp.advance(0.31)
    r_expired = unit_exp.locate(point=TARGET, target_id='post_receipt')
    report.check('post_receipt_expiry_uses_local_clock',
                 r_fresh_before['status'] == 'located_3d'
                 and r_expired['status'] == 'rejected'
                 and r_expired['reject_reason'] == 'stale_frame'
                 and r_expired['point_3d'] is None
                 and abs(r_expired['time']['capture_latency_s']) < 1e-6
                 and abs(r_expired['time']['post_receipt_s'] - 0.31) < 1e-3
                 and abs(r_expired['time']['age_s'] - 0.31) < 1e-3,
                 {'time': r_expired['time']})

    # ---- 3. 外参：simulation_assumed 只适用于孪生来源 ----
    robot_frame = _frame(source_kind='robot', extrinsics_status='simulation_assumed',
                         captured_at=0.0)
    unit_robot = obs.ObservationUnit(_StaticSource([robot_frame], clock=clock), clock=clock)
    unit_robot.look('rgbd')
    r_robot = unit_robot.locate(point=TARGET, target_id='robot_extrin')
    report.check('robot_source_simulation_assumed_withholds_base',
                 r_robot['status'] == 'located_3d'
                 and r_robot['point_base'] is None
                 and r_robot['point_3d'] is not None
                 and r_robot['point_3d']['frame'] == 'astra_optical'
                 and r_robot['extrinsics']['usable'] is False
                 and r_robot['base_frame_withheld_reason']
                 == 'extrinsics_simulation_assumed_not_allowed_for_source',
                 {'reason': r_robot['base_frame_withheld_reason']})

    twin_frame = _frame(source_kind='twin', profile='twin_render',
                        extrinsics_status='simulation_assumed', captured_at=0.0)
    unit_twin = obs.ObservationUnit(_StaticSource([twin_frame], clock=clock), clock=clock)
    unit_twin.look('rgbd')
    r_twin = unit_twin.locate(point=TARGET, target_id='twin_extrin')
    report.check('twin_source_simulation_assumed_publishes_base',
                 r_twin['status'] == 'located_3d'
                 and r_twin['point_base'] is not None
                 and r_twin['point_3d']['frame'] == 'base_link'
                 and r_twin['extrinsics']['usable'] is True,
                 {'frame': r_twin['point_3d']['frame'] if r_twin['point_3d'] else None})

    # ---- 4. 证据校验：尺寸减半 + 清单哈希 ----
    resize = _frame(size=(240, 320), captured_at=0.0)
    unit_resize = obs.ObservationUnit(_StaticSource([resize], clock=clock), clock=clock)
    unit_resize.look('rgbd')
    r_resize = unit_resize.locate(point=[160, 120], target_id='resized')
    report.check('half_size_with_original_intrinsics_rejected',
                 r_resize['status'] == '2d_only'
                 and r_resize['reject_reason'] == 'calibration_mismatch'
                 and r_resize['point_3d'] is None and r_resize['point_base'] is None
                 and 'calibration_image_size_mismatch'
                 in (r_resize['calibration']['reason'] or ''),
                 {'reason': r_resize['calibration']['reason']})

    # 录制一份孪生来源会话，用于回放原始来源与哈希校验
    session_src = _StaticSource([_frame(
        frame_id='twin-000001', source_kind='twin', profile='twin_render',
        extrinsics_status='simulation_assumed', captured_at=0.0)], clock=clock)
    session = str(work / 'session_twin')
    obs.record_replay_session(obs.ObservationUnit(session_src, clock=clock), session,
                             count=1, mode='rgbd', session_id='regression-twin')
    replay = obs.ObservationUnit(obs.ReplayFrameSource(session, depth_enabled=True))
    look_rep = replay.look('rgbd')
    r_rep = replay.locate(point=TARGET, target_id='replay_twin')
    report.check('replay_keeps_original_twin_origin',
                 r_rep['status'] == 'located_3d'
                 and r_rep['point_3d']['frame'] == 'base_link'
                 and r_rep['source']['kind'] == 'replay'
                 and look_rep['source']['origin_kind'] == 'twin'
                 and look_rep['time']['clock'] == 'replay_clock',
                 {'origin': look_rep['source']['origin_kind'],
                  'clock': look_rep['time']['clock']})

    # 回放时钟过期：同一录制用 ReplayClock 推进 0.31 s 即过期
    replay_clock = obs.ReplayClock()
    replay_timed = obs.ObservationUnit(obs.ReplayFrameSource(
        session, depth_enabled=True, clock=replay_clock), clock=replay_clock)
    replay_timed.look('rgbd')
    r_rep_ok = replay_timed.locate(point=TARGET, target_id='replay_clock')
    replay_clock.advance(0.31)
    r_rep_stale = replay_timed.locate(point=TARGET, target_id='replay_clock')
    report.check('replay_uses_replay_clock_expiry',
                 r_rep_ok['status'] == 'located_3d'
                 and r_rep_stale['status'] == 'rejected'
                 and r_rep_stale['reject_reason'] == 'stale_frame'
                 and abs(r_rep_stale['time']['post_receipt_s'] - 0.31) < 1e-3,
                 {'time': r_rep_stale['time']})

    robot_session = vo._clone_session(session, str(work / 'session_robot_origin'))
    vo._edit_manifest(robot_session, lambda m: m['source'].update(
        kind='robot', origin_kind='robot'))
    replay_robot = obs.ObservationUnit(obs.ReplayFrameSource(robot_session, depth_enabled=True))
    replay_robot.look('rgbd')
    r_rep_robot = replay_robot.locate(point=TARGET, target_id='replay_robot')
    report.check('replay_robot_origin_simulation_assumed_withheld',
                 r_rep_robot['status'] == 'located_3d'
                 and r_rep_robot['point_base'] is None
                 and r_rep_robot['point_3d']['frame'] == 'astra_optical'
                 and r_rep_robot['base_frame_withheld_reason']
                 == 'extrinsics_simulation_assumed_not_allowed_for_source',
                 {'reason': r_rep_robot['base_frame_withheld_reason']})

    bad_hash = vo._clone_session(session, str(work / 'session_bad_hash'))
    vo._edit_manifest(bad_hash, lambda m: m['frames'][0].update(rgb_sha256='0' * 64))
    unit_hash = obs.ObservationUnit(obs.ReplayFrameSource(bad_hash, depth_enabled=True))
    hash_error = None
    try:
        unit_hash.look('rgbd')
    except (ValueError, RuntimeError) as error:
        hash_error = str(error)
    r_hash = unit_hash.locate(point=TARGET, target_id='bad_hash')
    report.check('manifest_hash_mismatch_blocks_3d',
                 hash_error is not None and 'rgb_sha256' in hash_error
                 and r_hash['status'] == 'rejected' and r_hash['point_3d'] is None,
                 {'error': hash_error, 'locate_status': r_hash['status']})

    # ---- 5. 实时层：新帧后旧三维点只留历史 ----
    clock_live = ManualClock(0.0)
    f1 = _frame('live-0001', source_kind='twin', profile='twin_render',
                extrinsics_status='simulation_assumed', captured_at=0.0)
    f2 = _frame('live-0002', source_kind='twin', profile='twin_render',
                depth_enabled=False, depth_disabled_reason='near_field_rgb_only',
                extrinsics_status='simulation_assumed', captured_at=0.0)
    unit_live = obs.ObservationUnit(_StaticSource([f1, f2], clock=clock_live), clock=clock_live)
    unit_live.look('rgbd')
    r_live_3d = unit_live.locate(point=TARGET, target_id='live_target')
    active_before = unit_live.active_observations()
    unit_live.look('rgb')
    r_live_2d = unit_live.locate(point=TARGET, target_id='live_target')
    active_after = unit_live.active_observations()
    superseded = [item for item in unit_live.invalidations
                  if item.get('observation_id') == r_live_3d['observation_id']
                  and item.get('reason') == 'superseded_by_new_look']
    report.check('new_rgb_frame_supersedes_old_3d_live_point',
                 r_live_3d['status'] == 'located_3d'
                 and len(active_before) == 1 and active_before[0]['point_3d'] is not None
                 and r_live_2d['status'] == '2d_only'
                 and r_live_2d['reject_reason'] == 'near_field_rgb_only'
                 and len(active_after) == 1
                 and all(item['point_3d'] is None for item in active_after)
                 and len(superseded) == 1
                 and superseded[0]['point_3d'] is not None,
                 {'active_after': active_after,
                  'superseded_reason': superseded[0]['reason'] if superseded else None})


class _Placeholder:
    """占位服务：在指定端口监听并回应 pong，用来确认验收脚本不会强杀它。"""

    def __init__(self, port):
        self.port = int(port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.bind(('127.0.0.1', self.port))
        self.sock.listen(4)
        self.sock.settimeout(0.2)
        self.running = True
        self.thread = threading.Thread(target=self._serve, daemon=True)
        self.thread.start()

    def _serve(self):
        while self.running:
            try:
                conn, _ = self.sock.accept()
            except socket.timeout:
                continue
            except OSError:
                return
            with conn:
                try:
                    conn.recv(16)
                    conn.sendall(b'pong')
                except OSError:
                    pass

    def alive(self):
        try:
            with socket.create_connection(('127.0.0.1', self.port), timeout=1.0) as conn:
                conn.sendall(b'ping')
                return conn.recv(16) == b'pong'
        except OSError:
            return False

    def close(self):
        self.running = False
        try:
            self.sock.close()
        except OSError:
            pass
        self.thread.join(timeout=1.0)


def process_and_output_safety(work, report):
    out_dir = work / 'verify_out'
    out_dir.mkdir(parents=True, exist_ok=True)
    sentinel = out_dir / 'preexisting_keep.txt'
    sentinel.write_text('别动我', encoding='utf-8')
    placeholder_port = vo._choose_port(None)
    placeholder = _Placeholder(placeholder_port)
    original_preferred = vo.PREFERRED_PORTS
    try:
        vo.PREFERRED_PORTS = (placeholder_port,) + original_preferred

        # 显式指定被占用端口：必须明确报错，且占位服务不受影响
        busy_error = None
        try:
            vo.run(port=placeholder_port, out_dir=str(work / 'busy_out'))
        except RuntimeError as error:
            busy_error = str(error)
        report.check('busy_port_errors_without_killing_placeholder',
                     busy_error is not None and str(placeholder_port) in busy_error
                     and placeholder.alive(),
                     {'port': placeholder_port, 'error': busy_error,
                      'placeholder_alive': placeholder.alive()})

        # 自动换端口跑完整验收：占位服务存活、预置文件原样保留、报告写新目录
        ok = vo.run(port=None, out_dir=str(out_dir))
        alive_after = placeholder.alive()
        sentinel_after = sentinel.read_text(encoding='utf-8') if sentinel.exists() else None
        reports = sorted(out_dir.glob('verify-*/observation_report.json'))
        summary = (json.loads(reports[-1].read_text(encoding='utf-8'))['summary']
                   if reports else None)
        report.check('auto_port_and_unique_work_dir_preserve_placeholder_and_files',
                     ok and alive_after and sentinel_after == '别动我'
                     and summary is not None and summary['passed'] == summary['total'],
                     {'ok': ok, 'placeholder_alive': alive_after,
                      'sentinel': sentinel_after,
                      'report': str(reports[-1]) if reports else None,
                      'summary': summary})
    finally:
        vo.PREFERRED_PORTS = original_preferred
        placeholder.close()

    # 启动异常收尾：坏场景启动失败后端口应释放、子进程不残留
    fail_port = vo._choose_port(None)
    start_error = None
    try:
        vo._start_twin('no_such_scene_for_regression.json', fail_port,
                       str(work / 'twin_fail.log'))
    except RuntimeError as error:
        start_error = str(error)
    report.check('startup_failure_cleans_own_process',
                 start_error is not None and vo._port_free(fail_port),
                 {'port': fail_port, 'error': start_error,
                  'port_free_after': vo._port_free(fail_port)})


def run(out_dir=None):
    root = Path(out_dir or (ROOT / '.workbuddy' / 'tmp' / 'observation_fp')).resolve()
    root.mkdir(parents=True, exist_ok=True)
    work = Path(tempfile.mkdtemp(prefix='regression-', dir=str(root))).resolve()
    report = Report()
    component_cases(work, report)
    process_and_output_safety(work, report)
    failed = [item['name'] for item in report.cases if not item['pass']]
    summary = {'passed': len(report.cases) - len(failed), 'total': len(report.cases),
               'failed': failed}
    path = work / 'regression_report.json'
    path.write_text(json.dumps({'summary': summary, 'cases': report.cases},
                               ensure_ascii=False, indent=2), encoding='utf-8')
    print('SUMMARY %d/%d pass, failed=%s' % (
        summary['passed'], summary['total'], failed or 'none'))
    print('report: %s' % path)
    return not failed


if __name__ == '__main__':
    raise SystemExit(0 if run() else 1)
