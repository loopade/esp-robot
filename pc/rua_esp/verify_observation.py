"""F1 + P 只读观测验收：look 与点选式 locate 接到孪生和回放。

    <python with numpy/cv2/mujoco> pc/rua_esp/verify_observation.py

覆盖（GOOSE_ARCHITECTURE.md 第 5、6、7「F1+P 只读观测」、8.1 节）：
  * 孪生 live：look(rgbd) + locate(point) 远场直接测量，与独立几何真值比较；
  * 回放：录一段孪生观测会话，只读回放后同一目标测量结果与 live 一致；
  * 近场对照：关闭整帧深度（源头 depth=0）后同一目标只回二维与原因；
  * 拒绝反例：标定版本/内参不匹配、深度洞、深度簇歧义、过期帧、外参缺失/未验证、
    非法点选/框选/无法解析的文本指物，以及实时层过期与显式失效；
  * 判定性：深度关断仍给三维、标定错仍发布车身点、回放丢深度/位姿、真值容差过宽等
    根假设若错，相应检查必然 FAIL（见 falsification 与各拒绝用例）。

输出写到工作区 .workbuddy/tmp/observation_fp/ 下每次新建的唯一运行目录，不写桌面；
不按端口强杀进程、不递归删除既有输出，只关闭本次启动的孪生进程。
"""
from __future__ import annotations

import argparse
import copy
import json
import os
import shutil
import socket
import subprocess
import sys
import tempfile
import time
import urllib.request
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
TWIN_DIR = HERE.parent / 'twin'
sys.path.insert(0, str(HERE))

import observation as obs  # noqa: E402
from camera import TwinCamera  # noqa: E402

TARGET = 'landmark_red'
PIXEL = [316, 252]
POINT_TOLERANCE_M = 0.005
PREFERRED_PORTS = (8899,)
PORT_SCAN_RANGE = range(8900, 8920)


class ManualClock:
    def __init__(self, start=0.0):
        self.t = float(start)

    def __call__(self):
        return self.t

    def advance(self, seconds):
        self.t += float(seconds)
        return self.t


def _url(port, path):
    return 'http://127.0.0.1:%d%s' % (port, path)


def _port_free(port):
    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    try:
        sock.bind(('127.0.0.1', int(port)))
        return True
    except OSError:
        return False
    finally:
        sock.close()


def _choose_port(requested=None):
    """选监听端口：显式端口被占用就明确报错退出；未指定则自动换空闲端口。"""
    if requested is not None:
        if not _port_free(requested):
            raise RuntimeError('端口 %d 已被占用；本脚本不会终止其他进程，请换 --port 或去掉该参数'
                               % int(requested))
        return int(requested)
    for port in tuple(PREFERRED_PORTS) + tuple(PORT_SCAN_RANGE):
        if _port_free(port):
            return int(port)
    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    try:
        sock.bind(('127.0.0.1', 0))
        return int(sock.getsockname()[1])
    finally:
        sock.close()


def _stop_process(proc):
    """只收尾自己启动的子进程。"""
    if proc is None or proc.poll() is not None:
        return
    try:
        proc.terminate()
        proc.wait(timeout=5)
    except Exception:
        try:
            proc.kill()
            proc.wait(timeout=5)
        except Exception:
            pass


def _start_twin(scene, port, log_path):
    """启动孪生并等它就绪；启动异常时也关闭自己的进程与日志。"""
    log = open(log_path, 'w', encoding='utf-8')
    proc = None
    try:
        proc = subprocess.Popen([sys.executable, 'server.py', '--scene', scene,
                                 '--view-port', str(port)],
                                cwd=str(TWIN_DIR), stdout=log, stderr=subprocess.STDOUT)
        end = time.time() + 45
        last = None
        while time.time() < end:
            if proc.poll() is not None:
                break
            try:
                with urllib.request.urlopen(_url(port, '/state'), timeout=1) as reply:
                    state = json.loads(reply.read().decode('utf-8'))
                last = state
                if 'landmark_red' in (state.get('objects') or {}):
                    return proc, log
            except Exception:
                pass
            time.sleep(0.3)
        raise RuntimeError('孪生没有就绪（scene=%s port=%d）：%s' % (
            scene, port, (last or {}).get('objects')))
    except BaseException:
        _stop_process(proc)
        try:
            log.close()
        except Exception:
            pass
        raise


def _ray_box_error(rec, frame, scene_path, target=TARGET):
    """独立几何真值：用标定内参 + 帧位姿把记录像素投到场景物体包围盒表面。"""
    scene = json.loads(Path(scene_path).read_text(encoding='utf-8'))
    obj = next(item for item in scene['objects'] if item['name'] == target)
    center = np.asarray(obj['pos'], dtype=np.float64)
    half = np.asarray(obj['half_extent'], dtype=np.float64)
    profile = obs.load_calibration_profiles()['profiles'][frame.calibration_mode]
    K = profile['K']
    T = frame.T_base_from_optical
    u, v = rec['point_optical']['pixel_uv']
    direction_cam = np.array([(u - K[0, 2]) / K[0, 0],
                              (v - K[1, 2]) / K[1, 1], 1.0])
    origin = T[:3, 3]
    direction = T[:3, :3] @ direction_cam
    direction /= np.linalg.norm(direction)
    t_min, t_max = -np.inf, np.inf
    for axis in range(3):
        if abs(direction[axis]) < 1e-12:
            continue
        t1 = ((center[axis] - half[axis]) - origin[axis]) / direction[axis]
        t2 = ((center[axis] + half[axis]) - origin[axis]) / direction[axis]
        t_min = max(t_min, min(t1, t2))
        t_max = min(t_max, max(t1, t2))
    if t_min > t_max:
        raise RuntimeError('射线没有命中目标包围盒')
    truth = origin + t_min * direction
    measured = np.asarray(rec['point_base']['xyz'], dtype=np.float64)
    return float(np.linalg.norm(measured - truth) * 1000.0), truth, center


class Report:
    def __init__(self):
        self.cases = []

    def check(self, name, passed, detail=None):
        self.cases.append({'name': name, 'pass': bool(passed),
                           'detail': detail if detail is not None else {}})
        print('[%s] %s%s' % ('PASS' if passed else 'FAIL', name,
                             '' if detail is None else '  ' + json.dumps(detail,
                                                                          ensure_ascii=False)[:220]))
        return bool(passed)


def _clone_session(src, dst):
    if os.path.exists(dst):
        raise FileExistsError('拒绝覆盖既有目录: %s' % dst)
    shutil.copytree(src, dst)
    return dst


def _edit_manifest(session_dir, editor):
    path = Path(session_dir) / 'manifest.json'
    manifest = json.loads(path.read_text(encoding='utf-8'))
    editor(manifest)
    path.write_text(json.dumps(manifest, ensure_ascii=False, indent=2), encoding='utf-8')


def _far_locate(session_dir, depth_enabled=True, **kwargs):
    unit = obs.ObservationUnit(obs.ReplayFrameSource(session_dir, depth_enabled=depth_enabled))
    look = unit.look('rgbd')
    rec = unit.locate(**kwargs)
    return unit, look, rec


def run(port=None, out_dir=None):
    chosen_port = _choose_port(port)
    out = Path(out_dir or (ROOT / '.workbuddy' / 'tmp' / 'observation_fp')).resolve()
    out.mkdir(parents=True, exist_ok=True)
    work = Path(tempfile.mkdtemp(prefix='verify-', dir=str(out))).resolve()
    report = Report()
    scene = str(TWIN_DIR / 'scene_mobility.json')
    proc = log = None
    try:
        proc, log = _start_twin('scene_mobility.json', chosen_port, str(work / 'twin.log'))
        base_url = 'http://127.0.0.1:%d' % chosen_port

        # ---- 1. 孪生远场：同一目标的 RGB-D 直接测量 ----
        unit = obs.ObservationUnit(obs.TwinFrameSource(base_url, 'astra'))
        look = unit.look('rgbd')
        frame = unit.last_frame
        rec = unit.locate(point=PIXEL, target_id=TARGET)
        json.dumps(rec, ensure_ascii=False)
        required = ('target_id', 'selection', 'evidence_frames', 'pixel_region',
                    'calibration_id', 'depth', 'point_3d', 'source', 'time',
                    'error_range_m', 'reject_reason', 'status')
        report.check('twin_far_record_fields',
                     all(key in rec for key in required)
                     and rec['evidence_frames'] == [look['frame_id']]
                     and rec['source']['kind'] == 'twin'
                     and rec['time']['captured_at'] is not None
                     and rec['calibration']['match'] is True,
                     {'frame_id': look['frame_id'], 'time': rec['time'],
                      'calibration': rec['calibration']})
        report.check('twin_far_look_depth',
                     look['depth_enabled'] and look['depth'] is not None
                     and look['depth']['rendered'] is True
                     and look['depth']['valid_ratio'] == 1.0,
                     look['depth'])
        report.check('twin_far_located_base',
                     rec['status'] == 'located_3d' and rec['reject_reason'] is None
                     and rec['point_3d']['frame'] == 'base_link'
                     and rec['depth']['valid_ratio'] == 1.0
                     and rec['depth']['clusters'] == 1
                     and rec['point_3d']['xyz'] is not None,
                     {'xyz': rec['point_3d']['xyz'],
                      'depth': rec['depth']['depth_median_m'],
                      'error_range_m': rec['error_range_m']})
        err_mm, truth, center = _ray_box_error(rec, frame, scene)
        report.check('twin_far_vs_independent_geometry',
                     err_mm <= POINT_TOLERANCE_M * 1000.0,
                     {'error_mm': round(err_mm, 3), 'truth': truth.round(5).tolist()})
        # 判定性：若把物体中心或错误内参当真值，误差必须超过容差，证明阈值有区分力。
        # 孪生渲染用彩色口内参；深度口内参（fx 577.9 vs 544.3）作为「错口径」对照。
        center_err_mm = float(np.linalg.norm(
            np.asarray(rec['point_base']['xyz']) - center) * 1000.0)
        with open(obs.DEFAULT_CALIBRATION, 'r', encoding='utf-8') as handle:
            depth_section = json.load(handle)['depth']
        wrong_k = np.array([[depth_section['fx'], 0.0, depth_section['cx']],
                            [0.0, depth_section['fy'], depth_section['cy']],
                            [0.0, 0.0, 1.0]], dtype=np.float64)
        T0 = frame.T_base_from_optical
        u, v = rec['point_optical']['pixel_uv']
        dir_c = T0[:3, :3] @ np.array([(u - wrong_k[0, 2]) / wrong_k[0, 0],
                                       (v - wrong_k[1, 2]) / wrong_k[1, 1], 1.0])
        dir_c /= np.linalg.norm(dir_c)
        o = T0[:3, 3]
        tmin = -np.inf
        for axis in range(3):
            if abs(dir_c[axis]) < 1e-12:
                continue
            t1 = ((center[axis] - 0.03) - o[axis]) / dir_c[axis]
            t2 = ((center[axis] + 0.03) - o[axis]) / dir_c[axis]
            tmin = max(tmin, min(t1, t2))
        wrong_k_err_mm = float(np.linalg.norm(
            np.asarray(rec['point_base']['xyz']) - (o + tmin * dir_c)) * 1000.0)
        report.check('falsification_tolerance_discriminates',
                     center_err_mm > POINT_TOLERANCE_M * 1000.0
                     and wrong_k_err_mm > POINT_TOLERANCE_M * 1000.0,
                     {'center_error_mm': round(center_err_mm, 3),
                      'wrong_depth_K_error_mm': round(wrong_k_err_mm, 3)})

        # ---- 2. 录制 → 只读回放：同一帧同一目标结果一致 ----
        session = work / 'recorded_session'
        obs.record_replay_session(unit, str(session), count=1, mode='rgbd',
                                  session_id='verify-twin-mobility',
                                  note='verify_observation.py twin capture')
        live_rec = unit.locate(point=PIXEL, target_id=TARGET)
        live_frame = unit.last_frame
        manifest = json.loads((session / 'manifest.json').read_text(encoding='utf-8'))
        unit_rep = obs.ObservationUnit(
            obs.ReplayFrameSource(str(session), depth_enabled=True))
        look_rep = unit_rep.look('rgbd')
        rec_rep = unit_rep.locate(point=PIXEL, target_id=TARGET)
        json.dumps(rec_rep, ensure_ascii=False)
        report.check('replay_evidence_binding',
                     look_rep['frame_id'] == live_frame.frame_id
                     == manifest['frames'][0]['frame_id']
                     and look_rep['source']['kind'] == 'replay'
                     and look_rep['rgb_sha256'] == live_frame.rgb_sha256
                     == manifest['frames'][0]['rgb_sha256'],
                     {'frame_id': look_rep['frame_id'],
                      'source': look_rep['source']})
        diff = float(np.linalg.norm(
            np.asarray(rec_rep['point_3d']['xyz'])
            - np.asarray(live_rec['point_3d']['xyz'])))
        report.check('replay_far_matches_live',
                     rec_rep['status'] == 'located_3d'
                     and rec_rep['point_3d']['frame'] == 'base_link'
                     and diff < 1e-4
                     and rec_rep['pixel_region'] == live_rec['pixel_region']
                     and rec_rep['calibration']['id'] == live_rec['calibration']['id']
                     and rec_rep['calibration']['mode'] == live_rec['calibration']['mode']
                     and rec_rep['source']['kind'] == 'replay'
                     and rec_rep['source']['depth_source'] == 'current_frame_depth',
                     {'xyz_diff_m': diff, 'xyz': rec_rep['point_3d']['xyz']})
        err_rep_mm, _, _ = _ray_box_error(rec_rep, unit_rep.last_frame, scene)
        report.check('replay_far_vs_independent_geometry',
                     err_rep_mm <= POINT_TOLERANCE_M * 1000.0,
                     {'error_mm': round(err_rep_mm, 3)})

        # ---- 3. 近场：关闭整帧深度后的对照 ----
        unit_nf = obs.ObservationUnit(obs.TwinFrameSource(base_url, 'astra'))
        look_nf = unit_nf.look('rgb')
        rec_nf = unit_nf.locate(point=PIXEL, target_id=TARGET)
        with urllib.request.urlopen(_url(chosen_port, '/capture?camera=astra&depth=0'),
                                    timeout=5) as reply:
            raw_nf = np.load(__import__('io').BytesIO(reply.read()), allow_pickle=False)
            raw_keys = list(raw_nf.keys())
            raw_depth_rendered = bool(raw_nf['depth_rendered'])
        report.check('near_twin_look_rgb_no_depth',
                     look_nf['depth_enabled'] is False
                     and look_nf['depth'] is None
                     and look_nf['depth_status'] == 'near_field_rgb_only'
                     and 'depth_m' not in raw_keys
                     and raw_depth_rendered is False,
                     {'raw_keys': raw_keys, 'depth_status': look_nf['depth_status']})
        report.check('near_twin_locate_2d_only',
                     rec_nf['status'] == '2d_only'
                     and rec_nf['reject_reason'] == 'near_field_rgb_only'
                     and rec_nf['point_3d'] is None and rec_nf['depth'] is None
                     and rec_nf['pixel_region'] == rec['pixel_region']
                     and rec_nf['selection'] == rec['selection']
                     and rec_nf['source']['depth_source'] is None,
                     {'reason': rec_nf['reject_reason'],
                      'pixel_region': rec_nf['pixel_region']})
        unit_rnf = obs.ObservationUnit(
            obs.ReplayFrameSource(str(session), depth_enabled=False))
        look_rnf = unit_rnf.look('rgb')
        rec_rnf = unit_rnf.locate(point=PIXEL, target_id=TARGET)
        replay_depth_refused = False
        try:
            unit_rnf.look('rgbd')
        except PermissionError:
            replay_depth_refused = True
        report.check('near_replay_2d_only_and_depth_unread',
                     look_rnf['depth'] is None
                     and rec_rnf['status'] == '2d_only'
                     and rec_rnf['reject_reason'] == 'near_field_rgb_only'
                     and rec_rnf['point_3d'] is None
                     and rec_rnf['pixel_region'] == rec_rep['pixel_region']
                     and replay_depth_refused,
                     {'reason': rec_rnf['reject_reason'],
                      'depth_refused': replay_depth_refused})
        # 删掉深度文件后近场回放仍可出二维，证明它没有在后台读深度。
        session_nodepth = _clone_session(str(session), str(work / 'session_no_depth_file'))
        os.remove(str(Path(session_nodepth) / 'frames' / 'frame-000.npy'))
        unit_nd = obs.ObservationUnit(
            obs.ReplayFrameSource(session_nodepth, depth_enabled=False))
        look_nd = unit_nd.look('rgb')
        rec_nd = unit_nd.locate(point=PIXEL, target_id=TARGET)
        report.check('near_replay_never_reads_depth_file',
                     look_nd['depth'] is None and rec_nd['status'] == '2d_only'
                     and rec_nd['reject_reason'] == 'near_field_rgb_only',
                     {'reason': rec_nd['reject_reason']})

        # ---- 4. 拒绝反例 ----
        # 4a 标定版本不匹配（id 被换）
        bad_id = _clone_session(str(session), str(work / 'session_bad_calib_id'))
        _edit_manifest(bad_id, lambda m: m['frames'][0].update(
            calibration_id='astra_pro_plus_050F'))
        _, _, r_bad_id = _far_locate(bad_id, point=PIXEL, target_id=TARGET)
        report.check('reject_calibration_id_mismatch',
                     r_bad_id['status'] == '2d_only'
                     and r_bad_id['reject_reason'] == 'calibration_mismatch'
                     and r_bad_id['point_3d'] is None and r_bad_id['depth'] is None
                     and r_bad_id['pixel_region'] is not None
                     and r_bad_id['calibration']['match'] is False
                     and 'calibration_id_mismatch' in (r_bad_id['calibration']['reason'] or ''),
                     {'reason': r_bad_id['reject_reason'],
                      'detail': r_bad_id['calibration']['reason']})
        # 4b 标定内参不匹配（id 不变，把深度口内参塞进 twin_render 模式）
        bad_k = _clone_session(str(session), str(work / 'session_bad_calib_k'))
        wrong_k_list = wrong_k.tolist()

        def _set_k(m):
            m['frames'][0]['intrinsic_K'] = wrong_k_list
        _edit_manifest(bad_k, _set_k)
        _, _, r_bad_k = _far_locate(bad_k, point=PIXEL, target_id=TARGET)
        report.check('reject_calibration_intrinsics_mismatch',
                     r_bad_k['status'] == '2d_only'
                     and r_bad_k['reject_reason'] == 'calibration_mismatch'
                     and r_bad_k['point_3d'] is None
                     and _far_locate(bad_k, point=PIXEL, target_id=TARGET)[2][
                         'calibration']['match'] is False
                     and 'calibration_intrinsics_mismatch'
                     in (r_bad_k['calibration']['reason'] or ''),
                     {'detail': r_bad_k['calibration']['reason']})
        # 4c 深度洞：ROI 内深度全零
        hole = _clone_session(str(session), str(work / 'session_depth_hole'))
        depth_path = Path(hole) / 'frames' / 'frame-000.npy'
        depth = np.load(str(depth_path))
        depth = depth.copy()
        depth[230:276, 294:340] = 0.0
        np.save(str(depth_path), depth)
        _, _, r_hole = _far_locate(hole, point=PIXEL, target_id=TARGET)
        report.check('reject_depth_hole',
                     r_hole['status'] == '2d_only'
                     and r_hole['reject_reason'] == 'no_valid_depth_roi'
                     and r_hole['depth']['valid_ratio'] == 0.0
                     and r_hole['point_3d'] is None
                     and r_hole['pixel_region'] is not None,
                     {'reason': r_hole['reject_reason'],
                      'depth': r_hole['depth']})
        # 4d 深度簇歧义：框选横跨目标与背景
        unit_amb = obs.ObservationUnit(obs.ReplayFrameSource(str(session), depth_enabled=True))
        unit_amb.look('rgbd')
        r_amb = unit_amb.locate(box=[280, 230, 350, 400], target_id=TARGET)
        report.check('reject_depth_clusters_ambiguous',
                     r_amb['status'] == '2d_only'
                     and r_amb['reject_reason'] == 'depth_clusters_ambiguous'
                     and r_amb['point_3d'] is None
                     and r_amb['depth']['significant_clusters'] > 1
                     and r_amb['pixel_region'] is not None,
                     {'reason': r_amb['reject_reason'],
                      'clusters': r_amb['depth']['significant_clusters']})
        # 4e 过期帧：接收后经过超过 300 ms 预算即拒绝三维点，重新 look 后恢复
        unit_stale = obs.ObservationUnit(obs.TwinFrameSource(base_url, 'astra'))
        look_stale = unit_stale.look('rgbd')
        latency = unit_stale.last_frame.capture_latency_s
        time.sleep(0.35)
        r_stale = unit_stale.locate(point=PIXEL, target_id=TARGET)
        look_fresh = unit_stale.look('rgbd')
        r_fresh = unit_stale.locate(point=PIXEL, target_id=TARGET)
        report.check('reject_stale_frame',
                     r_stale['status'] == 'rejected'
                     and r_stale['reject_reason'] == 'stale_frame'
                     and r_stale['point_3d'] is None
                     and r_stale['pixel_region'] is not None
                     and abs(r_stale['time']['capture_latency_s'] - latency) < 1e-3
                     and 0.32 <= r_stale['time']['post_receipt_s'] <= 1.0
                     and r_stale['time']['age_s'] > 0.3
                     and r_fresh['status'] == 'located_3d'
                     and look_stale['frame_id'] != look_fresh['frame_id'],
                     {'stale_age_s': r_stale['time']['age_s'],
                      'capture_latency_s': r_stale['time']['capture_latency_s'],
                      'post_receipt_s': r_stale['time']['post_receipt_s'],
                      'fresh_status': r_fresh['status']})
        # 4f 外参缺失/未验证：不发布车身点，只保留光学系点
        noext = _clone_session(str(session), str(work / 'session_no_extrinsics'))
        _edit_manifest(noext, lambda m: m['frames'][0].update(
            T_base_from_optical=None, extrinsics_status='missing'))
        _, _, r_noext = _far_locate(noext, point=PIXEL, target_id=TARGET)
        unverified = _clone_session(str(session), str(work / 'session_unverified_extrinsics'))
        _edit_manifest(unverified, lambda m: m['frames'][0].update(
            extrinsics_status='unverified'))
        _, _, r_unver = _far_locate(unverified, point=PIXEL, target_id=TARGET)
        optical_diff = float(np.linalg.norm(
            np.asarray(r_noext['point_3d']['xyz'])
            - np.asarray(rec['point_optical']['xyz'])))
        report.check('withhold_base_without_verified_extrinsics',
                     r_noext['status'] == 'located_3d'
                     and r_noext['point_3d']['frame'] == 'astra_optical'
                     and r_noext['point_base'] is None
                     and r_noext['base_frame_withheld_reason'] == 'extrinsics_missing'
                     and r_noext['extrinsics']['usable'] is False
                     and optical_diff < 1e-4
                     and r_unver['point_3d']['frame'] == 'astra_optical'
                     and r_unver['point_base'] is None
                     and r_unver['base_frame_withheld_reason'] == 'extrinsics_unverified',
                     {'missing_reason': r_noext['base_frame_withheld_reason'],
                      'unverified_reason': r_unver['base_frame_withheld_reason'],
                      'optical_diff_m': optical_diff})
        # 4g 非法选择
        unit_inv = obs.ObservationUnit(obs.ReplayFrameSource(str(session), depth_enabled=True))
        unit_inv.look('rgbd')
        cases = {
            'point_out_of_frame': dict(point=[700, 252]),
            'invalid_box': dict(box=[10, 10, 5, 5]),
            'box_outside_frame': dict(box=[700, 700, 800, 800]),
            'multiple_selections': dict(point=PIXEL, box=[300, 240, 330, 265]),
            'missing_selection': dict(),
            'text_unparsed': dict(text='那个东西'),
        }
        bad = []
        for expected, kwargs in cases.items():
            r = unit_inv.locate(**kwargs)
            if not (r['status'] == 'rejected' and r['reject_reason'] == expected):
                bad.append((expected, r['status'], r['reject_reason']))
        report.check('reject_invalid_selections', not bad, {'bad': bad})
        r_cat = unit_inv.locate(text='红色杯子')
        report.check('reject_text_unparsed_unsupported_category',
                     r_cat['status'] == 'rejected'
                     and r_cat['reject_reason'] == 'text_unparsed'
                     and r_cat['candidates'] == []
                     and r_cat['clarification'] is None,
                     {'status': r_cat['status'], 'reason': r_cat['reject_reason']})

        # ---- 5. 实时层过期与显式失效 ----
        clock_live = obs.ReplayClock()
        unit_live = obs.ObservationUnit(
            obs.ReplayFrameSource(str(session), depth_enabled=True, clock=clock_live),
            clock=clock_live)
        unit_live.look('rgbd')
        r_live = unit_live.locate(point=PIXEL, target_id=TARGET)
        active1 = unit_live.active_observations()
        clock_live.advance(0.31)
        active2 = unit_live.active_observations()
        expired = [item for item in unit_live.invalidations
                   if item.get('observation_id') == r_live['observation_id']
                   and item.get('reason') == 'expired']
        unit_live.look('rgbd')
        r_live2 = unit_live.locate(point=PIXEL, target_id=TARGET)
        removed = unit_live.invalidate(r_live2['observation_id'], 'target_moved')
        active3 = unit_live.active_observations()
        moved = [item for item in unit_live.invalidations
                 if item.get('observation_id') == r_live2['observation_id']
                 and item.get('reason') == 'target_moved']
        report.check('realtime_layer_expiry_and_invalidate',
                     len(active1) == 1 and active2 == [] and len(expired) == 1
                     and removed is True and active3 == [] and len(moved) == 1,
                     {'active_before': len(active1), 'active_after_expiry': len(active2),
                      'expired_records': len(expired), 'explicit_removed': removed})
    finally:
        _stop_process(proc)
        if log is not None:
            try:
                log.close()
            except Exception:
                pass

    failed = [item['name'] for item in report.cases if not item['pass']]
    summary = {'passed': len(report.cases) - len(failed),
               'total': len(report.cases), 'failed': failed,
               'tolerance_m': POINT_TOLERANCE_M}
    output = {'summary': summary, 'cases': report.cases}
    report_path = work / 'observation_report.json'
    report_path.write_text(
        json.dumps(output, ensure_ascii=False, indent=2), encoding='utf-8')
    print('SUMMARY %d/%d pass, failed=%s' % (
        summary['passed'], summary['total'], failed or 'none'))
    print('report: %s' % report_path)
    return not failed


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--port', type=int, default=None,
                        help='指定端口；被占用则报错退出。缺省自动选空闲端口（先试 8899）')
    parser.add_argument('--out', default=None)
    args = parser.parse_args()
    try:
        ok = run(args.port, args.out)
    except RuntimeError as error:
        print('ERROR: %s' % error, file=sys.stderr)
        return 1
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
