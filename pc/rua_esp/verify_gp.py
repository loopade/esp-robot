"""任务 G + P 软件回归：中文指物、跟踪、文本停靠与抓取分阶段记录。

    <python with numpy/cv2/mujoco> pc/rua_esp/verify_gp.py

场景 `pc/twin/scene_grounding.json` 从 `scene_parking.json` 派生：目标红块从
x=0.50 改到 x=0.46（换目标位置），保留同一 assumed camera 安装位与桌面。
同类物、遮挡、转向与预置位场景都由本脚本在临时目录派生，不修改正式场景。

验证内容（GOOSE_ARCHITECTURE.md 第 5.2 节第 2 步、第 5.4 节、第 7 节、第 8.1、8.4 节）：
  G 组（测量与跟踪）：中文指物唯一候选/候选来源、无候选与无法解析拒绝、同类物歧义
    与 clarification 追问载荷、左/右选定与重新指认、遮挡/转向跟踪丢失撤下实时点并
    保留二维原因、近场纯 RGB 只回二维及三维恢复、逐帧 history 绑定帧号/位姿/标定
    且三维点可重投影回采样像素（残差有界）。
  P 组（运动与停靠）：中文指物观测直接驱动同一套可达性/停靠工具；观测点 Z 变化时
    接近路径与已验证 trajectory.build 几何一致（预抓点高度固定 0.300 m 的回归检查）；
    收臂直行、停车 disarm、新帧重新定位复核、旧观测退入历史、近场 RGB 确认。
  8.4 分阶段记录：主链路文字指物停靠 → 按观测规划轨迹尝试抓取，独立真值记录
    抓取/持物/交付各自结果；另设预置对齐位对照（不计入自动停靠链路）验证已验证
    抓取轨迹的抬升、抬升后车载相机不可判读、高抬平移持物与下降滑脱能力边界。
    仿真真值只用于独立评测与阶段记录，不传给规划器或观测工具。

停车后用 RGB-D 规划，RGB 只测接口，未验证近场闭环。实机抓取/持物/交付待实测；
10 个台架实测可达位姿仍缺真机数据。
"""
from __future__ import annotations

import copy
import json
import math
import os
import shutil
import sys
import tempfile
import time
from pathlib import Path

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
TWIN_DIR = os.path.normpath(os.path.join(HERE, '..', 'twin'))
sys.path.insert(0, HERE)
sys.path.insert(0, TWIN_DIR)

import grounding                     # noqa: E402
import observation as core           # noqa: E402
import reachability as rc            # noqa: E402
import trajectory as tj              # noqa: E402
from verify_reachability import (    # noqa: E402
    Rig, TwinCollisionOracle, STOW_DEG,
)

SCENE = os.path.join(TWIN_DIR, 'scene_grounding.json')
CALIBRATION = os.path.normpath(os.path.join(HERE, '..', 'calibration',
                                            'astra_pro_plus_060F.json'))
REPORT = os.path.join(HERE, 'runs', 'verify_gp_report.json')
TEXT = '红色方块'
LEFT_TEXT = '左边那个红色方块'
RIGHT_TEXT = '右边那个红色方块'
POINT_TOLERANCE_M = 0.005
REPROJECTION_TOL_PX = 0.05
NOMINAL_XY = (0.240, 0.060)
STANCE_TOL_M = 0.02
HALT_REASONS = ('tracking_lost', 'tracking_lost_occluded',
                'tracking_lost_out_of_view')
# 旧观测退入历史的原因：无跟踪点选为 superseded_by_new_look；有活动文本跟踪时
# 新帧轻量跟踪推进以 tracked_frame_updated 替换上一帧观测。
RETIRE_REASONS = ('superseded_by_new_look', 'tracked_frame_updated')


class Report:
    def __init__(self):
        self.cases = []

    def check(self, name, passed, detail=None, group='G'):
        self.cases.append({'name': name, 'group': group, 'pass': bool(passed),
                           'detail': detail if detail is not None else {}})
        print('[%s] %s  %s' % ('PASS' if passed else 'FAIL', name,
                               json.dumps(detail or {}, ensure_ascii=False)[:240]),
              flush=True)
        return bool(passed)


def _scene(workdir, base, name, *, target=None, robot_pos=None, extra=None):
    scene = copy.deepcopy(base)
    scene['camera']['calibration'] = os.path.abspath(CALIBRATION)
    if target is not None:
        for item in scene['objects']:
            if item['name'] == 'block':
                item['pos'] = list(target)
    if robot_pos is not None:
        scene['robot']['pos'] = list(robot_pos)
    if extra:
        scene['objects'].extend(copy.deepcopy(extra))
    path = os.path.join(workdir, name)
    with open(path, 'w', encoding='utf-8') as handle:
        json.dump(scene, handle, ensure_ascii=False, indent=1)
    return path


def _load_scene(path):
    with open(path, 'r', encoding='utf-8') as handle:
        return json.load(handle)


def _decoy(y=0.12):
    return {'name': 'block_red2', 'shape': 'box',
            'half_extent': [0.02, 0.007, 0.08], 'pos': [0.46, y, 0.08],
            'mass': 0.005, 'rgba': [0.9, 0.15, 0.1, 1.0],
            'friction': [2.0, 0.1, 0.001], 'yaw': 0.0,
            'source': 'G+P 验收临时同类红块（仅测试场景）',
            'solref': [0.004, 1.0]}


def _occluder():
    return {'name': 'occluder', 'shape': 'box', 'half_extent': [0.005, 0.04, 0.08],
            'pos': [0.30, 0.06, 0.08], 'mass': 0.2,
            'rgba': [0.35, 0.35, 0.38, 1.0], 'static': True,
            'friction': [0.9, 0.02, 0.001],
            'source': 'G+P 验收临时静态遮挡板（仅测试场景）'}


def _ray_box_error(record, frame, target_obj):
    """独立几何真值：从记录像素沿帧位姿射线求交场景目标包围盒。"""
    center = np.asarray(target_obj['pos'], dtype=np.float64)
    half = np.asarray(target_obj['half_extent'], dtype=np.float64)
    profile = core.load_calibration_profiles()['profiles'][frame.calibration_mode]
    K = profile['K']
    T = frame.T_base_from_optical
    u, v = record['point_optical']['pixel_uv']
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
    measured = np.asarray(record['point_base']['xyz'], dtype=np.float64)
    return float(np.linalg.norm(measured - truth) * 1000.0), truth, center


def _history_checks(unit):
    """逐帧 history：绑定帧号/位姿/标定，三维点可经该帧位姿与内参回到采样像素。"""
    tracker = unit.tracker
    if tracker is None:
        return {'ok': False, 'reason': 'no_tracker'}
    profile = unit.calibration['profiles']['twin_render']
    K = profile['K']
    bad = []
    residuals = []
    frames_checked = 0
    for index, entry in enumerate(tracker['history']):
        if entry.get('point_base_xyz') is None:
            continue
        if entry.get('status') != 'located_3d':
            bad.append((index, 'unexpected_status:%s' % entry.get('status')))
            continue
        frames_checked += 1
        pose = entry.get('pose') or {}
        T_entry = pose.get('T_base_from_optical')
        if T_entry is None:
            bad.append((index, 'missing_pose'))
            continue
        T_entry = np.asarray(T_entry, dtype=np.float64)
        if T_entry.shape != (4, 4) or not np.isfinite(T_entry).all():
            bad.append((index, 'bad_pose'))
            continue
        if entry.get('calibration_id') != unit.calibration['calibration_id'] \
                or entry.get('calibration_mode') != 'twin_render' \
                or entry.get('captured_at') is None \
                or entry.get('depth_available') is not True:
            bad.append((index, 'missing_binding_fields'))
            continue
        frame = unit.frames.get(entry['frame_id'])
        if frame is not None and frame.T_base_from_optical is not None:
            if not np.allclose(T_entry, frame.T_base_from_optical, atol=1e-5):
                bad.append((index, 'pose_differs_from_frame'))
                continue
        uv = grounding.reproject_point(entry['point_base_xyz'], T_entry,
                                       K, profile['distortion'])
        if uv is None:
            bad.append((index, 'reproject_none'))
            continue
        sample = entry['sample_uv']
        residual = float(math.hypot(uv[0] - sample[0], uv[1] - sample[1]))
        stored = entry.get('reprojection') or {}
        if stored.get('pixel_uv') is None or stored.get('residual_px') is None:
            bad.append((index, 'missing_reprojection'))
            continue
        if (abs(uv[0] - stored['pixel_uv'][0]) > 1e-3
                or abs(uv[1] - stored['pixel_uv'][1]) > 1e-3
                or abs(residual - stored['residual_px']) > 1e-3):
            bad.append((index, 'reprojection_mismatch'))
        if residual > REPROJECTION_TOL_PX:
            bad.append((index, 'residual_too_large'))
        bbox = entry['pixel_region']['xyxy']
        margin = core.PATCH_RADIUS + 1
        if not (bbox[0] - margin <= uv[0] <= bbox[2] + margin
                and bbox[1] - margin <= uv[1] <= bbox[3] + margin):
            bad.append((index, 'reprojected_outside_region'))
        residuals.append(residual)
    return {
        'ok': not bad and frames_checked > 0,
        'entries_with_point': frames_checked,
        'history_len': len(tracker['history']),
        'max_residual_px': round(max(residuals), 6) if residuals else None,
        'bad': bad,
    }


def _turn(rig, left, right, seconds=0.06):
    rig.step(seconds, left=left, right=right, armed=True)
    return rig.stop_chassis()


def park_by_text(rig, oracle, max_attempts=18, text=TEXT, snapshot=None):
    """确定性文本停靠流程：look+locate(text) → 判不可达 → 选站位 → 收臂行驶停车 → 新帧复核。"""
    trace = {'attempts': [], 'stowed_ok': rig.stow_arm()}
    if trace['stowed_ok']:
        rig.arm_max_dev_deg = 0.0
    look = rig.unit.look('rgbd')
    if snapshot:
        snapshot('start', rig.unit.last_frame.rgb)
    obs = rig.unit.locate(text=text)
    if obs.get('status') != 'located_3d':
        return {'success': False, 'reason': 'initial_target_not_located_3d',
                'initial_observation': obs, 'trace': trace}
    initial = {
        'observation_id': obs['observation_id'],
        'frame_id': obs['evidence_frames'][0],
        'point_base_m': list(obs['point_3d']['xyz']),
        'status': obs['status'],
        'look': look,
        'candidate': (obs.get('candidates') or [None])[0],
    }
    plan0 = rc.plan_from_observation(obs, current_joints_deg=STOW_DEG,
                                     collision_check=oracle)
    stance = rc.propose_stance(obs['point_3d']['xyz'])
    trace['initial_plan'] = {'status': plan0['status'], 'reason': plan0['reason'],
                             'nearest_deviation_m': (
                                 plan0.get('endpoint', {}).get('nearest_reachable', {})
                                 .get('deviation_m'))}
    trace['stance'] = {'status': stance['status'], 'reason': stance['reason'],
                       'forward_m': stance.get('forward_m'),
                       'lateral_m': stance.get('lateral_m'),
                       'workspace_check': stance.get('workspace_check')}
    if plan0['status'] == 'reachable':
        return {'success': False, 'reason': 'target_already_reachable_before_stance',
                'initial': initial, 'trace': trace}
    if stance['status'] != 'stance_proposed':
        return {'success': False,
                'reason': 'no_stance_proposal:%s' % stance['reason'],
                'initial': initial, 'trace': trace}

    latest_obs, latest_look = obs, look
    latest_plan = plan0
    nom_x, nom_y = NOMINAL_XY
    for attempt in range(max_attempts):
        point = latest_obs['point_3d']['xyz']
        error_x = float(point[0]) - nom_x
        stance_now = rc.propose_stance(point)
        trace['attempts'].append({
            'attempt': attempt, 'point_base_m': [round(float(v), 4) for v in point],
            'frame_id': latest_obs['evidence_frames'][0],
            'plan_status': latest_plan['status'],
            'stance_status': stance_now['status'],
            'forward_error_m': round(error_x, 4),
        })
        near_nominal = (abs(error_x) <= STANCE_TOL_M
                        and abs(float(point[1]) - nom_y) <= STANCE_TOL_M)
        if near_nominal and latest_plan['status'] == 'reachable':
            break
        if stance_now['status'] == 'requires_lateral_motion':
            return {'success': False, 'reason': 'requires_lateral_motion',
                    'initial': initial, 'trace': trace}
        if abs(error_x) <= 0.002 and latest_plan['status'] != 'reachable':
            break
        previous_x = float(point[0])
        pulse_s = max(0.25, min(0.9, abs(error_x) / 0.055))
        if abs(error_x) <= STANCE_TOL_M:
            pulse_s = 0.25
        duty = 1000 if error_x > 0 else -1000
        rig.step(pulse_s, left=duty, right=duty, armed=True)
        rig.stop_chassis()
        rig.unit.look('rgbd')
        latest_obs = rig.unit.locate(text=text)
        if latest_obs.get('status') != 'located_3d':
            return {'success': False, 'reason': 'target_lost_after_drive',
                    'initial': initial, 'trace': trace}
        latest_plan = rc.plan_from_observation(latest_obs, current_joints_deg=STOW_DEG,
                                               collision_check=oracle)
        new_x = float(latest_obs['point_3d']['xyz'][0])
        if abs(new_x - previous_x) < 5e-4:
            trace['no_progress_m'] = round(new_x - previous_x, 6)
            trace['chassis_ignored'] = rig.runtime.stats.get('chassis_ignored', 0)
            return {'success': False,
                    'reason': 'stance_not_reached_no_observation_progress',
                    'initial': initial, 'final_observation': latest_obs,
                    'final_plan_status': latest_plan['status'], 'trace': trace}

    final_look = rig.unit.look('rgbd')
    final_obs = rig.unit.locate(text=text)
    if final_obs.get('status') != 'located_3d':
        return {'success': False, 'reason': 'final_target_not_located_3d',
                'initial': initial, 'trace': trace}
    final_plan = rc.plan_from_observation(final_obs, current_joints_deg=STOW_DEG,
                                          collision_check=oracle)
    final_point = final_obs['point_3d']['xyz']
    near_nominal = (abs(float(final_point[0]) - nom_x) <= STANCE_TOL_M
                    and abs(float(final_point[1]) - nom_y) <= STANCE_TOL_M)
    active = rig.unit.active_observations()
    invalidations = list(rig.unit.invalidations)
    old_invalidation = next((item for item in invalidations
                             if item.get('observation_id') == initial['observation_id']),
                            None)
    success = (final_plan['status'] == 'reachable' and near_nominal
               and final_obs['evidence_frames'][0] != initial['frame_id']
               and old_invalidation is not None
               and old_invalidation.get('reason') in RETIRE_REASONS
               and len(active) == 1
               and active[0]['observation_id'] == final_obs['observation_id'])
    reason = None if success else 'final_recheck_failed'
    if final_plan['status'] != 'reachable':
        reason = 'final_plan_%s' % final_plan['status']
    elif not near_nominal:
        reason = 'final_stance_outside_tolerance'
    return {
        'success': bool(success), 'reason': reason,
        'initial': initial, 'final_observation': final_obs, 'final_look': final_look,
        'final_plan': final_plan, 'final_point_base_m': final_point,
        'near_nominal': bool(near_nominal),
        'active_observations': active, 'old_invalidation': old_invalidation,
        'trace': trace,
        'arm_max_dev_deg': rig.arm_max_dev_deg,
        'base_pose_world_m': rig.base_pose()[0].tolist(),
        'chassis_state': rig.twin.chassis.telemetry()['state'],
    }


def _wp_from_joints_dict(joints_deg):
    return [math.radians(float(joints_deg[name])) for name in tj.ORDER]


def _waypoints_from_plan(plan):
    """从 reachability 规划结果生成 18 点关节序列：中转→接近→分步闭合→抬升。"""
    waypoints = []
    # 竖直中转（与 policies/grasp.py 同一已验证种子姿态）。
    probe = tj.build(grasp_z_mm=130.0, check=False)
    waypoints.append(probe.deg_target(tj.TRANSIT))
    for wp in plan['approach_path']:
        waypoints.append(_wp_from_joints_dict(wp['joints_deg']))
    last = list(waypoints[-1])
    for angle in tj.close_series(tj.JAW_PRE, tj.JAW_HOLD):
        target = list(last)
        target[4] = math.radians(angle)
        waypoints.append(target)
    for wp in plan['lift_path']:
        waypoints.append(_wp_from_joints_dict(wp['joints_deg']))
    return waypoints


def _calibrated_grasp():
    """已验证抓取轨迹（与 policies/grasp.py / trajectory.build 同源）。"""
    t = tj.build(grasp_z_mm=130.0, shift_x_mm=0.0, lift_steps=4, jaw_pre=tj.JAW_PRE)
    waypoints = [t.deg_target(tj.TRANSIT),
                 t.deg_target(tj.tool_point(t.approach[0], tj.JAW_PRE))]
    for point in t.approach[1:]:
        waypoints.append(t.deg_target(tj.tool_point(point, tj.JAW_PRE)))
    for angle in tj.close_series(tj.JAW_PRE, tj.JAW_HOLD):
        target = list(waypoints[-1])
        target[4] = math.radians(angle)
        waypoints.append(target)
    for point in t.lift[1:]:
        waypoints.append(t.deg_target(tj.tool_point(point, tj.JAW_HOLD)))
    return t, waypoints


def _joints_for_point(point, jaw_deg):
    joints = tj.tool_point(np.asarray(point, dtype=np.float64), jaw_deg)
    return [math.radians(float(joints[name])) for name in tj.ORDER]


def _execute_waypoints(rig, waypoints, hold_s=1.2, settle_s=0.4, pregrasp=None):
    errors = []
    for index, wp in enumerate(waypoints):
        rig.step(hold_s, arm_goal=wp)
        if index == 1 and pregrasp:
            pregrasp('pregrasp', rig.twin.capture(include_depth=False)['rgb'])
        cur = rig.twin.plant.telemetry()['current_deg']
        errors.append(round(max(abs(math.degrees(a) - b)
                                for a, b in zip(wp, cur)), 3))
    rig.step(settle_s, arm_goal=waypoints[-1])
    cur = rig.twin.plant.telemetry()['current_deg']
    final_error = max(abs(math.degrees(a) - b) for a, b in zip(waypoints[-1], cur))
    return {'waypoint_count': len(waypoints),
            'waypoint_tracking_errors_deg': errors,
            'max_error_deg': max(errors),
            'final_error_deg': round(float(final_error), 3)}


def _block_pose(rig):
    pose = rig.twin.object_poses().get('block')
    return np.asarray(pose, dtype=np.float64)


def run(workdir=None):
    started = time.time()
    work = workdir or tempfile.mkdtemp(prefix='verify-gp-')
    os.makedirs(work, exist_ok=True)
    base_scene = _load_scene(SCENE)
    report = Report()
    stages = {}
    try:
        # ================= G 组：中文指物、候选与追问 =================
        base_path = _scene(work, base_scene, 'scene_base.json')
        base_objs = {item['name']: item for item in _load_scene(base_path)['objects']}
        rig = Rig(base_path)
        try:
            look = rig.unit.look('rgbd')
            frame0 = rig.unit.last_frame
            rec = rig.unit.locate(text=TEXT)
            json.dumps(rec, ensure_ascii=False)
            cand = (rec.get('candidates') or [None])[0] or {}
            source = cand.get('source') or {}
            active = rig.unit.active_observations()
            report.check(
                'G1_text_single_candidate_record_and_source',
                rec['status'] == 'located_3d' and rec['reject_reason'] is None
                and len(rec.get('candidates') or []) == 1
                and cand.get('candidate_id') == 'cand-1'
                and cand.get('evidence_frames') == [look['frame_id']]
                and cand.get('pixel_count', 0) >= grounding.MIN_REGION_PIXELS
                and source.get('method') == 'colour_region_connected_component'
                and source.get('grounding') == 'deterministic_chinese_attributes'
                and source.get('colour') == 'red'
                and source.get('colour_rule') == grounding.COLOUR_RULES['red']
                and source.get('category') == 'block'
                and source.get('pixel_source') == 'current_frame_rgb'
                and source.get('min_region_pixels') == grounding.MIN_REGION_PIXELS
                and rec['selection']['parsed'] == {'text': TEXT, 'colour': 'red',
                                                   'category': 'block',
                                                   'position': None}
                and rec['selection'].get('candidate_id') == 'cand-1'
                and rec['pixel_region'] == cand['pixel_region']
                and rec['evidence_frames'] == [look['frame_id']]
                and rec['point_3d']['frame'] == 'base_link'
                and rec['source']['depth_source'] == 'current_frame_depth'
                and rec['calibration']['match'] is True
                and rec['time']['captured_at'] is not None
                and len(active) == 1
                and active[0]['observation_id'] == rec['observation_id'],
                {'candidate_id': cand.get('candidate_id'),
                 'pixel_region': rec.get('pixel_region'),
                 'point_3d': (rec.get('point_3d') or {}).get('xyz'),
                 'target_id': rec.get('target_id')})
            err_mm, truth, center = _ray_box_error(rec, frame0, base_objs['block'])
            center_err_mm = float(np.linalg.norm(
                np.asarray(rec['point_base']['xyz']) - center) * 1000.0)
            report.check(
                'G2_text_point_matches_independent_geometry',
                err_mm <= POINT_TOLERANCE_M * 1000.0
                and center_err_mm > POINT_TOLERANCE_M * 1000.0,
                {'ray_box_error_mm': round(err_mm, 3),
                 'center_distance_mm': round(center_err_mm, 3),
                 'truth_surface': truth.round(5).tolist(),
                 'measured': rec['point_base']['xyz']})
            # 无法解析 / 不支持的类别：明确 text_unparsed，不产生候选/实时点
            r_gibberish = rig.unit.locate(text='那个东西')
            r_category = rig.unit.locate(text='红色杯子')
            report.check(
                'G3_text_unparsed_rejected',
                r_gibberish['status'] == 'rejected'
                and r_gibberish['reject_reason'] == 'text_unparsed'
                and r_gibberish['candidates'] == []
                and r_gibberish['clarification'] is None
                and r_category['status'] == 'rejected'
                and r_category['reject_reason'] == 'text_unparsed'
                and r_category['candidates'] == []
                and len(rig.unit.active_observations()) == 1
                and rc.plan_from_observation(r_gibberish)['status']
                == 'insufficient_evidence',
                {'gibberish': r_gibberish['reject_reason'],
                 'category': r_category['reject_reason']})
            # 近场纯 RGB：只回二维及原因；跟踪维持二维；再取 RGB-D 恢复三维
            look_rgb = rig.unit.look('rgb')
            rec_rgb = rig.unit.locate(text=TEXT)
            live_rgb = rig.unit.active_observations()
            look_rgb2 = rig.unit.look('rgb')
            rec_rgb2 = rig.unit.locate(text=TEXT)
            look_rgbd = rig.unit.look('rgbd')
            # 在 locate(text) 重新指认（新跟踪会话）前取当前会话 history。
            hist = list(rig.unit.tracker['history']) if rig.unit.tracker else []
            rec_back = rig.unit.locate(text=TEXT)
            cand_rgb = (rec_rgb.get('candidates') or [{}])[0]
            report.check(
                'G8_near_field_rgb_2d_only_and_recovery',
                look_rgb['depth_enabled'] is False and look_rgb['depth'] is None
                and rec_rgb['status'] == '2d_only'
                and rec_rgb['reject_reason'] == 'near_field_rgb_only'
                and rec_rgb['point_3d'] is None and rec_rgb['depth'] is None
                and rec_rgb['pixel_region'] is not None
                and cand_rgb.get('status') == '2d_only'
                and cand_rgb.get('reject_reason') == 'near_field_rgb_only'
                and cand_rgb.get('point_3d') is None
                and rec_rgb['selection']['parsed']['colour'] == 'red'
                and len(live_rgb) == 1 and live_rgb[0]['point_3d'] is None
                and look_rgb2['tracking']['status'] == 'tracked'
                and rec_rgb2['status'] == '2d_only'
                and rec_rgb2['point_3d'] is None
                and look_rgbd['tracking']['status'] == 'tracked'
                and rec_back['status'] == 'located_3d'
                and rec_back['point_3d']['frame'] == 'base_link'
                and any(item.get('depth_available') is False
                        and item.get('point_3d') is None
                        for item in hist),
                {'rgb_status': rec_rgb['status'],
                 'rgb_reason': rec_rgb['reject_reason'],
                 'rgb_tracking': look_rgb2['tracking']['status'],
                 'recovered': rec_back['status'],
                 'history_len': len(hist)})
        finally:
            rig.close()

        # ---- 同类物歧义、追问载荷、左右选定与重新指认 ----
        decoy_path = _scene(work, base_scene, 'scene_decoy.json', extra=[_decoy()])
        decoy_objs = {item['name']: item for item in _load_scene(decoy_path)['objects']}
        rig = Rig(decoy_path)
        try:
            look = rig.unit.look('rgbd')
            frame0 = rig.unit.last_frame
            rec_amb = rig.unit.locate(text=TEXT)
            json.dumps(rec_amb, ensure_ascii=False)
            cands = rec_amb.get('candidates') or []
            clar = rec_amb.get('clarification') or {}
            options = clar.get('options') or []
            report.check(
                'G4_decoy_ambiguous_clarification_no_live',
                rec_amb['status'] == 'rejected'
                and rec_amb['reject_reason'] == 'ambiguous_candidates'
                and len(cands) == 2
                and all(c.get('status') == 'located_3d'
                        and c.get('source', {}).get('method')
                        == 'colour_region_connected_component'
                        and c.get('point_3d', {}).get('frame') == 'base_link'
                        and c.get('evidence_frames') == [look['frame_id']]
                        for c in cands)
                and cands[0]['pixel_region']['xyxy'][2]
                < cands[1]['pixel_region']['xyxy'][0]
                and clar.get('needed') is True and clar.get('kind') == 'clarify'
                and '2' in clar.get('question', '')
                and len(options) == 2
                and options[0]['candidate_id'] == cands[0]['candidate_id']
                and options[0]['relative_position'] == 'left'
                and options[1]['candidate_id'] == cands[1]['candidate_id']
                and options[1]['relative_position'] == 'right'
                and options[0]['point_3d_status'] == 'located_3d'
                and options[0]['pixel_region'] == cands[0]['pixel_region']
                and options[1]['pixel_region'] == cands[1]['pixel_region']
                and rig.unit.active_observations() == [],
                {'candidates': [(c['candidate_id'], c['pixel_region']['xyxy'],
                                 c['pixel_count'], (c['point_3d'] or {}).get('xyz'))
                                for c in cands],
                 'question': clar.get('question'),
                 'options': [(o['candidate_id'], o['relative_position'])
                             for o in options]})
            # 左选：像素/三维对应左边候选（世界 y=0.12 的红块）
            rec_left = rig.unit.locate(text=LEFT_TEXT)
            frame_left = rig.unit.last_frame
            left_err_mm, _, left_center = _ray_box_error(
                rec_left, frame_left, decoy_objs['block_red2'])
            live_left = rig.unit.active_observations()
            # 右选：替换先前实时点，旧观测 target_reidentified
            rec_right = rig.unit.locate(text=RIGHT_TEXT)
            frame_right = rig.unit.last_frame
            right_err_mm, _, right_center = _ray_box_error(
                rec_right, frame_right, decoy_objs['block'])
            live_right = rig.unit.active_observations()
            reid = [item for item in rig.unit.invalidations
                    if item.get('observation_id') == rec_left.get('observation_id')]
            report.check(
                'G5_decoy_left_right_selection_and_reidentify',
                rec_left['status'] == 'located_3d'
                and rec_left['selection']['candidate_id']
                == options[0]['candidate_id']
                and rec_left['selection']['parsed']['position'] == 'left'
                and rec_left['pixel_region'] == cands[0]['pixel_region']
                and np.asarray(rec_left['point_base']['xyz'])[1] > 0.09
                and left_err_mm <= POINT_TOLERANCE_M * 1000.0
                and rec_right['status'] == 'located_3d'
                and rec_right['selection']['candidate_id']
                == options[1]['candidate_id']
                and rec_right['selection']['parsed']['position'] == 'right'
                and rec_right['pixel_region'] == cands[1]['pixel_region']
                and abs(float(rec_right['point_base']['xyz'][1]) - 0.06) < 0.02
                and right_err_mm <= POINT_TOLERANCE_M * 1000.0
                and len(live_left) == 1
                and live_left[0]['observation_id'] == rec_left['observation_id']
                and len(live_right) == 1
                and live_right[0]['observation_id'] == rec_right['observation_id']
                and any(item.get('reason') == 'target_reidentified'
                        for item in reid),
                {'left': rec_left['point_base']['xyz'],
                 'left_err_mm': round(left_err_mm, 3),
                 'right': rec_right['point_base']['xyz'],
                 'right_err_mm': round(right_err_mm, 3),
                 'reidentification': [item['reason'] for item in reid]})
            # 后续 look 帧：同类两候选 → 跟踪歧义撤下实时点，保留二维与原因
            look_next = rig.unit.look('rgbd')
            tracking = look_next.get('tracking') or {}
            tracked = rig.unit.tracked_observation() or {}
            lost_entries = [item for item in rig.unit.invalidations
                            if item.get('observation_id') == rec_right['observation_id']]
            report.check(
                'G6_decoy_tracking_ambiguous_withdraws_live',
                tracking.get('status') == 'lost'
                and tracking.get('active') is False
                and tracking.get('lost_reason') == 'tracking_ambiguous_same_class'
                and tracking.get('reject_reason') == 'tracking_ambiguous_same_class'
                and rig.unit.active_observations() == []
                and tracked.get('status') == '2d_only'
                and tracked.get('reject_reason') == 'tracking_ambiguous_same_class'
                and tracked.get('point_3d') is None
                and tracked.get('pixel_region') == rec_right['pixel_region']
                and tracked.get('evidence_frames') == [look_next['frame_id']]
                and any(item.get('reason') == 'tracking_ambiguous_same_class'
                        for item in lost_entries),
                {'tracking': {k: tracking.get(k) for k in
                              ('status', 'lost_reason', 'last_frame_id')},
                 'tracked_status': tracked.get('status'),
                 'tracked_reason': tracked.get('reject_reason'),
                 'live': len(rig.unit.active_observations())})
            # 丢失后重新指认：左选再次命中，新观测/新登记
            rec_again = rig.unit.locate(text=LEFT_TEXT)
            live_again = rig.unit.active_observations()
            report.check(
                'G7_decoy_reidentify_after_ambiguous_loss',
                rec_again['status'] == 'located_3d'
                and rec_again['selection']['candidate_id']
                == options[0]['candidate_id']
                and rec_again['observation_id'] != rec_left['observation_id']
                and len(live_again) == 1
                and live_again[0]['observation_id'] == rec_again['observation_id']
                and (rig.unit.tracking_summary() or {}).get('status') == 'tracked'
                and rec_again['evidence_frames'] == [look_next['frame_id']],
                {'observation_id': rec_again.get('observation_id'),
                 'target_id': rec_again.get('target_id'),
                 'tracking': (rig.unit.tracking_summary() or {}).get('status')})
        finally:
            rig.close()

        # ---- 静态遮挡场景：无候选、无实时点 ----
        occl_path = _scene(work, base_scene, 'scene_occluded.json',
                           extra=[_occluder()])
        rig = Rig(occl_path)
        try:
            look = rig.unit.look('rgbd')
            rec_occl = rig.unit.locate(text=TEXT)
            plan_occl = rc.plan_from_observation(rec_occl)
            report.check(
                'G9_occluded_no_grounding_match',
                rec_occl['status'] == 'rejected'
                and rec_occl['reject_reason'] == 'no_grounding_match'
                and rec_occl['candidates'] == []
                and rec_occl['clarification'] is None
                and rec_occl['point_3d'] is None
                and rig.unit.active_observations() == []
                and look.get('tracking') is None
                and plan_occl['status'] == 'insufficient_evidence'
                and plan_occl.get('reason') == 'no_grounding_match',
                {'reason': rec_occl['reject_reason'],
                 'candidates': len(rec_occl['candidates']),
                 'tracking': look.get('tracking')})
        finally:
            rig.close()

        # ---- 转向轻量跟踪：逐帧绑定位姿/标定/重投影，遮挡丢失撤下实时点，转回重新指认 ----
        lat_path = _scene(work, base_scene, 'scene_lateral.json',
                          target=[0.46, 0.12, 0.08])
        rig = Rig(lat_path)
        try:
            look0 = rig.unit.look('rgbd')
            rec0 = rig.unit.locate(text=TEXT)
            initial_hist = rig.unit.tracker['history'][0]
            report.check(
                'G10_tracking_seeded_on_text_frame',
                rec0['status'] == 'located_3d'
                and (rig.unit.tracking_summary() or {}).get('status') == 'tracked'
                and initial_hist['frame_id'] == look0['frame_id']
                and initial_hist['status'] == 'located_3d'
                and initial_hist['point_base_xyz'] is not None
                and initial_hist['pose']['T_base_from_optical'] is not None
                and initial_hist['reprojection']['residual_px']
                <= REPROJECTION_TOL_PX,
                {'frame_id': initial_hist['frame_id'],
                 'sample_uv': initial_hist['sample_uv'],
                 'residual_px': initial_hist['reprojection']['residual_px']})
            uv_trace = [initial_hist['sample_uv']]
            frame_ids = [look0['frame_id']]
            for _ in range(5):
                _turn(rig, 600, -600)
                look_t = rig.unit.look('rgbd')
                summary = look_t.get('tracking') or {}
                frame_ids.append(look_t['frame_id'])
                uv_trace.append(summary.get('last_sample_uv'))
            hist_check = _history_checks(rig.unit)
            distinct_uv = len({(round(uv[0], 1), round(uv[1], 1))
                               for uv in uv_trace if uv is not None})
            live_now = rig.unit.active_observations()
            tracked_now = rig.unit.tracked_observation() or {}
            report.check(
                'G11_turn_tracking_updates_frames_and_reprojection',
                len(frame_ids) == 6 and len(set(frame_ids)) == 6
                and distinct_uv >= 4
                and hist_check['ok'] is True
                and hist_check['entries_with_point'] >= 6
                and summary.get('status') == 'tracked'
                and summary.get('last_frame_id') == frame_ids[-1]
                and tracked_now.get('status') == 'located_3d'
                and tracked_now.get('evidence_frames') == [frame_ids[-1]]
                and len(live_now) == 1
                and live_now[0]['status'] == 'located_3d'
                and live_now[0]['point_3d'] is not None
                and uv_trace[-1] != uv_trace[0],
                {'frames': len(frame_ids), 'distinct_uv': distinct_uv,
                 'uv_trace': uv_trace,
                 'history': hist_check})
            # 左转越过视场直到跟踪丢失：撤下实时点，保留二维与原因；不继续运动。
            # 车载相机改挂真实光心并读彩色内参后，目标出画约需 0.74 rad 左转
            # （57 步 @0.06 s）；上限留余量，仍以“实际丢失”为触发而不是固定步数。
            lost = None
            last_uv = uv_trace[-1]
            last_tracked = tracked_now
            for index in range(1, 81):
                state = _turn(rig, -600, 600)
                look_l = rig.unit.look('rgbd')
                s = look_l.get('tracking') or {}
                if s.get('status') == 'lost':
                    lost = {'step': index, 'look': look_l, 'tracking': s,
                            'frame_id': look_l['frame_id'], 'state': state,
                            'uv_before': last_uv}
                    break
                last_uv = s.get('last_sample_uv')
                last_tracked = rig.unit.tracked_observation() or {}
            if lost is not None:
                tracked_lost = rig.unit.tracked_observation() or {}
                active_lost = rig.unit.active_observations()
                inv_lost = [item for item in rig.unit.invalidations
                            if item.get('observation_id')
                            == last_tracked.get('observation_id')]
                hist_lost = (rig.unit.tracker['history'] or [{}])[-1]
                plan_lost = rc.plan_from_observation(tracked_lost)
                report.check(
                    'G12_turn_loss_withdraws_live_and_stops_chain',
                    lost['tracking'].get('active') is False
                    and lost['tracking'].get('lost_reason') in HALT_REASONS
                    and lost['tracking'].get('reject_reason')
                    == lost['tracking'].get('lost_reason')
                    and lost['state'] in ('disarmed', 'failsafe')
                    and active_lost == []
                    and tracked_lost.get('status') == '2d_only'
                    and tracked_lost.get('reject_reason')
                    == lost['tracking'].get('lost_reason')
                    and tracked_lost.get('point_3d') is None
                    and tracked_lost.get('pixel_region') is not None
                    and tracked_lost.get('evidence_frames') == [lost['frame_id']]
                    and any(item.get('reason') == lost['tracking'].get('lost_reason')
                            for item in inv_lost)
                    and hist_lost.get('status') == 'lost'
                    and hist_lost.get('frame_id') == lost['frame_id']
                    and hist_lost.get('point_base_xyz') is None
                    and hist_lost.get('pose', {}).get('T_base_from_optical')
                    is not None
                    and hist_lost.get('reprojection', {}).get('pixel_uv') is None
                    and plan_lost.get('status') == 'insufficient_evidence'
                    and plan_lost.get('reason') == lost['tracking'].get('lost_reason'),
                    {'step': lost['step'],
                     'lost_reason': lost['tracking'].get('lost_reason'),
                     'state': lost['state'],
                     'tracked_region': tracked_lost.get('pixel_region'),
                     'live': len(active_lost),
                     'history_last': hist_lost.get('sample_uv'),
                     'plan_reason': plan_lost.get('reason')})
                # 转回目标可见处重新指认
                reid = None
                for index in range(1, 21):
                    state = _turn(rig, 600, -600)
                    rig.unit.look('rgbd')
                    rec_back = rig.unit.locate(text=TEXT)
                    if rec_back.get('status') == 'located_3d':
                        reid = {'step': index, 'record': rec_back, 'state': state}
                        break
                live_reid = rig.unit.active_observations()
                summary_reid = rig.unit.tracking_summary() or {}
                report.check(
                    'G13_turn_back_reidentify_restores_tracking',
                    reid is not None
                    and reid['record']['point_3d']['frame'] == 'base_link'
                    and reid['record']['observation_id']
                    != rec0['observation_id']
                    and reid['record']['evidence_frames'][0] != lost['frame_id']
                    and reid['state'] in ('disarmed', 'failsafe')
                    and len(live_reid) == 1
                    and live_reid[0]['observation_id']
                    == reid['record']['observation_id']
                    and live_reid[0]['status'] == 'located_3d'
                    and summary_reid.get('status') == 'tracked'
                    and summary_reid.get('active') is True
                    and (rig.unit.tracker['history'] or [{}])[0]['status']
                    == 'located_3d'
                    and _history_checks(rig.unit)['ok'] is True,
                    {'turns_back': (reid or {}).get('step'),
                     'new_point': (reid or {}).get('record', {})
                     .get('point_3d', {}).get('xyz'),
                     'tracking': summary_reid.get('status'),
                     'history_len': len(rig.unit.tracker['history'])})
            else:
                report.check('G12_turn_loss_withdraws_live_and_stops_chain',
                             False, {'reason': 'tracking_never_lost'})
                report.check('G13_turn_back_reidentify_restores_tracking',
                             False, {'reason': 'tracking_never_lost'})
        finally:
            rig.close()

        # ================= P 组：文本观测驱动停靠与换目标复核 =================
        rig = Rig(base_path)
        try:
            oracle = TwinCollisionOracle(rig.twin, ignore=('block',))
            look = rig.unit.look('rgbd')
            obs0 = rig.unit.locate(text=TEXT)
            point0 = obs0['point_3d']['xyz']
            plan0 = rc.plan_from_observation(obs0, current_joints_deg=STOW_DEG,
                                             collision_check=oracle)
            stance = rc.propose_stance(point0)
            report.check(
                'P1_text_observation_stance_proposed',
                obs0['status'] == 'located_3d'
                and plan0['status'] == 'endpoint_unreachable'
                and stance['status'] == 'stance_proposed'
                and abs(stance['forward_m'] - 0.200) <= 0.01
                and abs(stance['lateral_m'] + 0.0048) <= 0.01
                and stance['workspace_check']['status'] == 'path_unverified',
                {'observed_point': point0,
                 'observed_z': point0[2],
                 'plan0': plan0['status'],
                 'stance': {k: stance.get(k) for k in
                            ('status', 'forward_m', 'lateral_m', 'workspace_check')}})
            # 判定性回归：观测到的红块点 Z≈0.08 低于已验证抓取高度；预抓点
            # 固定 0.300 m 时接近路径与 trajectory.build 同一几何（构建通过、
            # 默认规划 path_unverified）。旧实现按 +0.170 m 偏移把预抓点随观测
            # Z 压低：在当前 J1 mimic −0.75 的 IK 下，z=0.080 时要压到 0.250 m
            # 仍可达（不再区分），但低到 z=0.040 时预抓点为 0.210 m，落在预抓
            # 点 [0.195,0.049] 不可达带（0.08~0.20 m），可作旧行为反例。
            nominal = [0.24, 0.06, point0[2]]
            fixed_plan = rc.plan_grasp(nominal, collision_check=None)
            legacy_pre = point0[2] + 0.170
            legacy_plan = rc.plan_grasp(nominal, collision_check=None,
                                        pre_grasp_z_m=legacy_pre)
            low_point = [0.24, 0.06, 0.040]
            low_fixed = rc.plan_grasp(low_point, collision_check=None)
            low_legacy_z = 0.040 + 0.170
            low_legacy = rc.plan_grasp(low_point, collision_check=None,
                                       pre_grasp_z_m=low_legacy_z)
            try:
                built = tj.build(grasp_z_mm=round(point0[2] * 1000.0), check=True)
                build_ok = True
                geometry_matches = (
                    len(fixed_plan.get('approach_path') or []) == len(built.approach)
                    and all(
                        np.allclose(w['point_m'], p, atol=1.5e-4)
                        for w, p in zip(fixed_plan['approach_path'], built.approach)))
            except ValueError:
                build_ok = False
                geometry_matches = False
            report.check(
                'P2_low_observed_z_approach_matches_calibrated_trajectory',
                fixed_plan['status'] == 'path_unverified'
                and fixed_plan['pre_grasp_m'][2] == 0.300
                and build_ok is True
                and geometry_matches
                and low_fixed['status'] == 'path_unverified'
                and low_fixed['pre_grasp_m'][2] == 0.300
                and low_legacy['status'] == 'path_unreachable'
                and (low_legacy.get('failed_waypoint') or {}).get('name') == 'pre',
                {'observed_z': point0[2],
                 'pre_grasp_m': fixed_plan.get('pre_grasp_m'),
                 'fixed_status': fixed_plan['status'],
                 'geometry_matches_trajectory': geometry_matches,
                 'legacy_lowered_pre_z': round(legacy_pre, 4),
                 'legacy_status': legacy_plan['status'],
                 'low_probe_z': 0.040,
                 'low_fixed_status': low_fixed['status'],
                 'low_legacy_pre_z': round(low_legacy_z, 4),
                 'low_legacy_status': low_legacy['status'],
                 'low_legacy_failed': (low_legacy.get('failed_waypoint') or {})
                 .get('name'),
                 'trajectory_build_ok': build_ok})
        finally:
            rig.close()

        # ---- 文本停靠主链路 + 8.4 抓取尝试（共享同一 Rig 与独立真值） ----
        rig = Rig(base_path)
        try:
            oracle = TwinCollisionOracle(rig.twin, ignore=('block',))
            images = {}

            def snapshot(stage, rgb):
                path = Path(REPORT).parent / 'gp_frames' / (stage + '.png')
                path.parent.mkdir(parents=True, exist_ok=True)
                if not cv2.imwrite(str(path), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)):
                    raise OSError(path)
                images[stage] = str(path.relative_to(Path(REPORT).parent))

            park = park_by_text(rig, oracle, snapshot=snapshot)
            trace = park.get('trace', {})
            initial = park.get('initial') or {}
            final_obs = park.get('final_observation') or {}
            final_plan = park.get('final_plan') or {}
            base_world = rig.base_pose()[0]
            report.check(
                'P3_text_parking_stowed_drives_stops_and_rechecks',
                park.get('success') is True
                and trace.get('stowed_ok') is True
                and park.get('arm_max_dev_deg', 99.0) <= 1.0
                and park.get('near_nominal') is True
                and final_plan.get('status') == 'reachable'
                and (final_obs.get('evidence_frames') or [None])[0]
                != initial.get('frame_id')
                and (park.get('old_invalidation') or {}).get('reason')
                in RETIRE_REASONS
                and len(park.get('active_observations') or []) == 1
                and park['active_observations'][0]['observation_id']
                == final_obs.get('observation_id')
                and park.get('chassis_state') in ('disarmed', 'failsafe')
                and float(base_world[0]) > 0.15,
                {'success': park.get('success'), 'reason': park.get('reason'),
                 'forward_m': trace.get('stance', {}).get('forward_m'),
                 'lateral_m': trace.get('stance', {}).get('lateral_m'),
                 'final_point': final_obs.get('point_3d', {}).get('xyz'),
                 'final_plan': final_plan.get('status'),
                 'arm_max_dev_deg': park.get('arm_max_dev_deg'),
                 'base_world_x': round(float(base_world[0]), 4),
                 'chassis': park.get('chassis_state'),
                 'initial_frame': initial.get('frame_id'),
                 'final_frame': (final_obs.get('evidence_frames') or [None])[0]})
            # 近场 RGB 确认实例（不取整帧深度）
            look_rgb = rig.unit.look('rgb')
            snapshot('parked', rig.unit.last_frame.rgb)
            rec_rgb = rig.unit.locate(text=TEXT)
            cand_rgb = (rec_rgb.get('candidates') or [{}])[0]
            active_rgb = rig.unit.active_observations()
            report.check(
                'P4_near_field_rgb_confirmation_2d_only',
                look_rgb['depth_enabled'] is False
                and look_rgb['depth'] is None
                and rec_rgb['status'] == '2d_only'
                and rec_rgb['reject_reason'] == 'near_field_rgb_only'
                and rec_rgb['point_3d'] is None
                and rec_rgb['pixel_region'] is not None
                and cand_rgb.get('status') == '2d_only'
                and cand_rgb.get('pixel_count', 0) >= grounding.MIN_REGION_PIXELS
                and len(active_rgb) == 1
                and active_rgb[0]['point_3d'] is None
                and any(item.get('observation_id')
                        == final_obs.get('observation_id')
                        and item.get('reason') in RETIRE_REASONS
                        for item in rig.unit.invalidations),
                {'status': rec_rgb['status'], 'reason': rec_rgb['reject_reason'],
                 'region': rec_rgb.get('pixel_region'),
                 'pixel_count': cand_rgb.get('pixel_count'),
                 'retired_reasons': [item.get('reason')
                                     for item in rig.unit.invalidations
                                     if item.get('observation_id')
                                     == final_obs.get('observation_id')]})

            # 仅作回归：沿用停车后 RGB-D 计划，不能证明 RGB 闭环。
            if final_plan.get('status') == 'reachable' and park.get('success') is True:
                # 抓取瞄准点在表面观测点基础上应用「近场表面点→假设几何中心」修正
                # （2026-12-24 诊断，见 reachability.ASSUMED_NEAR_FACE_DEPTH_
                # CORRECTION_M 出处注释）；停靠判定（S1/P3 等）仍只看未修正的
                # final_plan，不受这个只影响抓取执行的改动影响。
                grasp_plan = rc.plan_from_observation(
                    final_obs, current_joints_deg=STOW_DEG, collision_check=oracle,
                    depth_correction_m=rc.ASSUMED_NEAR_FACE_DEPTH_CORRECTION_M)
                grasp_plan_ok = grasp_plan.get('status') == 'reachable'
                active_plan = grasp_plan if grasp_plan_ok else final_plan
                waypoints = _waypoints_from_plan(active_plan)
                before = _block_pose(rig)
                exec_info = _execute_waypoints(rig, waypoints, pregrasp=snapshot)
                snapshot('after_lift_attempt', rig.twin.capture(include_depth=False)['rgb'])
                after = _block_pose(rig)
                lifted = bool(float(after[2] - before[2]) >= 0.10
                              and float(after[2]) > 0.20)
                point_base = np.asarray(active_plan['target_point_base_m'],
                                        dtype=np.float64)
                center_base = np.asarray(
                    _block_pose(rig) - np.asarray(rig.base_pose()[0]),
                    dtype=np.float64)
                # 块中心以初始真值（未抬升时）在车身系的位置为准
                truth_center_world = np.array([0.46, 0.06, 0.08])
                center_base = truth_center_world - np.asarray(rig.base_pose()[0])
                xy_offset = float(np.linalg.norm(center_base[:2] - point_base[:2]))
                grasp_stage = {
                    'status': 'lifted' if lifted else 'failed',
                    'lifted': lifted,
                    'reason': None if lifted else 'object_not_lifted_at_observed_surface_point',
                    'plan_status': final_plan.get('status'),
                    'grasp_plan_depth_correction_applied': grasp_plan_ok,
                    'raw_observed_point_base_m': final_plan.get('target_point_base_m'),
                    'planned_grasp_point_base_m': active_plan.get(
                        'target_point_base_m'),
                    'waypoint_count': exec_info['waypoint_count'],
                    'final_joint_error_deg': exec_info['final_error_deg'],
                    'object_z_before_m': round(float(before[2]), 4),
                    'object_z_after_m': round(float(after[2]), 4),
                    'object_xy_before_m': [round(float(v), 4) for v in before[:2]],
                    'object_xy_after_m': [round(float(v), 4) for v in after[:2]],
                    'independent_check': {
                        'truth_center_base_m': [round(float(v), 4)
                                                for v in center_base],
                        'planned_point_minus_center_xy_m': round(xy_offset, 4),
                        'surface_to_center_note': '修正后抓取瞄准点到块中心 XY 距离'
                                                  '（已应用近场深度假设修正，非未'
                                                  '修正的表面观测点）',
                    },
                }
                parking_stage = {
                    'status': 'success' if park.get('success') else 'failed',
                    'success': bool(park.get('success')),
                    'reason': park.get('reason'),
                    'stance': {'forward_m': trace.get('stance', {}).get('forward_m'),
                               'lateral_m': trace.get('stance', {}).get('lateral_m')},
                    'final_plan_status': final_plan.get('status'),
                    'base_world_x_m': round(float(base_world[0]), 4),
                    'evidence_frames': list(final_obs.get('evidence_frames') or []),
                    'near_field_rgb_2d_confirmed': True,
                }
                if lifted:
                    hold_stage = {'status': 'not_evaluated'}
                    delivery_stage = {'status': 'not_reached'}
                else:
                    hold_stage = {'status': 'not_reached',
                                  'reason': 'grasp_not_lifted',
                                  'visual_check': None}
                    delivery_stage = {'status': 'not_reached',
                                      'reason': 'grasp_not_lifted'}
                stages['main_flow'] = {
                    'scene': SCENE,
                    'note': '中文指物替代点选；停靠/抓取/持物/交付分开记录，'
                            '仿真真值仅用于独立评测',
                    'parking': parking_stage, 'grasp': grasp_stage,
                    'hold': hold_stage, 'delivery': delivery_stage,
                }
                report.check(
                    'S1_main_text_parking_stage_success',
                    parking_stage['status'] == 'success'
                    and parking_stage['final_plan_status'] == 'reachable'
                    and park.get('success') is True,
                    parking_stage)
                report.check(
                    'S2_main_grasp_attempt_recorded_with_independent_truth',
                    exec_info['waypoint_count'] == 18
                    and exec_info['final_error_deg'] <= 2.0
                    and grasp_stage['status'] == ('lifted' if lifted else 'failed')
                    and (lifted is True) == (grasp_stage['status'] == 'lifted')
                    and xy_offset > 0.0,
                    {'status': grasp_stage['status'],
                     'reason': grasp_stage['reason'],
                     'object_z_before_m': grasp_stage['object_z_before_m'],
                     'object_z_after_m': grasp_stage['object_z_after_m'],
                     'planned_point': grasp_stage['planned_grasp_point_base_m'],
                     'truth_center_base': grasp_stage['independent_check'][
                         'truth_center_base_m'],
                     'xy_offset_m': grasp_stage['independent_check'][
                         'planned_point_minus_center_xy_m'],
                     'final_err_deg': exec_info['final_error_deg']})
                report.check(
                    'S3_main_hold_delivery_not_claimed_after_failed_grasp',
                    (lifted and hold_stage.get('status') != 'not_reached')
                    or (not lifted
                        and hold_stage.get('status') == 'not_reached'
                        and delivery_stage.get('status') == 'not_reached'
                        and hold_stage.get('reason') == 'grasp_not_lifted'
                        and delivery_stage.get('reason') == 'grasp_not_lifted'),
                    {'held_claimed': hold_stage.get('status') != 'not_reached',
                     'delivery_status': delivery_stage.get('status'),
                     'grasp_lifted': lifted})
            else:
                # 规划未通过：主链路停在规划阶段，不进入抓取/持物/交付
                gates = {'status': 'not_reached',
                         'reason': ('plan_%s' % final_plan.get('status')
                                    if final_plan.get('status') != 'reachable'
                                    else 'parking_failed')}
                stages['main_flow'] = {
                    'scene': SCENE,
                    'parking': {'status': 'success' if park.get('success') else 'failed',
                                'success': bool(park.get('success')),
                                'reason': park.get('reason'),
                                'final_plan_status': final_plan.get('status')},
                    'grasp': gates, 'hold': gates, 'delivery': gates,
                }
                report.check('S1_main_text_parking_stage_success',
                             park.get('success') is True, {})
                report.check('S2_main_grasp_attempt_recorded_with_independent_truth',
                             False, {'reason': gates['reason'],
                                     'plan_status': final_plan.get('status')})
                report.check('S3_main_hold_delivery_not_claimed_after_failed_grasp',
                             True, {'status': gates})
        finally:
            rig.close()

        # ================= 8.4 对照：预置对齐位（非自动停靠链路） =================
        aligned_path = _scene(work, base_scene, 'scene_aligned.json',
                              robot_pos=[0.22, 0.0, 0.0])
        rig = Rig(aligned_path)
        try:
            # 抓前近场 RGB 参考帧（红块可见）
            rig.unit.look('rgb')
            rec_pre = rig.unit.locate(text=TEXT)
            pre_region = rec_pre.get('pixel_region')
            pre_pixels = ((rec_pre.get('candidates') or [{}])[0].get('pixel_count'))
            t_grasp, waypoints = _calibrated_grasp()
            before = _block_pose(rig)
            exec_info = _execute_waypoints(rig, waypoints)
            after = _block_pose(rig)
            lifted = bool(float(after[2] - before[2]) >= 0.10
                          and float(after[2]) > 0.25)
            aligned_grasp = {
                'status': 'lifted' if lifted else 'failed',
                'reason': None if lifted else 'calibrated_trajectory_not_lifted',
                'note': 'scene robot 预置在 [0.22,0,0]（独立测试位，不来自真值注入工具）',
                'waypoint_count': exec_info['waypoint_count'],
                'final_joint_error_deg': exec_info['final_error_deg'],
                'object_z_before_m': round(float(before[2]), 4),
                'object_z_after_m': round(float(after[2]), 4),
                'object_xy_after_m': [round(float(v), 4) for v in after[:2]],
                'pre_grasp_rgb': {'status': rec_pre.get('status'),
                                  'reason': rec_pre.get('reject_reason'),
                                  'pixel_count': pre_pixels,
                                  'region': pre_region},
            }
            # 抬升后按 8.4 用底盘相机复核：确认红块视觉是否仍可判读
            look_post = rig.unit.look('rgb')
            rec_post = rig.unit.locate(text=TEXT)
            red_pixels = int(grounding.colour_mask(
                rig.unit.last_frame.rgb, 'red').sum())
            visual_readable = (rec_post.get('status') == 'located_3d')
            hold_aligned = {
                'status': ('visual_confirmed_lifted' if lifted and visual_readable
                           else ('suspended_visual_unreadable' if lifted
                                 else 'not_reached_grasp_failed')),
                'note': '8.4 第 4 步：抬升后用底盘相机比较，视觉不可判读时暂停，'
                        '不推进交付、不声称为已交付',
                'grasp_lifted': lifted,
                'visual_check': {
                    'locate_status': rec_post.get('status'),
                    'reject_reason': rec_post.get('reject_reason'),
                    'red_pixels_in_view': red_pixels,
                    'min_region_pixels': grounding.MIN_REGION_PIXELS,
                    'readable': visual_readable,
                },
            }
            delivery_aligned = {
                'status': ('suspended_visual_unreadable' if lifted and not visual_readable
                           else ('not_reached_grasp_failed' if not lifted
                                 else 'not_reached')),
                'delivered_claimed': False,
            }
            report.check(
                'S4_aligned_control_grasp_lifts_object',
                lifted is True and exec_info['final_error_deg'] <= 2.0
                and exec_info['waypoint_count'] == 18
                and pre_pixels is not None and pre_pixels >= grounding.MIN_REGION_PIXELS,
                aligned_grasp)
            report.check(
                'S5_aligned_control_hold_visual_unreadable_pauses',
                lifted is True
                and rec_post.get('status') == 'rejected'
                and rec_post.get('reject_reason') == 'no_grounding_match'
                and red_pixels < grounding.MIN_REGION_PIXELS
                and hold_aligned['status'] == 'suspended_visual_unreadable'
                and delivery_aligned['delivered_claimed'] is False
                and delivery_aligned['status'] == 'suspended_visual_unreadable',
                {'visual_check': hold_aligned['visual_check'],
                 'hold_status': hold_aligned['status'],
                 'delivery_status': delivery_aligned['status']})

            # 能力探测（独立于任务阶段）：高抬平移是否保持持物、下降释放段是否滑脱
            capability = {'note': '物理持物/交付能力探测，不计入上述任务阶段结论',
                          'target_delivery_point_base_m': [0.20, 0.12, 0.13]}
            if lifted:
                start = np.asarray(t_grasp.lift_end, dtype=np.float64)
                dest = np.array([0.20, 0.12, 0.13], dtype=np.float64)
                above = np.array([dest[0], dest[1], 0.33], dtype=np.float64)
                translate_trace = []
                ik_error = None
                last_translate_wp = None
                for index in range(1, 9):
                    point = start + (above - start) * (index / 8.0)
                    try:
                        wp = _joints_for_point(point, tj.JAW_HOLD)
                    except ValueError as error:
                        ik_error = 'translate_%d:%s' % (index, error)
                        break
                    last_translate_wp = wp
                    rig.step(0.9, arm_goal=wp)
                    truth = _block_pose(rig)
                    translate_trace.append({
                        'segment': index,
                        'pinch_base_m': [round(float(v), 4) for v in point],
                        'object_z_m': round(float(truth[2]), 4),
                        'object_xy_m': [round(float(truth[0]), 4),
                                        round(float(truth[1]), 4)],
                    })
                if last_translate_wp is not None:
                    rig.step(0.4, arm_goal=last_translate_wp)
                truth_held = _block_pose(rig)
                min_z = min(item['object_z_m'] for item in translate_trace) \
                    if translate_trace else None
                held_during_translate = bool(
                    ik_error is None and len(translate_trace) == 8
                    and min_z is not None and min_z > 0.25
                    and float(truth_held[2]) > 0.25)
                capability['high_lift_translate'] = {
                    'status': 'held' if held_during_translate else 'failed',
                    'ik_error': ik_error,
                    'trace': translate_trace,
                    'min_object_z_m': min_z,
                    'final_object_z_m': round(float(truth_held[2]), 4),
                    'final_object_xy_m': [round(float(truth_held[0]), 4),
                                          round(float(truth_held[1]), 4)],
                }
                report.check(
                    'S6_capability_high_lift_translate_holds',
                    held_during_translate is True,
                    capability['high_lift_translate'])

                descend_trace = []
                dropped_step = None
                previous_z = float(truth_held[2])
                descend_ik_error = None
                for index in range(1, 6):
                    point = above + (dest - above) * (index / 5.0)
                    try:
                        wp = _joints_for_point(point, tj.JAW_HOLD)
                    except ValueError as error:
                        descend_ik_error = 'descend_%d:%s' % (index, error)
                        break
                    rig.step(0.9, arm_goal=wp)
                    truth = _block_pose(rig)
                    z_now = float(truth[2])
                    if dropped_step is None and previous_z > 0.18 \
                            and z_now < previous_z - 0.05:
                        dropped_step = index
                    descend_trace.append({
                        'segment': index,
                        'pinch_base_m': [round(float(v), 4) for v in point],
                        'object_z_m': round(z_now, 4),
                        'object_xy_m': [round(float(truth[0]), 4),
                                        round(float(truth[1]), 4)],
                    })
                    previous_z = z_now
                truth_final = _block_pose(rig)
                dropped = dropped_step is not None
                if dropped:
                    status = 'failed_dropped_during_descent'
                elif descend_ik_error is None and len(descend_trace) == 5:
                    status = 'held_at_destination_closed'
                else:
                    status = 'not_reached'
                capability['descent'] = {
                    'status': status,
                    'ik_error': descend_ik_error,
                    'dropped_segment': dropped_step,
                    'trace': descend_trace,
                    'final_object_z_m': round(float(truth_final[2]), 4),
                    'final_object_xy_m': [round(float(truth_final[0]), 4),
                                          round(float(truth_final[1]), 4)],
                    'released': False,
                    'delivered_claimed': False,
                }
                honest = ((status == 'failed_dropped_during_descent') == dropped
                          and (status != 'failed_dropped_during_descent'
                               or float(truth_final[2]) < 0.18)
                          and capability['descent']['released'] is False)
                report.check(
                    'S7_capability_descent_drop_recorded',
                    honest is True and (dropped or status == 'held_at_destination_closed'),
                    capability['descent'])
            else:
                capability['high_lift_translate'] = {'status': 'not_reached'}
                capability['descent'] = {'status': 'not_reached'}
                report.check('S6_capability_high_lift_translate_holds', False,
                             {'reason': 'grasp_not_lifted'})
                report.check('S7_capability_descent_drop_recorded', False,
                             {'reason': 'grasp_not_lifted'})
            stages['aligned_control'] = {
                'note': '预置对齐位对照（非自动停靠链路）：验证已验证抓取轨迹的'
                        '抬升、抬升后车载相机视觉复核与物理持物/交付能力边界',
                'grasp': aligned_grasp, 'hold': hold_aligned,
                'delivery': delivery_aligned, 'capability_probe': capability,
            }
        finally:
            rig.close()

        missing = [
            'near_field_rgb_loop: 停车后用 RGB-D 规划，未验证近场 RGB 闭环',
            'real_grasp_delivery: 实机抓取/持物/交付待第 8.4 节实测',
            'bench_measured_10_reachable_poses: 仍缺台架 10 个实测可达位姿（任务 Q/P）',
        ]
        failed = [item['name'] for item in report.cases if not item['pass']]
        passed = len(report.cases) - len(failed)
        output = {
            'schema': 'esp_gp_report_v1', 'scene': SCENE,
            'scope': 'software_only', 'task_acceptance': 'unverified',
            'main_flow_images': images,
            'scope_note': '中文指物/点选的测量与运动能力 与 8.4 抓取分阶段复核分开记录；'
                          '仿真真值仅用于独立评测与阶段记录，不传给规划器或观测工具。',
            'missing': missing, 'stages': stages,
            'checks': report.cases,
            'summary': {'passed': passed, 'total': len(report.cases),
                        'failed': failed, 'missing': missing,
                        'elapsed_s': round(time.time() - started, 2)},
        }
        os.makedirs(os.path.dirname(REPORT), exist_ok=True)
        with open(REPORT, 'w', encoding='utf-8') as handle:
            json.dump(output, handle, ensure_ascii=False, indent=2)
        flow = stages['main_flow']
        print('\nSOFTWARE %d/%d | 近场闭环未验收' % (passed, len(report.cases)))
        print('MAIN', {k: flow[k]['status'] for k in ('parking', 'grasp', 'hold', 'delivery')})
        print('report: %s' % REPORT)
        for item in missing:
            print('MISSING: %s' % item)
        if failed:
            print('FAILED: ' + ', '.join(failed))
        return not failed
    finally:
        if workdir is None:
            shutil.rmtree(work, ignore_errors=True)


if __name__ == '__main__':
    from verify_fpv import preflight
    self_test = preflight(SCENE)
    if not run():
        raise SystemExit(1)
    raise SystemExit(0 if self_test else 2)
