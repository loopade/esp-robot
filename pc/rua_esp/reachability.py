"""可达性、接近路径与停靠站位规划（任务 Q + P + T 的共享核心）。

只用「观测得到的车身系目标点 + URDF 解析 IK + 已标定的抓取几何」判断：
  * 从目标点生成候选抓点与接近/抬升路径；
  * 分别检查末端可达性（终点无解）与路径可达性（中间点无解）；
  * 通过调用方提供的碰撞检查（首版为孪生物理接触）拒绝沿途干涉；
  * 无解时给出限位内最近可达解与三维偏差，不静默截断；
  * 按已验证的抓取工位给出底盘停靠位移，并拒绝无站位或证据不足的输入。

几何依据：
  * 夹持点 ↔ 工具原点、已验证标称夹持点 XY ``(0.240, 0.060)``、预抓点
    ``[0.195, 0.049, 0.300]``（**固定高度**，不随抓取高度下移）与抬升位移
    ``[-0.015,-0.004,0.205]`` 均取自 ``trajectory.py`` 的标定常量（2026-12-13），
    与 ``trajectory.build`` 共用一份几何来源。观测点的 Z 作为抓取高度由 IK 验证；
    预抓点高度固定，低抓取点的接近路径才与已验证轨迹一致。
  * 停靠标称夹持点 XY 取自 ``trajectory.build()`` 的抓取点；实际 Z 保持观测值，
    是否可达由 IK 与路径逐点验证，不假定高度。
  * 路径干涉需由调用方提供碰撞模型（孪生接触/实机观测模型）；未提供时
    只报 ``path_unverified``，不冒充 ``reachable``。
"""
from __future__ import annotations

import math

import numpy as np

import ik_solver
import trajectory as tj

SCHEMA = 'esp_reachability_v1'

# 已验证抓取几何（2026-12-13）：标称夹持点 XY、预抓点与 LIFT_DELTA。
# 预抓点取 trajectory.PRE_GRASP_M（固定高度）；XY 偏移由标称夹持点推得。
NOMINAL_STANCE_XY_M = (float(tj.NOMINAL_GRASP_XY_M[0]), float(tj.NOMINAL_GRASP_XY_M[1]))
APPROACH_OFFSET_XY_M = (np.asarray(tj.PRE_GRASP_M[:2], dtype=np.float64)
                        - np.asarray(tj.NOMINAL_GRASP_XY_M, dtype=np.float64))
PRE_GRASP_Z_M = float(tj.PRE_GRASP_M[2])
LIFT_DELTA_M = np.asarray(tj.LIFT_DELTA, dtype=np.float64)
LATERAL_PARKING_TOLERANCE_M = 0.015
APPROACH_SAMPLES = 9
LIFT_STEPS = 4
PATH_INTERPOLATION_SAMPLES = 8

# 近场抓取「表面点→假设几何中心」修正（2026-12-24 诊断，工程假设，非仿真真值）：
# 本系统目前唯一已标定的抓取目标类别（红色方块，`pc/twin/scene_grounding.json`
# half_extent≈[0.02,0.007,0.08] m）停靠后，相机固定从机器人前向（base_link 局部
# +X）一侧观察物体；`observation.py` 按设计忠实报告「表面可见点」（见 G2 的
# ray_box_error 极小、center_distance 恒不为零的契约），该表面点与物体几何中心
# 的偏差因此总落在物体沿 +X 半宽附近——两次独立实测互证：`verify_gp.py` 的 G2
# （外部工位相机）测得 20.03mm，S1/S2（车载相机）实测测得 19.86mm，均与该标定
# 物体 half_extent_x=0.02m（20mm）吻合，而非观测噪声。诊断过程见
# `.workbuddy/memory/2026-12-24.md`：
#   * `.workbuddy/tmp/diag_grasp_radius.py` 证明「移动瞄准点、物体不动」测到的
#     只是 IK 可达窗口（约 [-15,+10]mm），不是物理抓取容限；
#   * `.workbuddy/tmp/diag_grasp_radius2.py` 证明「瞄准点不动、物体偏移」时物理
#     抓取成功窗口约 [-15,+15]mm（X）/[-10,+3]mm（Y），真实偏差 19.86mm 恰好越界。
# 因此选择在「观测→抓取瞄准」边界做一次性修正，而非改观测算法本身（已证明在
# 同一可见表面内换算法无法改变这个由视角决定的偏差）。这是只对本项目当前唯一
# 已标定目标有效的假设修正，不是通用物体形状先验；默认关闭（0.0），仅由调用方
# 显式传入 ``depth_correction_m`` 才生效，保证既有直接坐标调用（Q 组自测、
# ``propose_stance`` 等）行为不变。换目标物体或接近方向需要重新诊断/标定。
ASSUMED_NEAR_FACE_DEPTH_CORRECTION_M = 0.02


def _round_list(values, digits=5):
    return [round(float(v), digits) for v in values]


def _solve_pinch(point, jaw_deg, roll_deg=tj.ROLL_DEG, include_nearest=False):
    """求解夹持点；可达返回关节角（度），不可达可附带最近解诊断。"""
    try:
        joints = tj.tool_point(point, jaw_deg, roll_deg=roll_deg)
        return {'reachable': True, 'joints_deg': joints, 'reason': None,
                'nearest': None}
    except ValueError as error:
        nearest = (tj.nearest_tool_point(point, jaw_deg, roll_deg=roll_deg)
                   if include_nearest else None)
        return {'reachable': False, 'joints_deg': None,
                'reason': 'unreachable_within_joint_limits: %s' % error,
                'nearest': nearest}


def _waypoint(name, point, jaw_deg, solution):
    item = {
        'name': name, 'point_m': _round_list(point),
        'jaw_deg': float(jaw_deg),
        'reachable': bool(solution['reachable']),
        'joints_deg': solution['joints_deg'],
        'reason': solution['reason'],
    }
    if solution['nearest'] is not None:
        nearest = solution['nearest']
        item['nearest_reachable'] = {
            'joints_deg': nearest['joints_deg'],
            'nearest_pinch_m': _round_list(nearest['nearest_pinch_m'], 5),
            'deviation_m': round(float(nearest['deviation_m']), 5),
            'deviation_xyz_m': _round_list(nearest['deviation_xyz_m'], 5),
        }
    return item


def _sample_joint_path(start_deg, end_deg, samples=PATH_INTERPOLATION_SAMPLES):
    if samples < 2:
        samples = 2
    out = []
    for index in range(1, samples + 1):
        ratio = index / float(samples)
        out.append({name: start_deg[name] + (end_deg[name] - start_deg[name]) * ratio
                    for name in ('joint_1', 'joint_2', 'joint_3', 'joint_4',
                                 'joint_5', 'joint_6')})
    return out


def _check_interference(waypoints, current_joints_deg, collision_check):
    """对相邻路点间关节插值采样并调用碰撞检查；返回干涉报告。"""
    if collision_check is None:
        return {'status': 'unknown', 'reason': 'no_collision_model',
                'samples_checked': 0, 'risk_segment': None}
    segments = []
    if current_joints_deg is not None and waypoints:
        segments.append(('stowed_to_first', current_joints_deg, waypoints[0]['joints_deg']))
    for first, second in zip(waypoints, waypoints[1:]):
        segments.append(('%s_to_%s' % (first['name'], second['name']),
                         first['joints_deg'], second['joints_deg']))
    checked = 0
    for segment_name, start, end in segments:
        samples = _sample_joint_path(start, end)
        for index, joints in enumerate(samples):
            checked += 1
            hit = collision_check(joints)
            if hit:
                return {
                    'status': 'blocked',
                    'reason': 'collision_detected_along_path',
                    'samples_checked': checked,
                    'risk_segment': segment_name,
                    'sample_index': index,
                    'sample_joints_deg': {name: round(float(v), 4)
                                          for name, v in joints.items()},
                    'detail': hit if isinstance(hit, dict) else {'hit': True},
                }
    return {'status': 'clear', 'reason': None, 'samples_checked': checked,
            'risk_segment': None, 'segments': [name for name, _, _ in segments]}


def plan_grasp(point_base, *, current_joints_deg=None, collision_check=None,
               pre_grasp_z_m=PRE_GRASP_Z_M, approach_offset_xy_m=APPROACH_OFFSET_XY_M,
               lift_delta_m=LIFT_DELTA_M, jaw_pre=tj.JAW_PRE, jaw_hold=tj.JAW_HOLD,
               roll_deg=tj.ROLL_DEG, depth_correction_m=0.0):
    """从车身系观测点生成候选抓点与路径，分别检查末端可达性、路径可达性与干涉。

    返回字典始终带 ``status`` 与 ``reason``：
      * ``insufficient_evidence``：输入点缺失/非法；
      * ``endpoint_unreachable``：终点夹持点无解（带最近可达解与偏差）；
      * ``path_unreachable``：终点有解，但接近或抬升路径中间点无解；
      * ``path_interference``：终点与路径 IK 有解，但沿途碰撞检查拒绝；
      * ``path_unverified``：IK 有解但未提供碰撞模型（证据不足，不冒充可达）；
      * ``reachable``：终点、路径与干涉检查全部通过。

    接近路径的预抓点高度固定为已验证的 ``pre_grasp_z_m``（0.300 m），只有
    XY 取观测点 + 偏移；这样观测点 Z 作为抓取高度时，路径与
    ``trajectory.build`` 的已验证几何一致（低 Z 不再把预抓点一起压低）。

    ``depth_correction_m``：默认 0（不生效，行为与改动前完全一致）。非零时把
    输入点沿 base_link 局部 +X 平移该量，再继续规划——这是
    ``ASSUMED_NEAR_FACE_DEPTH_CORRECTION_M`` 对应的假设修正入口，只应由明确
    知道自己在喂「近场表面观测点」且目标是已标定方块类的调用方显式传入；
    直接给具体坐标的调用（如 Q 组自测、``propose_stance``）不传此参数，行为
    不受影响。修正后的点与量都记入返回值，不悄悄改写输入。
    """
    try:
        target = np.asarray(point_base, dtype=np.float64)
    except (TypeError, ValueError):
        target = np.empty(0)
    if target.shape != (3,) or not np.isfinite(target).all():
        return {'schema': SCHEMA, 'status': 'insufficient_evidence',
                'reason': 'missing_or_invalid_point_base',
                'target_point_base_m': None, 'candidate_grasp_points': []}
    observed_point = target.copy()
    depth_correction_m = float(depth_correction_m)
    if depth_correction_m:
        target = target + np.array([depth_correction_m, 0.0, 0.0])
    offset_xy = np.asarray(approach_offset_xy_m, dtype=np.float64)
    pre_z = float(pre_grasp_z_m)
    lift = np.asarray(lift_delta_m, dtype=np.float64)
    pre = np.array([target[0] + offset_xy[0], target[1] + offset_xy[1], pre_z],
                   dtype=np.float64)
    approach_points = [pre + (target - pre) * (index / float(APPROACH_SAMPLES - 1))
                       for index in range(APPROACH_SAMPLES)]
    lift_points = [target + lift * (index / float(LIFT_STEPS))
                   for index in range(1, LIFT_STEPS + 1)]
    result = {
        'schema': SCHEMA,
        'observed_point_base_m': _round_list(observed_point),
        'depth_correction_m': depth_correction_m,
        'target_point_base_m': _round_list(target),
        'candidate_grasp_points': [{'mode': 'observed_point_direct',
                                    'point_m': _round_list(target)}],
        'approach_offset_xy_m': _round_list(offset_xy),
        'pre_grasp_m': _round_list(pre),
        'lift_delta_m': _round_list(lift),
        'waypoints': [],
        'approach_path': [],
        'lift_path': [],
        'endpoint': None,
        'interference': None,
    }
    # 先单独判终点：终点无解时只算一次最近可达解，不让后续路径掩盖原因。
    endpoint_solution = _solve_pinch(target, jaw_pre, roll_deg=roll_deg,
                                     include_nearest=True)
    endpoint = _waypoint('grasp', target, jaw_pre, endpoint_solution)
    result['endpoint'] = endpoint
    if not endpoint['reachable']:
        result.update(status='endpoint_unreachable',
                      reason='grasp_point_unreachable_within_joint_limits')
        return result

    waypoints = []
    for index, point in enumerate(approach_points):
        if index == len(approach_points) - 1:
            continue
        name = 'pre' if index == 0 else 'approach_%d' % index
        solution = _solve_pinch(point, jaw_pre, roll_deg=roll_deg)
        waypoints.append(_waypoint(name, point, jaw_pre, solution))
    waypoints.append(endpoint)
    lift_waypoints = []
    for index, point in enumerate(lift_points, start=1):
        solution = _solve_pinch(point, jaw_hold, roll_deg=roll_deg)
        lift_waypoints.append(_waypoint('lift_%d' % index, point, jaw_hold, solution))
    all_waypoints = waypoints + lift_waypoints
    result['waypoints'] = all_waypoints
    result['approach_path'] = waypoints
    result['lift_path'] = lift_waypoints
    bad_path = next((item for item in waypoints if not item['reachable']), None)
    if bad_path is None:
        bad_path = next((item for item in lift_waypoints if not item['reachable']), None)
    if bad_path is not None:
        result.update(status='path_unreachable',
                      reason='path_waypoint_unreachable: %s' % bad_path['name'],
                      failed_waypoint=bad_path)
        return result
    interference = _check_interference(all_waypoints, current_joints_deg, collision_check)
    result['interference'] = interference
    if interference['status'] == 'unknown':
        result.update(status='path_unverified', reason='no_collision_model')
    elif interference['status'] == 'blocked':
        result.update(status='path_interference', reason='collision_detected_along_path')
    else:
        result.update(status='reachable', reason=None)
    return result



def plan_from_observation(record, **kwargs):
    """用 ``locate`` 观测记录调用 :func:`plan_grasp`（只接受当帧车身系三维点）。"""
    if not isinstance(record, dict):
        return {'schema': SCHEMA, 'status': 'insufficient_evidence',
                'reason': 'missing_observation_record', 'target_point_base_m': None}
    if record.get('status') != 'located_3d':
        return {'schema': SCHEMA, 'status': 'insufficient_evidence',
                'reason': record.get('reject_reason') or 'observation_not_located_3d',
                'target_point_base_m': None}
    point = record.get('point_3d') or {}
    if point.get('frame') != 'base_link':
        return {'schema': SCHEMA, 'status': 'insufficient_evidence',
                'reason': record.get('base_frame_withheld_reason') or 'no_base_link_point',
                'target_point_base_m': None}
    result = plan_grasp(point.get('xyz'), **kwargs)
    result['observation_id'] = record.get('observation_id')
    result['evidence_frames'] = list(record.get('evidence_frames') or [])
    result['point_source'] = point.get('source')
    return result


def propose_stance(point_base, *, nominal_xy=NOMINAL_STANCE_XY_M,
                   lateral_tolerance_m=LATERAL_PARKING_TOLERANCE_M):
    """按已验证标称工位给出停靠位移；Z 不随底盘改变，必须先通过 IK 验证。

    ``forward_m`` 沿当前车头方向（+X），``lateral_m`` 沿车左（+Y）。首版只
    验证直行停靠（横向偏差在容差内）；超出则返回 ``requires_lateral_motion``，
    不假装差速底盘可以原地横移。
    """
    try:
        target = np.asarray(point_base, dtype=np.float64)
    except (TypeError, ValueError):
        target = np.empty(0)
    if target.shape != (3,) or not np.isfinite(target).all():
        return {'schema': SCHEMA, 'status': 'insufficient_evidence',
                'reason': 'missing_or_invalid_point_base', 'target_point_base_m': None}
    nominal = np.array([float(nominal_xy[0]), float(nominal_xy[1]), float(target[2])])
    check = plan_grasp(nominal, collision_check=None)
    base = {
        'schema': SCHEMA, 'target_point_base_m': _round_list(target),
        'nominal_stance_xy_m': [float(nominal_xy[0]), float(nominal_xy[1])],
        'desired_pinch_base_m': _round_list(nominal),
        'forward_m': round(float(target[0] - nominal[0]), 5),
        'lateral_m': round(float(target[1] - nominal[1]), 5),
        'yaw_rad': 0.0,
        'lateral_tolerance_m': float(lateral_tolerance_m),
        'workspace_check': {'status': check['status'], 'reason': check['reason']},
        'verified_workspace_source': 'pc/rua_esp/trajectory.py nominal grasp [0.240, 0.060, 0.130]',
    }
    if check['status'] not in ('reachable', 'path_unverified'):
        base.update(status='no_feasible_stance', reason='nominal_stance_unreachable')
        return base
    if abs(base['lateral_m']) > float(lateral_tolerance_m):
        base.update(status='requires_lateral_motion',
                    reason='lateral_offset_exceeds_forward_parking_tolerance')
        return base
    base.update(status='stance_proposed', reason=None)
    return base
