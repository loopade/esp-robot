"""任务 N · M4（抓取交付）仿真端到端集成：真实停靠 → 停车后重新观测 → 按观测
IK 规划抓取 → 抬升/携带/交付点下降/松爪 → 独立真值核验最终落点。

本脚本不新增识别、规划或执行逻辑，直接复用已验收模块：
  * ``verify_reachability.Rig`` / ``TwinCollisionOracle`` / ``STOW_DEG``
  * ``verify_gp.park_by_text`` / ``_waypoints_from_plan`` / ``_execute_waypoints``
    / ``_block_pose`` / ``_joints_for_point``（任务 G+P 已验收的停靠与抓取尝试）
  * ``reachability.plan_grasp`` / ``trajectory``（任务 Q 已验收的 IK 与抓取几何）
新增的只是：把它们串成**同一个不重置场景的连续 episode**（真实链路），并在
真实抓取出现已知失败模式（观测表面点与物体中心的 XY 偏差，见 `FACTS.md`
「中文指物与轻量跟踪」与 `verify_gp.py` 的 S2）时，在同一 episode 内继续一段
明确标注为「诊断性延续（oracle，仅用于独立评测，不反馈进规划器/观测工具）」
的抬升→携带→交付点下降→松爪，核查这段物理链路本身是否可行。诊断性延续的
结果**不计入 M4 真实通过**，只用于定位下一个待改的环节。

依据：`GOOSE_ARCHITECTURE.md` 第 9 节任务 N、第 5.2 节「必须能推翻错误前提」；
`FACTS.md`「抓取执行链」「不结单」。

运行：

    <python with numpy/cv2/mujoco> pc/rua_esp/verify_m4_pipeline.py
    <...> pc/rua_esp/verify_m4_pipeline.py --self-test   # 跳过 G0，仅本脚本自身的结构性检查

退出码与其余 verify_*.py 一致：1=出现反证，2=通过但未经 G4 独立复验，
0 仅限 --self-test。
"""
from __future__ import annotations

import json
import os
import sys
import time
from pathlib import Path

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
TWIN_DIR = os.path.normpath(os.path.join(HERE, '..', 'twin'))
sys.path.insert(0, HERE)
sys.path.insert(0, TWIN_DIR)

import reachability as rc              # noqa: E402
import trajectory as tj                # noqa: E402
from verify_reachability import Rig, TwinCollisionOracle, STOW_DEG  # noqa: E402
from verify_gp import (                 # noqa: E402
    TEXT, park_by_text, _waypoints_from_plan, _execute_waypoints,
    _block_pose, _joints_for_point, RETIRE_REASONS,
    _scene, _load_scene, _calibrated_grasp,
)

SCENE = os.path.join(TWIN_DIR, 'scene_grounding.json')
REPORT = os.path.join(HERE, 'runs', 'verify_m4_pipeline_report.json')
FRAMES_DIR = os.path.join(HERE, 'runs', 'm4_frames')

# 交付点与既有能力探测（verify_gp.py 的 capability_probe）共用同一坐标，
# 便于与已有诊断结果对照，不是新发明的位置。
DELIVERY_POINT_BASE_M = np.array([0.20, 0.12, 0.13])
DELIVERY_XY_TOL_M = 0.03
DELIVERED_Z_MAX_M = 0.18
LIFT_MIN_DELTA_M = 0.10
LIFT_MIN_ABS_M = 0.20
DROP_DETECT_DELTA_M = 0.05
DROP_DETECT_FLOOR_M = 0.18


class Checks:
    def __init__(self):
        self.items = []

    def add(self, name, passed, detail=None):
        self.items.append({'name': name, 'pass': bool(passed), 'detail': detail or {}})
        tag = 'PASS' if passed else 'FAIL'
        print('%-4s %-42s %s' % (tag, name, detail or ''))


def _snapshot_factory(images):
    # 每次运行清空旧帧，避免上一轮（可能走了不同分支）的残留图片与本次
    # report.json 的 images 字段对不上。
    import shutil
    shutil.rmtree(FRAMES_DIR, ignore_errors=True)
    os.makedirs(FRAMES_DIR, exist_ok=True)

    def snapshot(stage, rgb):
        path = Path(FRAMES_DIR) / (stage + '.png')
        if not cv2.imwrite(str(path), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)):
            raise OSError(path)
        images[stage] = str(path.relative_to(Path(REPORT).parent))

    return snapshot


def _lifted(before_z, after_z):
    return bool((after_z - before_z) >= LIFT_MIN_DELTA_M and after_z > LIFT_MIN_ABS_M)


def _carry_lower_release(rig, lift_end_point_m, dest_xyz_m, jaw_hold, snapshot, tag):
    """从抬升终点沿一条同时改变 XY 与 Z 的对角直线移到交付点、松爪释放，
    全程记录独立真值（仅评测用）。

    不读取仿真真值给规划器——这里的真值只用于本脚本自己判定结果，不传回
    ``reachability``/``trajectory``/``observation``。

    路径形状（2026-12-24 诊断，`.workbuddy/memory/2026-12-22.md`「阻塞点2」）：
    早期实现是「先把全部水平位移走完（8 段 translate，只变 XY）、再把全部下降
    走完（5 段 descend，只变 Z）」，经独立诊断证实这个两段式路径本身会在
    translate→descend 过渡后的几个物理周期内让接触点从 2 掉到 0、物体脱落
    自由落体——已验证这与速度/路点密度无关（加密路点、整体减速均未消除脱落，
    见 `diag_descent_steps_sweep.py`）；而纯水平搬运（`verify_gp.py` S6）与纯
    垂直下降（`diag_vertical_only.py`，原地不变 XY 下降到同一高度）各自独立做
    都不脱落。把两段合并成一条同时改变 XY 和 Z 的对角直线（本函数当前实现）
    后，在 3 个不同交付点（2 个可达）上独立重跑均未脱落，是轨迹形状本身的
    通用修正，不是针对某个交付点坐标的调参——但这是「轨迹规避方案」，不是
    对脱落物理根因（夹爪位置伺服无夹持力反馈、纯摩擦持物在大幅重新定位下
    稳定性边界未知）的底层建模修复，真正的根因未定位到具体力学参数。
    """
    start = np.asarray(lift_end_point_m, dtype=np.float64)
    dest = np.asarray(dest_xyz_m, dtype=np.float64)
    result = {'path': [], 'dropped_segment': None, 'ik_error': None}
    previous_z = None
    last_wp = None
    n_steps = 12

    def _run_segment(point, phase, index):
        nonlocal previous_z, last_wp
        wp = _joints_for_point(point, jaw_hold)
        rig.step(0.9, arm_goal=wp)
        last_wp = wp
        truth = _block_pose(rig)
        z = float(truth[2])
        if (result['dropped_segment'] is None and previous_z is not None
                and previous_z > DROP_DETECT_FLOOR_M and z < previous_z - DROP_DETECT_DELTA_M):
            result['dropped_segment'] = '%s_%d' % (phase, index)
        previous_z = z
        return {'pinch_base_m': [round(float(v), 4) for v in point],
                'object_z_m': round(z, 4),
                'object_xy_m': [round(float(truth[0]), 4), round(float(truth[1]), 4)],
                'segment': index}

    try:
        for index in range(1, n_steps + 1):
            point = start + (dest - start) * (index / float(n_steps))
            entry = _run_segment(point, 'diagonal', index)
            result['path'].append(entry)
        if last_wp is not None:
            rig.step(0.4, arm_goal=last_wp)
        snapshot(tag + '_after_diagonal_move', rig.twin.capture(include_depth=False)['rgb'])
    except ValueError as error:
        result['ik_error'] = str(error)

    dropped = result['dropped_segment'] is not None
    result['dropped'] = dropped
    if not dropped and result['ik_error'] is None:
        # 松爪：按已验证的闭合序列反向张开到 JAW_PRE（不是未经验证的「全开」）。
        for angle in reversed(tj.close_series(tj.JAW_PRE, jaw_hold)):
            wp = _joints_for_point(dest, angle)
            rig.step(0.6, arm_goal=wp)
        rig.step(0.6, arm_goal=wp)  # 松开后原地多停一拍，让残余接触力沉降
        snapshot(tag + '_after_release', rig.twin.capture(include_depth=False)['rgb'])
        released = True
    else:
        released = False
    truth_final = _block_pose(rig)
    # 交付点 dest 是 base_link 系坐标（DELIVERY_POINT_BASE_M），_block_pose 取的
    # 是世界系刚体原点——两者必须先换到同一坐标系再比较，否则 xy_err 会恒混入
    # 车身世界位置这个常数偏移（2026-12-24 复核既有实现时发现的既存 bug，一并
    # 修正，不是本轮新引入）。
    base_world_xy = np.asarray(rig.base_pose()[0][:2], dtype=np.float64)
    dest_world_xy = base_world_xy + dest[:2]
    result['released'] = released
    result['final_object_xy_m'] = [round(float(truth_final[0]), 4),
                                    round(float(truth_final[1]), 4)]
    result['final_object_z_m'] = round(float(truth_final[2]), 4)
    xy_err = float(np.linalg.norm(np.asarray(result['final_object_xy_m']) - dest_world_xy))
    result['delivery_xy_error_m'] = round(xy_err, 4)
    result['dest_world_xy_m'] = [round(float(v), 4) for v in dest_world_xy]
    result['delivered'] = bool(
        released and not dropped and result['ik_error'] is None
        and xy_err <= DELIVERY_XY_TOL_M
        and result['final_object_z_m'] <= DELIVERED_Z_MAX_M)
    return result



def _counterfactual_dock_requires_motion(checks):
    """若根假设错误则会失败的检查：屏蔽底盘执行后，文本停靠必须失败。

    与 `verify_gp.py` 的 T7/E5 同一思路：证明「停靠成功」不是脚本默认假设，
    而是真的依赖底盘执行到位。"""
    rig = Rig(SCENE, chassis_enabled=False)
    try:
        oracle = TwinCollisionOracle(rig.twin, ignore=('block',))
        park = park_by_text(rig, oracle)
        checks.add(
            'counterfactual_dock_disabled_fails',
            park.get('success') is False,
            {'success': park.get('success'), 'reason': park.get('reason'),
             'chassis_ignored': rig.runtime.stats.get('chassis_ignored', 0)})
    finally:
        rig.close()


def _sequential_translate_then_descend(rig, lift_end_point_m, dest_xyz_m, jaw_hold):
    """历史对照（2026-12-24 诊断前的实现）：先把全部水平位移走完、再把全部
    下降走完。独立诊断已证实这个路径形状本身会导致脱落（与速度/路点密度无关，
    见 `.workbuddy/memory/2026-12-22.md`「阻塞点2」），本函数只用于反例检查，
    不是正式代码路径，不被 `_carry_lower_release` 调用。
    """
    import trajectory as tj_local
    start = np.asarray(lift_end_point_m, dtype=np.float64)
    dest = np.asarray(dest_xyz_m, dtype=np.float64)
    above = np.array([dest[0], dest[1], float(start[2])])
    dropped = False
    previous_z = None
    for index in range(1, 9):
        point = start + (above - start) * (index / 8.0)
        wp = _joints_for_point(point, jaw_hold)
        rig.step(0.9, arm_goal=wp)
        z = float(_block_pose(rig)[2])
        if (not dropped and previous_z is not None
                and previous_z > DROP_DETECT_FLOOR_M and z < previous_z - DROP_DETECT_DELTA_M):
            dropped = True
        previous_z = z
    for index in range(1, 6):
        point = above + (dest - above) * (index / 5.0)
        wp = _joints_for_point(point, jaw_hold)
        rig.step(0.9, arm_goal=wp)
        z = float(_block_pose(rig)[2])
        if (not dropped and previous_z is not None
                and previous_z > DROP_DETECT_FLOOR_M and z < previous_z - DROP_DETECT_DELTA_M):
            dropped = True
        previous_z = z
    return dropped


def _counterfactual_diagonal_carry_fixes_drop(checks):
    """若根假设错误则会失败的检查（阻塞点2）：同一次真实抬升结果，分别喂给
    「历史两段式路径（先搬运再下降）」与「新对角合并路径」，前者必须复现脱落、
    后者必须不脱落且交付成功——证明新路径不是凑巧，而是真的改变了会不会脱落
    这个结果；若把新路径换回历史路径，结果应该变回脱落。
    """
    rig = Rig(SCENE)
    try:
        aligned_path = _scene(os.path.dirname(REPORT), _load_scene(SCENE),
                              '_m4_s8_aligned.json', robot_pos=[0.22, 0.0, 0.0])
    finally:
        rig.close()

    # 历史路径对照：必须复现脱落。
    rig_old = Rig(aligned_path)
    try:
        t_grasp, waypoints = _calibrated_grasp()
        before = _block_pose(rig_old)
        _execute_waypoints(rig_old, waypoints)
        after = _block_pose(rig_old)
        lifted_old = _lifted(before[2], after[2])
        dropped_old = (
            _sequential_translate_then_descend(
                rig_old, t_grasp.lift_end, DELIVERY_POINT_BASE_M, tj.JAW_HOLD)
            if lifted_old else None)
    finally:
        rig_old.close()

    # 新路径：用正式的 _carry_lower_release（对角合并路径）。
    rig_new = Rig(aligned_path)
    try:
        t_grasp2, waypoints2 = _calibrated_grasp()
        before2 = _block_pose(rig_new)
        _execute_waypoints(rig_new, waypoints2)
        after2 = _block_pose(rig_new)
        lifted_new = _lifted(before2[2], after2[2])
        delivery_new = (
            _carry_lower_release(rig_new, t_grasp2.lift_end, DELIVERY_POINT_BASE_M,
                                 tj.JAW_HOLD, lambda *_a, **_k: None, tag='s8')
            if lifted_new else {'delivered': None, 'dropped': None})
    finally:
        rig_new.close()
        try:
            os.remove(aligned_path)
        except OSError:
            pass

    checks.add(
        'counterfactual_sequential_path_still_drops',
        lifted_old is True and dropped_old is True,
        {'lifted': lifted_old, 'dropped_with_old_sequential_path': dropped_old})
    checks.add(
        'diagonal_carry_path_delivers_without_dropping',
        lifted_new is True and delivery_new.get('dropped') is False
        and delivery_new.get('delivered') is True,
        {'lifted': lifted_new, 'dropped': delivery_new.get('dropped'),
         'delivered': delivery_new.get('delivered'),
         'delivery_xy_error_m': delivery_new.get('delivery_xy_error_m'),
         'final_object_z_m': delivery_new.get('final_object_z_m')})



def run():
    checks = Checks()
    images = {}
    snapshot = _snapshot_factory(images)
    started = time.time()

    _counterfactual_dock_requires_motion(checks)
    _counterfactual_diagonal_carry_fixes_drop(checks)

    rig = Rig(SCENE)
    try:
        truth_initial_world = _block_pose(rig).copy()
        oracle = TwinCollisionOracle(rig.twin, ignore=('block',))

        # ---------------- 真实链路：停靠 → 重新观测 → 抓取尝试 ----------------
        park = park_by_text(rig, oracle, snapshot=snapshot, text=TEXT)
        trace = park.get('trace', {})
        initial = park.get('initial') or {}
        final_obs = park.get('final_observation') or {}
        final_plan = park.get('final_plan') or {}
        base_world = rig.base_pose()[0]
        dock_ok = (
            park.get('success') is True
            and final_plan.get('status') == 'reachable'
            and (final_obs.get('evidence_frames') or [None])[0] != initial.get('frame_id')
            and (park.get('old_invalidation') or {}).get('reason') in RETIRE_REASONS)
        checks.add('dock_and_relocate_on_new_frame', dock_ok, {
            'success': park.get('success'), 'reason': park.get('reason'),
            'initial_frame': initial.get('frame_id'),
            'final_frame': (final_obs.get('evidence_frames') or [None])[0],
            'retire_reason': (park.get('old_invalidation') or {}).get('reason'),
            'final_plan_status': final_plan.get('status'),
            'forward_m': trace.get('stance', {}).get('forward_m'),
            'lateral_m': trace.get('stance', {}).get('lateral_m'),
        })

        real_grasp = {'attempted': False}
        real_delivery = {'attempted': False}
        m4_real_success = False

        if dock_ok:
            # 与 verify_gp.py 主链路同一处理：抓取执行用深度修正后的瞄准点，
            # 停靠判定（dock_ok）仍只看未修正的 final_plan。
            grasp_plan = rc.plan_from_observation(
                final_obs, current_joints_deg=STOW_DEG, collision_check=oracle,
                depth_correction_m=rc.ASSUMED_NEAR_FACE_DEPTH_CORRECTION_M)
            grasp_plan_ok = grasp_plan.get('status') == 'reachable'
            active_plan = grasp_plan if grasp_plan_ok else final_plan
            waypoints = _waypoints_from_plan(active_plan)
            before = _block_pose(rig)
            exec_info = _execute_waypoints(rig, waypoints, pregrasp=snapshot)
            snapshot('after_grasp_attempt', rig.twin.capture(include_depth=False)['rgb'])
            after = _block_pose(rig)
            lifted = _lifted(before[2], after[2])
            planned_point = np.asarray(active_plan['target_point_base_m'], dtype=np.float64)
            truth_center_base = truth_initial_world - np.asarray(base_world, dtype=np.float64)
            xy_offset = float(np.linalg.norm(truth_center_base[:2] - planned_point[:2]))
            real_grasp = {
                'attempted': True, 'lifted': lifted,
                'waypoint_count': exec_info['waypoint_count'],
                'final_joint_error_deg': exec_info['final_error_deg'],
                'depth_correction_applied': grasp_plan_ok,
                'raw_observed_point_base_m': final_plan.get('target_point_base_m'),
                'planned_point_base_m': [round(float(v), 4) for v in planned_point],
                'truth_center_base_m': [round(float(v), 4) for v in truth_center_base],
                'xy_offset_surface_to_center_m': round(xy_offset, 4),
                'object_z_before_m': round(float(before[2]), 4),
                'object_z_after_m': round(float(after[2]), 4),
            }
            checks.add('real_grasp_attempt_executed_18wp', exec_info['waypoint_count'] == 18,
                       {'waypoint_count': exec_info['waypoint_count'], 'lifted': lifted})
            checks.add('real_offset_is_measured_not_zero', xy_offset > 0.0,
                       {'xy_offset_surface_to_center_m': round(xy_offset, 4)})

            if lifted:
                lift_end_point = active_plan['lift_path'][-1]['point_m']
                real_delivery = _carry_lower_release(
                    rig, lift_end_point, DELIVERY_POINT_BASE_M, tj.JAW_HOLD,
                    snapshot, tag='real')
                real_delivery['attempted'] = True
                m4_real_success = bool(real_delivery.get('delivered'))
                checks.add('real_carry_descend_release_recorded',
                           real_delivery.get('dropped') is not None, real_delivery)
            else:
                real_delivery = {'attempted': False, 'reason': 'grasp_not_lifted'}
        else:
            real_grasp = {'attempted': False, 'reason': 'dock_or_relocate_failed'}

        checks.add('no_fabricated_m4_success',
                   (m4_real_success is False) or bool(
                       real_grasp.get('lifted') and real_delivery.get('delivered')),
                   {'m4_real_success': m4_real_success})

        # ---------- 诊断性延续（oracle）：不计入 M4 通过，仅定位下一环节 ----------
        oracle_grasp = {'attempted': False}
        oracle_delivery = {'attempted': False}
        if dock_ok and not real_grasp.get('lifted', False):
            truth_now_world = _block_pose(rig)
            base_world_now = rig.base_pose()[0]
            truth_now_base = truth_now_world - np.asarray(base_world_now, dtype=np.float64)
            # 诊断目标只替换 XY（真值质心），Z 仍沿用真实链路 locate() 实测到的
            # 抓取高度——这样只隔离「表面点 XY 与质心 XY 的偏差」这一个变量，
            # 不同时把 Z 也换成真值质心高度（真实抓取高度选取是否恰当是另一个
            # 问题，不应该和 XY 偏差混在一次诊断里）。若真实链路未抓取尝试
            # （停靠失败），退化为使用真值质心 Z。
            if real_grasp.get('attempted'):
                oracle_z = float(real_grasp['planned_point_base_m'][2])
            else:
                oracle_z = float(truth_now_base[2])
            oracle_target = np.array([truth_now_base[0], truth_now_base[1], oracle_z])
            rig.stow_arm()
            oracle_plan = rc.plan_grasp(oracle_target, current_joints_deg=STOW_DEG,
                                        collision_check=oracle)
            target_match_m = float(np.linalg.norm(
                np.asarray((oracle_plan.get('target_point_base_m') or [0, 0, 0])[:2])
                - truth_now_base[:2]))
            checks.add('oracle_xy_matches_truth_centroid', target_match_m < 1e-3,
                       {'xy_match_error_m': round(target_match_m, 6),
                        'oracle_target_base_m': [round(float(v), 4) for v in oracle_target],
                        'z_source': 'real_observed' if real_grasp.get('attempted')
                                    else 'truth_centroid_fallback'})
            if oracle_plan.get('status') == 'reachable':
                owp = _waypoints_from_plan(oracle_plan)
                obefore = _block_pose(rig)
                oexec = _execute_waypoints(
                    rig, owp, pregrasp=lambda s, rgb: snapshot('oracle_' + s, rgb))
                snapshot('oracle_after_grasp_attempt',
                         rig.twin.capture(include_depth=False)['rgb'])
                oafter = _block_pose(rig)
                olifted = _lifted(obefore[2], oafter[2])
                oracle_grasp = {
                    'attempted': True, 'lifted': olifted,
                    'waypoint_count': oexec['waypoint_count'],
                    'final_joint_error_deg': oexec['final_error_deg'],
                    'target_point_base_m': oracle_plan.get('target_point_base_m'),
                }
                checks.add('oracle_grasp_attempt_executed_18wp',
                           oexec['waypoint_count'] == 18, oracle_grasp)
                if olifted:
                    olift_end = oracle_plan['lift_path'][-1]['point_m']
                    oracle_delivery = _carry_lower_release(
                        rig, olift_end, DELIVERY_POINT_BASE_M, tj.JAW_HOLD,
                        snapshot, tag='oracle')
                    oracle_delivery['attempted'] = True
                else:
                    oracle_delivery = {'attempted': False, 'reason': 'oracle_grasp_not_lifted'}
            else:
                oracle_grasp = {'attempted': False,
                                 'reason': 'oracle_plan_%s' % oracle_plan.get('status'),
                                 'oracle_target_base_m': [round(float(v), 4)
                                                          for v in oracle_target],
                                 'failed_waypoint': (oracle_plan.get('failed_waypoint') or {})
                                 .get('name'),
                                 'endpoint_reachable': (oracle_plan.get('endpoint') or {})
                                 .get('reachable')}

        report = {
            'schema': 'esp_m4_pipeline_v1',
            'scene': SCENE,
            'scope': 'simulation_only',
            'task_acceptance': 'unverified',
            'note': '真实链路（dock/relocate/grasp/deliver）与诊断性延续（oracle）'
                    '分开记录；仿真真值只用于独立评测与本脚本自身判定，不传给'
                    '规划器或观测工具；oracle 结果不计入 M4 真实通过。',
            'images': images,
            'delivery_point_base_m': [round(float(v), 4) for v in DELIVERY_POINT_BASE_M],
            'real': {
                'dock': {'success': park.get('success'), 'reason': park.get('reason'),
                          'stance': trace.get('stance'),
                          'final_plan_status': final_plan.get('status'),
                          'initial_frame': initial.get('frame_id'),
                          'final_frame': (final_obs.get('evidence_frames') or [None])[0]},
                'grasp': real_grasp,
                'delivery': real_delivery,
                'm4_endtoend_success': m4_real_success,
            },
            'diagnostic_oracle_continuation': {
                'disclaimer': '仅用于定位下一个待改环节，不是 M4 的真实通过证据；'
                              '抓取目标的 XY 取自独立真值质心（未经由 locate()/观测'
                              '得到），Z 仍沿用真实链路实测到的抓取高度，只隔离'
                              'XY 表面点与质心偏差这一个变量。',
                'grasp': oracle_grasp,
                'delivery': oracle_delivery,
            },
            'checks': checks.items,
            'summary': {
                'passed': sum(1 for c in checks.items if c['pass']),
                'total': len(checks.items),
                'failed': [c['name'] for c in checks.items if not c['pass']],
                'elapsed_s': round(time.time() - started, 2),
            },
        }
        os.makedirs(os.path.dirname(REPORT), exist_ok=True)
        with open(REPORT, 'w', encoding='utf-8') as handle:
            json.dump(report, handle, ensure_ascii=False, indent=2)
        return report
    finally:
        rig.close()


if __name__ == '__main__':
    from verify_fpv import preflight
    self_test = preflight(SCENE)
    report = run()
    failed = report['summary']['failed']
    print('\n%d/%d 结构性检查通过' % (report['summary']['passed'], report['summary']['total']))
    print('REAL  dock=%s grasp_lifted=%s delivered=%s m4_endtoend_success=%s' % (
        report['real']['dock'].get('success'),
        report['real']['grasp'].get('lifted'),
        report['real']['delivery'].get('delivered'),
        report['real']['m4_endtoend_success']))
    oc = report['diagnostic_oracle_continuation']
    print('ORACLE(diagnostic, NOT counted) grasp_lifted=%s delivered=%s' % (
        oc['grasp'].get('lifted'), oc['delivery'].get('delivered')))
    print('report: %s' % REPORT)
    if failed:
        print('FAILED: ' + ', '.join(failed))
        raise SystemExit(1)
    raise SystemExit(0 if self_test else 2)
