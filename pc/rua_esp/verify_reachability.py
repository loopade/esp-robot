"""任务 Q+P+T 软件回归：可达性/最近解、路径干涉、观测选站位与停车重测。

    python pc/rua_esp/verify_reachability.py

仅用 URDF 模型、隔离孪生与离线观测，不接真机。验证内容：
  1. Q：200 组随机关节角 FK→解析 IK→FK 回代残差 <0.5 mm；无解时返回最近
     可达解与三维偏差，不静默截断；终点有解但沿途干涉必须拒绝。
  2. P+T：初始可见但臂够不到的红色目标 → 车载观测选停靠位 → 收臂直行/停车
     （正常 AUT1 指令）→ 停车后新帧重新定位并复核可达；旧观测退入历史。
  3. 反证：截断底盘执行（--disable-chassis）时原流程必须失败并留下原因；
     无可行站位、仅二维/无车身点、无碰撞模型等证据不足情形明确拒绝。
  4. 缺项单列：10 个台架实测可达位姿缺真机数据，不计入通过数。

仿真真值（车身世界位姿、目标真实位置）只用于独立评测核对，不传给规划器或观测工具。
"""
from __future__ import annotations

import copy
import json
import os
import shutil
import socket
import sys
import tempfile
import time

import cv2
import mujoco
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
TWIN_DIR = os.path.normpath(os.path.join(HERE, '..', 'twin'))
sys.path.insert(0, HERE)
sys.path.insert(0, TWIN_DIR)

import chassis as chassis_mod        # noqa: E402
import ik_solver                      # noqa: E402
import observation as core            # noqa: E402
import reachability as rc             # noqa: E402
import trajectory as tj               # noqa: E402
import wire                           # noqa: E402
from twin import Twin, TwinRuntime    # noqa: E402

SCENE = os.path.join(TWIN_DIR, 'scene_parking.json')
CALIBRATION = os.path.normpath(os.path.join(HERE, '..', 'calibration',
                                            'astra_pro_plus_060F.json'))
REPORT = os.path.join(HERE, 'runs', 'verify_reachability_report.json')
CYCLE_MS = 33.0
STOW_DEG = {name: 0.0 for name in
            ('joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6')}
NOMINAL_XY = rc.NOMINAL_STANCE_XY_M
STANCE_TOL_M = 0.02


def check(name, ok, detail):
    print('%-4s %-4s %s' % ('PASS' if ok else 'FAIL', name, detail), flush=True)
    return {'name': name, 'ok': bool(ok), 'detail': detail}


def udp_socket():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(('127.0.0.1', 0))
    sock.setblocking(False)
    return sock, sock.getsockname()[1]


class LocalTwinSource:
    """把同进程 Twin 的采集转成观测核心 Frame（与 TwinFrameSource 同字段语义）。"""

    kind = 'twin'

    def __init__(self, twin):
        self.twin = twin
        self._seq = 0

    def capture(self, include_depth):
        raw = self.twin.capture('astra', include_depth=include_depth)
        self._seq += 1
        if include_depth and raw.get('depth_m') is None:
            raise RuntimeError('远场请求深度，孪生没有返回 depth_m')
        if not include_depth and raw.get('depth_m') is not None:
            raise RuntimeError('请求关闭整帧深度，孪生仍返回深度')
        return core.Frame(
            frame_id='twin-%06d' % self._seq,
            source_kind='twin', session_id='local-twin',
            rgb=raw['rgb'], depth_m=raw['depth_m'], intrinsic_K=raw['intrinsic_K'],
            T_base_from_optical=raw.get('T_base_from_optical'),
            calibration_id=raw['calibration_id'], calibration_mode='twin_render',
            extrinsics_id='twin_scene_mount_assumed',
            extrinsics_status=('simulation_assumed'
                               if raw.get('T_base_from_optical') is not None else 'missing'),
            origin_kind='twin', captured_at=raw.get('captured_at'),
            capture_clock=raw.get('capture_clock', 'host_wall_clock'),
            camera='astra',
            depth_rendered=bool(include_depth and raw.get('depth_m') is not None),
            depth_disabled_reason=None if include_depth else 'near_field_rgb_only')


class Rig:
    """同进程孪生 + 正常 UDP 臂/底盘指令 + 观测核心；不让工具读仿真真值。"""

    def __init__(self, scene_path, chassis_enabled=True):
        self.scene_path = scene_path
        self.chassis_enabled = bool(chassis_enabled)
        self.twin = Twin(scene_path=scene_path)
        self.arm_sock, self.arm_port = udp_socket()
        self.chassis_sock, self.chassis_port = udp_socket()
        self.sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.runtime = TwinRuntime(self.twin, self.arm_sock, self.chassis_sock,
                                   chassis_enabled)
        self.next_ms = 1000.0
        self.sequence = 1
        self.arm_max_dev_deg = 0.0
        self.unit = core.ObservationUnit(LocalTwinSource(self.twin))

    def step(self, seconds, left=0, right=0, armed=False, arm_goal=None):
        cycles = max(1, int(round(seconds * 1000.0 / CYCLE_MS)))
        for _ in range(cycles):
            if arm_goal is not None:
                self.sender.sendto(wire.encode_simple('enable'),
                                   ('127.0.0.1', self.arm_port))
                self.sender.sendto(wire.encode_goal(arm_goal),
                                   ('127.0.0.1', self.arm_port))
            packet = chassis_mod.encode_packet(self.sequence, left, right, armed)
            self.sequence = (self.sequence + 1) & 0xffff
            self.sender.sendto(packet, ('127.0.0.1', self.chassis_port))
            self.runtime.step_once(self.next_ms)
            self.next_ms += CYCLE_MS
            telemetry = self.twin.plant.telemetry()
            self.arm_max_dev_deg = max(
                self.arm_max_dev_deg,
                max(abs(float(v)) for v in telemetry['current_deg']))

    def stow_arm(self):
        # 收臂 = URDF 零位（大臂竖直朝上，水平外伸≈0）；用正常使能和关节指令确认。
        self.step(0.2, arm_goal=[0.0] * 6)
        self.step(0.2, arm_goal=[0.0] * 6)
        joints = self.twin.plant.telemetry()['current_deg']
        return all(abs(float(v)) <= 1.0 for v in joints)

    def stop_chassis(self):
        self.step(0.45, left=1000, right=1000, armed=False)
        self.step(0.25, left=0, right=0, armed=False)
        return self.twin.chassis.telemetry()['state']

    def base_pose(self):
        """仅独立评测用：车身世界位姿，不传给规划器或观测工具。"""
        position, yaw = self.twin.base_pose()
        return np.asarray(position, dtype=float), float(yaw)

    def close(self):
        self.twin.close()
        for sock in (self.arm_sock, self.chassis_sock, self.sender):
            sock.close()


class TwinCollisionOracle:
    """用孪生 MuJoCo 模型做路径碰撞查询；复现当前车身位姿与机械臂关节。

    只统计机器人臂/手部（不含 base_link 与台面的支撑接触）与未被忽略物体
    之间的接触；目标块在夹持末段允许接触，因此由调用方列入 ignore。
    """

    def __init__(self, twin, ignore=('block',)):
        self.twin = twin
        self.model = twin.model
        self.data = mujoco.MjData(twin.model)
        self.robot_links = set(twin.builder.robot['links'].keys()) - {'base_link'}
        self.ignore = set(ignore)

    def __call__(self, joints_deg):
        base_qa = self.twin.base_qa
        self.data.qpos[base_qa:base_qa + 7] = self.twin.data.qpos[base_qa:base_qa + 7]
        for name in ('joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6'):
            self.data.qpos[self.twin.qpos_adr[name]] = np.radians(float(joints_deg[name]))
        for slave, (master, multiplier, offset) in self.twin.plant.mimic.items():
            self.data.qpos[self.twin.qpos_adr[slave]] = np.radians(
                float(joints_deg[master]) * multiplier + offset)
        mujoco.mj_forward(self.model, self.data)
        for index in range(self.data.ncon):
            contact = self.data.contact[index]
            b1 = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_BODY,
                                   self.model.geom_bodyid[contact.geom1])
            b2 = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_BODY,
                                   self.model.geom_bodyid[contact.geom2])
            if b1 not in self.robot_links and b2 not in self.robot_links:
                continue
            robot = b1 if b1 in self.robot_links else b2
            other = b2 if robot == b1 else b1
            if other in self.ignore:
                continue
            if robot == 'base_link' and other == 'world':
                continue
            return {'robot': robot, 'other': other, 'dist': float(contact.dist)}
        return False


# ---- 观测点选（只用图像，不读仿真真值） ----
def red_click(rgb, row_fraction=0.3):
    mask = (rgb[:, :, 0] > 140) & (rgb[:, :, 1] < 100) & (rgb[:, :, 2] < 90)
    ys, xs = np.nonzero(mask)
    if len(xs) < 30:
        return None, 0
    row = int(round(ys.min() + row_fraction * (ys.max() - ys.min())))
    row_xs = xs[ys == row]
    if not len(row_xs):
        return None, len(xs)
    return [float(row_xs.mean()), float(row)], int(len(xs))


def observe(rig, row_fraction=0.3):
    look = rig.unit.look('rgbd')
    rgb = rig.unit.last_frame.rgb
    point, red_pixels = red_click(rgb, row_fraction=row_fraction)
    if point is None:
        return None, look, {'red_pixels': red_pixels, 'click': None}
    record = rig.unit.locate(point=point)
    meta = {'red_pixels': red_pixels, 'click': [round(point[0], 2), round(point[1], 2)],
            'frame_id': look['frame_id'], 'depth_status': look['depth_status']}
    return record, look, meta


def park_by_observation(rig, oracle, max_attempts=18):
    """确定性选站位流程：观测 → 判不可达 → 选停靠位 → 收臂行驶 → 新帧重定位复核。"""
    trace = {'attempts': [], 'stowed_ok': False, 'stow_max_dev_deg': None}
    trace['stowed_ok'] = rig.stow_arm()
    trace['stow_max_dev_deg'] = rig.arm_max_dev_deg
    obs, look, meta = observe(rig)
    if obs is None or obs.get('status') != 'located_3d':
        return {'success': False, 'reason': 'initial_target_not_located_3d',
                'initial_observation': obs, 'trace': trace}
    initial = {
        'observation_id': obs['observation_id'],
        'frame_id': obs['evidence_frames'][0],
        'point_base_m': list(obs['point_3d']['xyz']),
        'status': obs['status'],
        'look': look,
    }
    plan0 = rc.plan_from_observation(obs, current_joints_deg=STOW_DEG,
                                     collision_check=oracle)
    stance = rc.propose_stance(obs['point_3d']['xyz'])
    trace['initial_meta'] = meta
    trace['initial_plan'] = {'status': plan0['status'], 'reason': plan0['reason'],
                             'nearest_deviation_m': (
                                 plan0.get('endpoint', {}).get('nearest_reachable', {})
                                 .get('deviation_m'))}
    trace['stance'] = {'status': stance['status'], 'reason': stance['reason'],
                       'forward_m': stance.get('forward_m'),
                       'lateral_m': stance.get('lateral_m')}
    if plan0['status'] == 'reachable':
        return {'success': False, 'reason': 'target_already_reachable_before_stance',
                'initial': initial, 'trace': trace}
    if stance['status'] != 'stance_proposed':
        return {'success': False, 'reason': 'no_stance_proposal:%s' % stance['reason'],
                'initial': initial, 'trace': trace}

    latest_obs, latest_look, latest_meta = obs, look, meta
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
            # 最后再取一帧新观测复核（不复用判断用的旧帧坐标）。
            break
        if stance_now['status'] == 'requires_lateral_motion':
            return {'success': False, 'reason': 'requires_lateral_motion',
                    'initial': initial, 'trace': trace}
        if abs(error_x) <= 0.002 and latest_plan['status'] != 'reachable':
            break
        previous_x = float(point[0])
        pulse_s = max(0.25, min(0.9, abs(error_x) / 0.055))
        if abs(error_x) <= STANCE_TOL_M:
            pulse_s = 0.25                    # 原地小幅修正
        duty = 1000 if error_x > 0 else -1000  # error>0：目标在更远处 → 前进
        rig.step(pulse_s, left=duty, right=duty, armed=True)
        rig.stop_chassis()
        latest_obs, latest_look, latest_meta = observe(rig)
        if latest_obs is None or latest_obs.get('status') != 'located_3d':
            return {'success': False, 'reason': 'target_lost_after_drive',
                    'initial': initial, 'trace': trace}
        latest_plan = rc.plan_from_observation(latest_obs,
                                               current_joints_deg=STOW_DEG,
                                               collision_check=oracle)
        new_x = float(latest_obs['point_3d']['xyz'][0])
        if abs(new_x - previous_x) < 5e-4:
            trace['no_progress_m'] = round(new_x - previous_x, 6)
            trace['chassis_ignored'] = rig.runtime.stats.get('chassis_ignored', 0)
            return {'success': False,
                    'reason': 'stance_not_reached_no_observation_progress',
                    'initial': initial, 'final_observation': latest_obs,
                    'final_plan_status': latest_plan['status'], 'trace': trace}

    final_obs, final_look, final_meta = observe(rig)
    if final_obs is None or final_obs.get('status') != 'located_3d':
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
                             if item.get('observation_id') == initial['observation_id']), None)
    success = (final_plan['status'] == 'reachable' and near_nominal
               and final_obs['evidence_frames'][0] != initial['frame_id']
               and old_invalidation is not None
               and old_invalidation.get('reason') == 'superseded_by_new_look'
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
        'final_meta': final_meta, 'final_plan': final_plan, 'final_point_base_m': final_point,
        'near_nominal': bool(near_nominal),
        'active_observations': active, 'old_invalidation': old_invalidation,
        'trace': trace,
        'arm_max_dev_deg': rig.arm_max_dev_deg,
        'base_pose_world_m': rig.base_pose()[0].tolist(),
        'chassis_state': rig.twin.chassis.telemetry()['state'],
    }


def _temp_scene(directory, base_scene, name, robot_pos=None, barrier=None):
    scene = copy.deepcopy(base_scene)
    scene['camera']['calibration'] = os.path.abspath(CALIBRATION)
    if robot_pos is not None:
        scene['robot']['pos'] = list(robot_pos)
    if barrier is not None:
        scene['objects'].append({
            'name': 'barrier', 'shape': 'box', 'half_extent': [0.025, 0.06, 0.025],
            'pos': list(barrier), 'mass': 0.1, 'rgba': [0.2, 0.3, 0.9, 1.0],
            'static': True, 'friction': [0.9, 0.02, 0.001],
            'source': 'Q+P+T 路径干涉反例：挡在接近路径上的静态障碍（仅测试场景）',
        })
    path = os.path.join(directory, name)
    with open(path, 'w', encoding='utf-8') as handle:
        json.dump(scene, handle, ensure_ascii=False, indent=1)
    return path


def main():
    started = time.time()
    results = []
    missing = ['bench_measured_10_reachable_poses: 缺真机台架实测数据（任务 Q 要求 10 个实测可达位姿全部有解）']
    workdir = tempfile.mkdtemp(prefix='verify-reach-')
    report = {'schema': 'esp_reachability_report_v1', 'scene': SCENE,
              'scope': 'software_only', 'task_acceptance': 'unverified',
              'missing': missing, 'checks': [], 'runs': {}}
    try:
        # Q1: 200 组随机关节角 FK→解析 IK→FK 回代残差 < 0.5 mm
        residual_mm = ik_solver.verify(n=200)
        results.append(check('Q1_ik_urdf_roundtrip_200',
                             len(residual_mm) == 200 and float(residual_mm.max()) < 0.5,
                             '200 组 FK→解析 IK→FK 最大残差 %.6f mm（阈值 <0.5）'
                             % float(residual_mm.max())))

        # Q2: 无解返回最近可达解与偏差；工具层不静默截断
        report_far = ik_solver.solve_pose_report([0.60, 0.10, 0.20])
        nearest_pose = report_far['joints']
        fk_nearest = ik_solver.fk(nearest_pose)[ik_solver.TOOL][1]
        residual = float(np.linalg.norm(fk_nearest - np.asarray(report_far['nearest_xyz'])))
        dev_consistent = abs(
            report_far['deviation_m']
            - float(np.linalg.norm(np.asarray([0.60, 0.10, 0.20])
                                   - np.asarray(report_far['nearest_xyz'])))) < 1e-9
        limits_ok = all(
            ik_solver.JOINTS[name]['limit'][0] - 1e-6 <= report_far['joints'][name]
            <= ik_solver.JOINTS[name]['limit'][1] + 1e-6
            for name in ('joint_1', 'joint_2', 'joint_3'))
        results.append(check(
            'Q2_nearest_reachable_with_deviation',
            (not report_far['reached']) and dev_consistent and limits_ok
            and residual < 0.5e-3 and report_far['deviation_m'] > 0.1,
            'reached=%s deviation=%.4f m，最近解回代残差 %.6f mm，偏差与 nearest 一致=%s'
            % (report_far['reached'], report_far['deviation_m'], residual * 1000,
               dev_consistent)))

        # Q3: 端点有解但路径中间点无解 → 区分 endpoint_reachable 与 path_unreachable
        # （0.20 m 高抓取点终点可达，但抬升路径后段超出可达壳；低抓取点 z≤0.15
        #  的接近路径与 trajectory.build 一致，预抓点高度固定 0.300 m。）
        path_case = rc.plan_grasp([0.24, 0.06, 0.20], collision_check=None)
        results.append(check(
            'Q3_path_unreachable_distinct_from_endpoint',
            path_case['status'] == 'path_unreachable'
            and path_case.get('endpoint', {}).get('reachable') is True
            and 'grasp' not in (path_case.get('failed_waypoint') or {}).get('name', ''),
            'status=%s endpoint_reachable=%s failed=%s'
            % (path_case['status'], path_case.get('endpoint', {}).get('reachable'),
               (path_case.get('failed_waypoint') or {}).get('name'))))

        # P/T 正例：初始可见但不可达 → 选站位 → 收臂直行停车 → 新帧重定位复核
        rig = Rig(SCENE)
        try:
            oracle = TwinCollisionOracle(rig.twin, ignore=('block',))
            run = park_by_observation(rig, oracle)
            report['runs']['positive'] = run
            trace = run.get('trace', {})
            initial = run.get('initial') or {}
            final_obs = run.get('final_observation') or {}
            final_plan = run.get('final_plan') or {}
            checks = [
                ('T1_initial_visible_but_unreachable',
                 initial.get('status') == 'located_3d'
                 and trace.get('initial_plan', {}).get('status') == 'endpoint_unreachable',
                 '初始观测=%s 规划=%s，最近可达偏差 %.4f m'
                 % (initial.get('status'), trace.get('initial_plan', {}).get('status'),
                    trace.get('initial_plan', {}).get('nearest_deviation_m') or -1)),
                ('T2_stance_selected_from_observation',
                 trace.get('stance', {}).get('status') == 'stance_proposed'
                 and trace.get('stance', {}).get('forward_m', 0) > 0.15
                 and trace.get('stowed_ok') is True,
                 '停靠提议=%s 前进 %.4f m，横向 %.4f m；收臂=%s'
                 % (trace.get('stance', {}).get('status'),
                    trace.get('stance', {}).get('forward_m') or -1,
                    trace.get('stance', {}).get('lateral_m') or 0,
                    trace.get('stowed_ok'))),
                ('T3_parked_and_rechecked_on_new_frame',
                 run.get('success') is True
                 and final_obs.get('evidence_frames', [None])[0]
                 != initial.get('frame_id')
                 and final_plan.get('status') == 'reachable'
                 and trace.get('stowed_ok') is True,
                 'success=%s reason=%s；初始帧=%s 最终帧=%s；最终规划=%s'
                 % (run.get('success'), run.get('reason'), initial.get('frame_id'),
                    (final_obs.get('evidence_frames') or [None])[0],
                    final_plan.get('status'))),
                ('T4_old_observation_superseded_not_reused',
                 (run.get('old_invalidation') or {}).get('reason') == 'superseded_by_new_look'
                 and len(run.get('active_observations') or []) == 1
                 and run['active_observations'][0]['observation_id']
                 == final_obs.get('observation_id')
                 and run.get('old_invalidation', {}).get('point_3d') is not None,
                 '旧观测失效原因=%s，实时层仅保留最终观测=%s'
                 % ((run.get('old_invalidation') or {}).get('reason'),
                    [item['observation_id'] for item in run.get('active_observations') or []])),
                ('T5_arm_stowed_during_drive',
                 trace.get('stowed_ok') is True
                 and run.get('arm_max_dev_deg', 99) <= 1.0,
                 '收臂=%s，行驶全程最大关节偏离零位 %.3f°（阈值 ≤1°）'
                 % (trace.get('stowed_ok'), run.get('arm_max_dev_deg', -1))),
                ('T6_independent_base_motion_check',
                 run.get('base_pose_world_m') is not None
                 and float(run['base_pose_world_m'][0]) > 0.15
                 and run.get('chassis_state') in ('disarmed', 'failsafe'),
                 '独立评测车身世界位姿 x=%.4f m（阈值 >0.15），底盘状态=%s'
                 % (float((run.get('base_pose_world_m') or [0])[0]),
                    run.get('chassis_state'))),
            ]
            for name, ok, detail in checks:
                results.append(check(name, ok, detail))
        finally:
            rig.close()

        # 反证：截断底盘执行时同一流程必须失败并留下原因
        blocked_rig = Rig(SCENE, chassis_enabled=False)
        try:
            blocked_oracle = TwinCollisionOracle(blocked_rig.twin, ignore=('block',))
            blocked_run = park_by_observation(blocked_rig, blocked_oracle, max_attempts=4)
            report['runs']['chassis_disabled'] = blocked_run
            results.append(check(
                'T7_chassis_disabled_counterexample_fails',
                blocked_run.get('success') is False
                and blocked_run.get('reason') == 'stance_not_reached_no_observation_progress'
                and blocked_run.get('trace', {}).get('chassis_ignored', 0) > 0
                and blocked_run.get('final_plan_status') == 'endpoint_unreachable',
                'success=%s reason=%s chassis_ignored=%s final_plan=%s'
                % (blocked_run.get('success'), blocked_run.get('reason'),
                   blocked_run.get('trace', {}).get('chassis_ignored'),
                   blocked_run.get('final_plan_status'))))
        finally:
            blocked_rig.close()

        # P/Q 负例：终点有解但沿途被障碍挡住 → path_interference（不是 endpoint_unreachable）
        base_scene = json.load(open(SCENE, encoding='utf-8'))
        clear_scene = _temp_scene(workdir, base_scene, 'scene_local_clear.json',
                                  robot_pos=[0.26, 0.0, 0.0])
        barrier_scene = _temp_scene(workdir, base_scene, 'scene_local_barrier.json',
                                    robot_pos=[0.26, 0.0, 0.0],
                                    barrier=[0.40, 0.04, 0.22])
        clear_rig = Rig(clear_scene)
        try:
            clear_oracle = TwinCollisionOracle(clear_rig.twin, ignore=('block',))
            clear_plan = rc.plan_grasp([0.24, 0.055, 0.123],
                                       current_joints_deg=STOW_DEG,
                                       collision_check=clear_oracle)
        finally:
            clear_rig.close()
        barrier_rig = Rig(barrier_scene)
        try:
            barrier_oracle = TwinCollisionOracle(barrier_rig.twin, ignore=('block',))
            barrier_plan = rc.plan_grasp([0.24, 0.055, 0.123],
                                         current_joints_deg=STOW_DEG,
                                         collision_check=barrier_oracle)
        finally:
            barrier_rig.close()
        report['runs']['path_collision'] = {'clear_status': clear_plan['status'],
                                            'blocked_status': barrier_plan['status'],
                                            'blocked': barrier_plan.get('interference')}
        results.append(check(
            'Q4_endpoint_reachable_but_path_interference_rejected',
            clear_plan['status'] == 'reachable'
            and barrier_plan['status'] == 'path_interference'
            and barrier_plan['endpoint']['reachable'] is True
            and (barrier_plan.get('interference') or {}).get('status') == 'blocked'
            and (barrier_plan.get('interference') or {}).get('risk_segment') is not None,
            '无障碍=%s；加障碍=%s（终点可达=%s，风险段=%s）'
            % (clear_plan['status'], barrier_plan['status'],
               barrier_plan['endpoint']['reachable'],
               (barrier_plan.get('interference') or {}).get('risk_segment'))))

        # 证据不足/无站位/无碰撞模型：必须明确返回原因，不冒充可达
        two_d = {'status': '2d_only', 'reject_reason': 'near_field_rgb_only', 'point_3d': None}
        no_base = {'status': 'located_3d', 'observation_id': 'obs-x',
                   'evidence_frames': ['f'],
                   'point_3d': {'frame': 'astra_optical', 'xyz': [0, 0, 0.2]},
                   'base_frame_withheld_reason': 'extrinsics_unverified'}
        low_stance = rc.propose_stance([0.48, 0.055, -0.20])
        lateral_stance = rc.propose_stance([0.48, 0.20, 0.123])
        unverified = rc.plan_grasp([0.24, 0.055, 0.123], collision_check=None)
        records = [
            ('E1_2d_only_insufficient_evidence',
             rc.plan_from_observation(two_d)['status'] == 'insufficient_evidence'
             and rc.plan_from_observation(two_d)['reason'] == 'near_field_rgb_only'),
            ('E2_withheld_base_frame_insufficient_evidence',
             rc.plan_from_observation(no_base)['status'] == 'insufficient_evidence'
             and rc.plan_from_observation(no_base)['reason'] == 'extrinsics_unverified'),
            ('E3_no_feasible_stance_for_low_target',
             low_stance['status'] == 'no_feasible_stance'
             and low_stance['reason'] == 'nominal_stance_unreachable'),
            ('E4_lateral_offset_requires_lateral_motion',
             lateral_stance['status'] == 'requires_lateral_motion'),
            ('E5_missing_collision_model_not_claimed_reachable',
             unverified['status'] == 'path_unverified'
             and unverified['reason'] == 'no_collision_model'),
        ]
        for name, ok in records:
            results.append(check(name, ok, 'status/reason 符合约定'))

        report['checks'] = results
        passed = sum(1 for item in results if item['ok'])
        failed = [item['name'] for item in results if not item['ok']]
        report['summary'] = {'passed': passed, 'total': len(results),
                             'failed': failed, 'missing': missing,
                             'elapsed_s': round(time.time() - started, 2)}
        os.makedirs(os.path.dirname(REPORT), exist_ok=True)
        with open(REPORT, 'w', encoding='utf-8') as handle:
            json.dump(report, handle, ensure_ascii=False, indent=2)
        print('\nSOFTWARE %d/%d | 车载停靠能力未验收' % (passed, len(results)))
        print('report: %s' % REPORT)
        if missing:
            print('MISSING: ' + '; '.join(missing))
        if failed:
            print('FAILED: ' + ', '.join(failed))
        return 0 if not failed else 1
    finally:
        shutil.rmtree(workdir, ignore_errors=True)


if __name__ == '__main__':
    from verify_fpv import preflight
    self_test = preflight(SCENE)
    raise SystemExit(main() or (0 if self_test else 2))
