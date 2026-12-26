"""uni-robot-agent 适配层：桌面臂 + Astra，接成标准 EnvironmentBackend。

与上一版的区别（也是这次的核心）：不再自己算 FK/IK 冒充环境。
  * 状态来自**臂的遥测**（UDP joint_state），与真机同一份字段；
  * 命令走**固件的紧凑 JSON**（enable / joint_goal / stop），100 ms 续发；
  * 相机来自**真实渲染的 RGB-D**（孪生）或真机 Astra（同一结构）。

所以把 host 从 127.0.0.1 改成真机 IP、把相机源换成 tools/astra，同一套 agent
代码就能落到实物上——这才叫孪生，而不是另写一个 demo。

框架接管的仍然是：资源队列、回执、replan、工具层、快照、episode 生命周期。
本文件只做 native backend 的适配。
"""
from __future__ import annotations

import importlib.util
import math
import os
import sys
import time

import numpy as np

# 框架只用**已安装**的那一份（site-packages 里的 uni_robot_agent 0.2.0）。
# 早先这里把 rua-sim/pkg（一份完整复制）插到 sys.path[0]，两份同源副本会静默漂移，
# 已经去掉；若框架需要改动，就改安装的那一份并记录版本。

from uni_robot_agent.services.environment.contracts import (  # noqa: E402
    ArmControlCapabilities, ArmDescription, ArmState, CameraDescription,
    EnvironmentDescription, EnvironmentState, JointCommand, JointTarget,
    NativeCommand, Pose, PoseCommand, StepReceipt,
)
from uni_robot_agent.services.environment.snapshots import (  # noqa: E402
    CameraFrame, CapturedObservation,
)

from arm_link import ArmLink            # noqa: E402
from camera import TwinCamera           # noqa: E402
from chassis_link import ChassisLink    # noqa: E402

# 同目录的解析 IK：它从 junction 的正式 URDF 读限位与几何，是唯一来源。
_IK_PATH = os.path.join(os.path.dirname(__file__), 'ik_solver.py')
_spec = importlib.util.spec_from_file_location('esp_ik', _IK_PATH)
ik = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(ik)

ARM = 'arm'
CAM = 'astra'  # 2026-12-12 修正：改用车载相机，不再用外部上帝视角Fixture冒充机器人视角
JOINT_NAMES = ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6']
# 末端可达包络（m）：由当前 URDF 真实限位与 J1 mimic −0.75 扫 FK 得到（61 点/轴网格），
# 不是调试取样块。超出即无解。
REACH = dict(x=(-0.235, 0.265), y=(-0.246, 0.243), z=(0.016, 0.408))


def _round(value, digits=4):
    return None if value is None else round(float(value), digits)


def _outcome(arrived, before_rad, goal_rad, after_deg):
    """把「到位/没到位」翻成环境契约的 none|partial|unknown|None。

    环境层的 StepReceipt.execution_outcome 只描述「被拒绝或被打断的一步到底做了什么」，
    到位就是 None（除了接受之外没有额外要说的事）。这里不用 ARX 旧 body 契约的 completed。
    """
    if arrived:
        return None
    if after_deg is None:
        return 'unknown'          # 遥测断了，无法断言执行到哪
    before = np.degrees(np.asarray(before_rad, dtype=float))
    goal = np.degrees(np.asarray(goal_rad, dtype=float))
    command = goal - before
    active = np.abs(command) > 0.05
    if not active.any():
        return 'none'             # 本来就该原地不动，也真的没动
    progress = np.abs(after_deg - before)[active] / np.abs(command[active])
    return 'partial' if float(np.max(progress)) > 0.02 else 'none'


def _quat_to_matrix(q):
    w, x, y, z = [float(v) for v in q]
    norm = math.sqrt(w * w + x * x + y * y + z * z)
    if norm == 0.0:
        raise ValueError('四元数为零')
    w, x, y, z = w / norm, x / norm, y / norm, z / norm
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def _matrix_to_quat(rotation):
    """3x3 旋转矩阵 -> wxyz。用 Shepperd 分支法，避免近 180° 时的数值问题。"""
    trace = float(rotation[0, 0] + rotation[1, 1] + rotation[2, 2])
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        w = 0.25 * s
        x = (rotation[2, 1] - rotation[1, 2]) / s
        y = (rotation[0, 2] - rotation[2, 0]) / s
        z = (rotation[1, 0] - rotation[0, 1]) / s
    elif rotation[0, 0] > rotation[1, 1] and rotation[0, 0] > rotation[2, 2]:
        s = math.sqrt(1.0 + rotation[0, 0] - rotation[1, 1] - rotation[2, 2]) * 2.0
        w = (rotation[2, 1] - rotation[1, 2]) / s
        x = 0.25 * s
        y = (rotation[0, 1] + rotation[1, 0]) / s
        z = (rotation[0, 2] + rotation[2, 0]) / s
    elif rotation[1, 1] > rotation[2, 2]:
        s = math.sqrt(1.0 + rotation[1, 1] - rotation[0, 0] - rotation[2, 2]) * 2.0
        w = (rotation[0, 2] - rotation[2, 0]) / s
        x = (rotation[0, 1] + rotation[1, 0]) / s
        y = 0.25 * s
        z = (rotation[1, 2] + rotation[2, 1]) / s
    else:
        s = math.sqrt(1.0 + rotation[2, 2] - rotation[0, 0] - rotation[1, 1]) * 2.0
        w = (rotation[1, 0] - rotation[0, 1]) / s
        x = (rotation[0, 2] + rotation[2, 0]) / s
        y = (rotation[1, 2] + rotation[2, 1]) / s
        z = 0.25 * s
    quat = np.array([w, x, y, z])
    return (quat / np.linalg.norm(quat)).tolist()


def _ry(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def _tool_frame(joints_rad):
    """夹爪末端（grasp site）在基座系的位姿，来自 URDF 正解，不是手写常数。"""
    frames = ik.fk({name: float(value) for name, value in zip(JOINT_NAMES, joints_rad)})
    return frames[ik.TOOL]


def _roll_from_target(position, quaternion):
    """把目标姿态换算成 J4 滚转，并给出**做不到的部分**。

    这台臂只有 4 个自由度：J1–J3 定位置，J4 绕臂轴滚转。位置一确定，工具系朝向
    就只剩绕轴一个角度可选，实测复合关系是 ``R(roll) = R0 @ Ry(roll)``。所以
    「平移但保持朝向」在本臂上做不到——位置变了，朝向必然跟着变。

    因此这里不假装能对齐：取最接近的 roll，把残余夹角如实返回，交给框架的
    ``orientation_tolerance_rad`` 去判到位没到位。不静默、也不拒绝到发不出指令。
    """
    try:
        zero = ik.solve_pose([float(v) for v in position], roll=0.0)
    except ValueError:
        # 位置本身无 IK 解：朝向无从对齐，由 step_pose 返回「终点无解 + 最近可达解」。
        return 0.0, math.pi
    base = _tool_frame([zero['joint_%d' % i] for i in range(1, 7)])[0]
    relative = base.T @ _quat_to_matrix(quaternion)
    # 最大化 trace(Ry(a)ᵀ·Q) 的最优 a：对 [c,-s] 做最小二乘，等价于下面的 atan2。
    roll = math.atan2(relative[0, 2] - relative[2, 0], relative[0, 0] + relative[2, 2])
    residual = _ry(roll).T @ relative
    angle = math.acos(max(-1.0, min(1.0, (float(np.trace(residual)) - 1.0) / 2.0)))
    if abs(roll) > math.pi / 2 + 1e-6:
        roll = math.copysign(math.pi / 2, roll)
    return roll, angle


class EspBackend:
    """真实 USB/UDP 臂 + 相机的 native 适配。"""

    def __init__(self, arm_host='127.0.0.1', arm_port=8888, camera_url='http://127.0.0.1:8899',
                 camera=CAM, task='把红色积木放到蓝色积木旁', episode_id='esp-twin',
                 speed_scale=1.0, depth_enabled=True,
                 chassis_host=None, chassis_port=4210):
        self.link = ArmLink(arm_host, arm_port, speed_scale=speed_scale)
        self.camera_source = TwinCamera(camera_url, camera)
        self.depth_enabled = bool(depth_enabled)
        # 底盘可选、默认关闭（chassis_host=None）：不传就和改动前逐字节一样的行为，
        # 不影响任何既有只用手臂的场景/回归。传了才建立 ChassisLink，同一套 AUT1
        # 协议孪生/真机通用（host 127.0.0.1 → 孪生，真机履带车 IP → 真机）。
        self.chassis = ChassisLink(chassis_host, chassis_port) if chassis_host else None
        self.episode_id = episode_id
        self.task = task
        self.state_version = 0
        self.native_steps = 0
        self.ended = False
        self.finish_info = None
        self.capture_count = 0
        self.enabled = self.link.enable()
        if not self.enabled:
            raise RuntimeError('臂没有响应 enable（%s:%d）' % (arm_host, arm_port))

        self.description = EnvironmentDescription(
            arms=[ArmDescription(
                name=ARM, control_frame='grasp_site',
                grasp_site_description='夹爪前端抓取点；单位米。位置由 J1–J3 决定，姿态只剩 J4 绕臂轴滚转，'
                                       '所以「平移保持朝向」物理上做不到：目标朝向按最接近的滚转执行，'
                                       '残余夹角写在回执的 orientation_residual_deg 里',
                rotation_radius_m=0.0,
                joint_names=['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5_slave', 'joint_6'],
                control=ArmControlCapabilities(
                    commands=['joints', 'pose'], pose_solver='native',
                    rotation='fixed', rotation_reference='measured', gripper='fixed'),
            )],
            cameras=[CameraDescription(name=camera, role='scene', has_depth=self.depth_enabled,
                                       has_calibration=True)],
            control_frequency_hz=1.0 / 0.033,
            max_episode_steps=200,
            metadata={'arm': 'esp-4dof', 'ik': 'analytic', 'zero_pose': '大臂竖直朝上',
                      'backend': 'udp-firmware-protocol', 'twin': True,
                      'calibration_mode': 'twin_render',
                      'depth_enabled': self.depth_enabled},
        )

    # ---- 状态 ----
    def _joints_rad(self):
        telemetry = self.link.telemetry()
        if telemetry is None:
            raise RuntimeError('还没有收到臂的遥测')
        return np.radians(np.array(telemetry['current_deg'], dtype=float))

    def _pose(self, joints_rad):
        """末端位姿报 URDF 正解的真实值。

        早先这里恒报单位四元数（假装「朝向由位置唯一决定」），这是假的：
        J4 一直在转，工具系朝向跟着变。框架的 rotation_reference='measured'
        正是要求「把量到的朝向原样回传」，所以必须报真值。
        """
        rotation, position = _tool_frame(joints_rad)
        return Pose(position=tuple(float(v) for v in position),
                    quaternion=tuple(_matrix_to_quat(rotation)))

    def read_state(self):
        joints = self._joints_rad()
        # 夹爪没有开度反馈（PCA9685 只发脉冲），不编造归一化开度，按契约里的 fixed 处理。
        gripper = 0.5
        return EnvironmentState(
            arms={ARM: ArmState(control_pose=self._pose(joints), joints=[float(v) for v in joints],
                                gripper=max(0.0, min(1.0, gripper)),
                                gripper_command=max(0.0, min(1.0, gripper)),
                                metadata={'source': 'udp-telemetry'})},
            state_version=self.state_version, native_steps=self.native_steps, ended=self.ended)

    def episode_identity(self):
        return self.task, {'sim': True, 'integration': 'esp_robot', 'backend': 'udp-twin'}

    # ---- 校验：框架要求 handler 前先校验 ----
    def validate_commands(self, commands, mode):
        for command in commands:
            if isinstance(command, NativeCommand):
                # 关节序列工具走这里：values 是 6 个关节角（弧度），做与 joints 同一套限位校验。
                if len(command.values) != len(JOINT_NAMES):
                    raise ValueError('native 关节指令需要 6 个值，收到 %d 个' % len(command.values))
                for name, value in zip(JOINT_NAMES, command.values):
                    low, high = ik.JOINTS[name]['limit']
                    if not (low - 1e-6 <= float(value) <= high + 1e-6):
                        raise ValueError('关节 %s=%.3f 超出限位 [%.3f, %.3f]'
                                         % (name, float(value), low, high))
                continue
            for arm_name, target in command.arms.items():
                if arm_name != ARM:
                    raise ValueError('未知机械臂 %s' % arm_name)
                if hasattr(target, 'pose'):
                    _roll_from_target(target.pose.position, target.pose.quaternion)
                    for index, (axis, (low, high)) in enumerate(REACH.items()):
                        value = float(target.pose.position[index])
                        if not (low <= value <= high):
                            raise ValueError('%s=%.3f 超出臂可达范围 [%s, %s]' % (axis, value, low, high))
                elif hasattr(target, 'joints'):
                    for name, value in zip(JOINT_NAMES, target.joints):
                        low, high = ik.JOINTS[name]['limit']
                        if not (low - 1e-6 <= value <= high + 1e-6):
                            raise ValueError('关节 %s=%.3f 超出限位 [%.3f, %.3f]'
                                             % (name, value, low, high))
                else:
                    raise ValueError('未知目标类型 %s' % type(target).__name__)

    # ---- 单步执行：下发固件指令，等到位，回执如实 ----
    def _ensure_enabled(self):
        """场景复位会重建 plant 并清掉使能；真机重新上电同理。每步前确认一次（幂等）。"""
        state = self.link.telemetry()
        if state and state.get('output_enabled'):
            return
        self.enabled = self.link.enable()

    def _unreachable_diagnostics(self, target):
        """终点无解回执：返回限位内最近可达解与偏差，明确不下发（不静默截断）。"""
        position = [float(v) for v in target.pose.position]
        try:
            roll, _ = _roll_from_target(position, target.pose.quaternion)
        except Exception:
            roll = 0.0
        current = self._joints_rad()
        current_map = {'joint_%d' % (index + 1): float(value)
                       for index, value in enumerate(current)}
        report = ik.solve_pose_report(position, roll=roll, current=current_map)
        nearest = report['joints']
        return {
            'reason': 'pose_unreachable_within_joint_limits',
            'ik_status': 'unreachable',
            'solver': 'urdf_analytic_ik_with_nearest_grid',
            'target_xyz_m': report['requested_xyz'],
            'nearest_joints_rad': {name: float(nearest[name])
                                   for name in ('joint_1', 'joint_2', 'joint_3',
                                                'joint_4', 'joint_5', 'joint_6')},
            'nearest_tool_xyz_m': report['nearest_xyz'],
            'nearest_deviation_m': report['deviation_m'],
            'nearest_deviation_xyz_m': report['deviation_xyz_m'],
            'sent': False,
        }

    def step_pose(self, command):
        target = command.arms.get(ARM)
        pose_target = target if target is not None and hasattr(target, 'pose') else None
        try:
            self.validate_commands([command], 'parallel')
        except Exception as error:
            diagnostics = {'reason': str(error)}
            if pose_target is not None:
                try:
                    diagnostics.update(self._unreachable_diagnostics(pose_target))
                except Exception as detail:
                    diagnostics['nearest_error'] = str(detail)
            return StepReceipt(accepted=False, state=self.read_state(),
                               diagnostics=diagnostics,
                               execution_outcome='none', stop_confirmed=True)
        try:
            residual_deg = None
            if pose_target is not None:
                position = pose_target.pose.position
                roll, residual = _roll_from_target(position, pose_target.pose.quaternion)
                residual_deg = math.degrees(residual)
                current = {name: float(value) for name, value in zip(
                    ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6'],
                    self._joints_rad())}
                report = ik.solve_pose_report(
                    [float(position[0]), float(position[1]), float(position[2])],
                    roll=roll, current=current)
                if not report['reached']:
                    diagnostics = self._unreachable_diagnostics(pose_target)
                    diagnostics['commands_sent'] = self.link.commands_sent
                    return StepReceipt(accepted=False, state=self.read_state(),
                                       diagnostics=diagnostics,
                                       execution_outcome='none', stop_confirmed=True)
                solution = report['joints']
                goal = [solution['joint_%d' % i] for i in range(1, 7)]
            else:
                goal = [float(v) for v in target.joints]
            self._ensure_enabled()
            before = np.array(self._joints_rad())
            arrived, elapsed = self.link.move_to(goal)
            telemetry = self.link.telemetry()
            after = np.array(telemetry['current_deg'], dtype=float) if telemetry else None
            outcome = _outcome(arrived, before, goal, after)
            self.state_version += 1
            self.native_steps += 1
            return StepReceipt(accepted=True, state=self.read_state(),
                               execution_outcome=outcome,
                               stop_confirmed=arrived or self._stationary(),
                               diagnostics={'elapsed_s': round(elapsed, 2),
                                            'arrived': arrived,
                                            # 本臂不能独立摆姿态：这是「目标朝向做不到的那部分」，
                                            # 由框架的 orientation_tolerance_rad 判定是否接受。
                                            'orientation_residual_deg': _round(residual_deg, 3),
                                            'commands_sent': self.link.commands_sent,
                                            'telemetry_age_s': _round(self.link.telemetry_age_s()),
                                            'firmware_rejected_goals': (telemetry or {}).get('rejected_goals', 0)})
        except Exception as error:
            return StepReceipt(accepted=False, state=self.read_state(),
                               diagnostics={'reason': str(error)},
                               execution_outcome='none', stop_confirmed=True)

    def _stationary(self):
        """停下之后确认固件里没有在跑的计划（stop 把目标改成了当前位置）。"""
        for _ in range(10):
            state = self.link.telemetry()
            age = self.link.telemetry_age_s()
            if state and age is not None and age < 0.3 and state.get('plan_steps_left', 1) == 0:
                return True
            time.sleep(0.02)
        return False

    def step_joints(self, command):
        return self.step_pose(command)

    def step_native(self, command):
        """执行一个 native 命令。按 ``values`` 长度分流（框架的 NativeCommand

        没有可用的子类型字段，这是适配层自己的分流约定，不是框架协议）：
        3 个值 = [left,right,duration_s] 底盘开环驱动；6 个值 = 手臂关节弧度
        （关节序列工具把抓取轨迹拆成一串这样的步，和 step_pose 的 joints
        分支共用同一套固件协议、到位判据与回执，不另开通道）。
        """
        if len(command.values) == 3:
            return self._step_chassis(command)
        try:
            self.validate_commands([command], 'parallel')
        except Exception as error:
            return StepReceipt(accepted=False, state=self.read_state(),
                               diagnostics={'reason': str(error)},
                               execution_outcome='none', stop_confirmed=True)
        goal = [float(v) for v in command.values]
        self._ensure_enabled()
        before = np.array(self._joints_rad())
        arrived, elapsed = self.link.move_to(goal)
        telemetry = self.link.telemetry()
        after = np.array(telemetry['current_deg'], dtype=float) if telemetry else None
        outcome = _outcome(arrived, before, goal, after)
        self.state_version += 1
        self.native_steps += 1
        return StepReceipt(accepted=True, state=self.read_state(),
                           execution_outcome=outcome,
                           stop_confirmed=arrived or self._stationary(),
                           diagnostics={'elapsed_s': round(elapsed, 2), 'arrived': arrived,
                                        'commands_sent': self.link.commands_sent,
                                        'telemetry_age_s': _round(self.link.telemetry_age_s()),
                                        'firmware_rejected_goals': (telemetry or {}).get('rejected_goals', 0)})

    def _step_chassis(self, command):
        """执行一次底盘开环驱动：values=[left,right,duration_s]。

        刻意不声称到达了哪里——底盘没有里程计/定位反馈，不得把仿真真值偷递
        给策略冒充感知结果（FACTS.md「只读观测」纪律）。位置必须由策略在
        停车后用 look()/locate() 重新观测确认，和既有的 park_by_text 纪律一致。
        """
        if self.chassis is None:
            return StepReceipt(accepted=False, state=self.read_state(),
                               diagnostics={'reason': '底盘未启用（EspBackend 未传 chassis_host）'},
                               execution_outcome='none', stop_confirmed=True)
        try:
            left, right, duration_s = (float(v) for v in command.values)
        except (TypeError, ValueError) as error:
            return StepReceipt(accepted=False, state=self.read_state(),
                               diagnostics={'reason': 'values 必须是 [left,right,duration_s] 三个数: %s' % error},
                               execution_outcome='none', stop_confirmed=True)
        receipt = self.chassis.drive(left, right, duration_s)
        self.state_version += 1
        self.native_steps += 1
        return StepReceipt(accepted=True, state=self.read_state(),
                           execution_outcome='unknown',
                           stop_confirmed=True,
                           diagnostics={'elapsed_s': round(receipt['elapsed_s'], 2),
                                        'packets_sent': receipt['packets_sent'],
                                        'left': left, 'right': right,
                                        'note': '开环驱动，不代表到达某个位置，需配合 look/locate 重新定位'})
    def preview_joints(self, commands):
        return {'accepted': True, 'previews': [dict(c) for c in commands]}

    # ---- 观测 ----
    def capture(self, cameras=None, *, high_resolution=False):
        self.capture_count += 1
        frame = self.camera_source.capture(include_depth=self.depth_enabled)
        name = (cameras or [CAM])[0]
        # 采集时刻必须来自相机帧本身（不能用 capture_count 之类计数器或到达时刻）；
        # 相机源未声明时基时按墙钟时间戳处理（_capture_latency 在到达瞬间比较一次）。
        captured_at = frame.get('captured_at')
        if captured_at is None:
            raise RuntimeError('相机帧缺少采集时刻 captured_at，拒绝发布无时间长度的快照')
        captured_at = float(captured_at)
        capture_clock = frame.get('capture_clock', 'host_wall_clock')
        camera_frame = CameraFrame(
            rgb=frame['rgb'], depth_m=frame['depth_m'], intrinsic_K=frame['intrinsic_K'],
            T_world_from_optical=frame['T_world_from_optical'],
            calibration={'id': frame['calibration_id'], 'source': 'twin-render',
                         'source_kind': 'twin',
                         'mode': 'twin_render', 'extrinsics_status': 'simulation_assumed',
                         'extrinsics_id': 'twin_scene_mount_assumed',
                         'capture_clock': capture_clock,
                         'T_base_from_optical': (None if frame.get('T_base_from_optical') is None
                                                 else frame['T_base_from_optical'].tolist())}).freeze()
        return CapturedObservation(episode_id=self.episode_id, state_version=self.state_version,
                                   captured_at=captured_at,
                                   state=self.read_state().model_dump(),
                                   cameras={name: camera_frame})

    def finish(self, reason, status=None):
        """结单。task_success 一律 None：这台机器没有真值校验器。

        「模型说完成了」和「任务真的完成了」是两件事。环境侧没有可用的
        成功判据（没有物体位姿真值、没有力/力矩传感），所以这里**不给结论**，
        由外部评估（人看快照、或将来接上的判据）决定。编一个 True 才是假的。
        """
        self.ended = True
        self.finish_info = dict(reason=reason, status=status)
        telemetry = self.link.telemetry() or {}
        return dict(task_success=None, reason=reason, status=status,
                    integration='esp_robot', verifier='none',
                    native_steps=self.native_steps, state_version=self.state_version,
                    final_joints_deg=[round(float(v), 3) for v in telemetry.get('current_deg', [])],
                    firmware_rejected_goals=telemetry.get('rejected_goals', 0))

    def close(self):
        self.ended = True
        self.link.close()
