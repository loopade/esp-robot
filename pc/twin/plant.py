"""臂固件语义克隆：把 arm/src/arm.rs 的 SharedArmState / MotionPlan 逐条搬过来。

为什么不是「近似」：这一层是孪生与真机的共同分母。真机上的角度序列由这份逻辑
决定（30 Hz、余弦缓动、step/velocity 双限制、400 ms 目标超时、未使能拒收），
孪生必须给出同一条序列，否则「仿真里跑通」不代表「真机上跑通」。

单位：对外是弧度（协议如此），内部是度（与固件一致）。所有时间用调用方传入的
单调时钟毫秒数，方便验收脚本用虚拟时间复现整条轨迹。
"""
from __future__ import annotations

JOINT_COUNT = 6
CONTROL_PERIOD_S = 1.0 / 30.0
BASE_MAX_STEP_DEG = 0.8
BASE_MAX_VELOCITY_DEG_S = 24.0
MIN_SPEED_SCALE = 0.1
MAX_SPEED_SCALE = 3.0
GOAL_TIMEOUT_MS = 400.0
AUTO_SAVE_IDLE_MS = 60000.0
AUTO_SAVE_EPSILON_DEG = 0.5

# 仿真侧限位按 URDF 机械真值收紧，不照搬固件默认（2026-12-12 主人拍板）。
# 固件 arm/src/arm.rs 的 ARM_CONFIG 是 [-90,-90,...,0]…[90,...,28]，比 URDF 宽松：
#   J2 固件 -90 / URDF -45；J5 固件 +90 / URDF +15；J6 固件 0…+28 / URDF -28…0（符号相反）。
# 固件允许下发 URDF 认为越限的姿态；孪生若照抄会把真机到不了的动作判成成功。
# J6 的符号冲突尚无实物结论，暂锁 0°（既不按固件 +28 也不按 URDF -28），待实测后解锁。
# 出处：机械臂.xacro 的 <limit>；arm/src/arm.rs ARM_CONFIG；GOOSE_ARCHITECTURE.md 待实测项。
DEFAULT_MIN_DEG = [-90.0, -45.0, -90.0, -90.0, -90.0, 0.0]
DEFAULT_MAX_DEG = [90.0, 90.0, 90.0, 90.0, 15.0, 0.0]
HOME_DEG = [0.0] * JOINT_COUNT

# 固件只下发 6 个主关节；从动轴的倍率来自 URDF <mimic>，由 Twin 从
# builder.robot['joints'] 读出后传入（单一来源，不在本文件写死传动比）。
# joint_1_slave 才是真正带动整条臂的轴（齿轮反向），夹爪从动齿轮同样反向。


def clamp(value, low, high):
    return max(low, min(high, value))


class MotionPlan:
    """与固件同一条轨迹生成：余弦缓动 + 每周期最大步长 + 最大角速度。"""

    __slots__ = ('start_deg', 'goal_deg', 'step_index', 'steps_total')

    def __init__(self, start_deg, goal_deg, speed_scale):
        self.start_deg, self.goal_deg = list(start_deg), list(goal_deg)
        self.step_index, self.steps_total = 0, 0
        max_travel = max(abs(g - s) for s, g in zip(start_deg, goal_deg))
        if max_travel <= 1e-6:
            return
        max_step_deg = max(BASE_MAX_STEP_DEG * speed_scale, 1e-6)
        max_velocity_deg_s = max(BASE_MAX_VELOCITY_DEG_S * speed_scale, 1e-6)
        step_limited = max(-(-max_travel // max_step_deg), 1.0)          # ceil
        duration_s = max(max_travel / max_velocity_deg_s, CONTROL_PERIOD_S)
        velocity_limited = max(-(-duration_s // CONTROL_PERIOD_S), 1.0)  # ceil
        self.steps_total = int(max(step_limited, velocity_limited))

    def next(self):
        if self.steps_total == 0 or self.step_index >= self.steps_total:
            return None
        self.step_index += 1
        import math
        ratio = self.step_index / self.steps_total
        eased = 0.5 - 0.5 * math.cos(math.pi * ratio)
        return [s + (g - s) * eased for s, g in zip(self.start_deg, self.goal_deg)]

    def complete(self):
        return self.steps_total == 0 or self.step_index >= self.steps_total


class ArmPlant:
    """固件的可观测状态 + 运动推进。不含 IO，不含 NVS。"""

    def __init__(self, startup_deg=None, calibrated=False, min_deg=None, max_deg=None, now_ms=0.0,
                 mimic=None):
        self.current_deg = list(startup_deg or HOME_DEG)
        self.target_deg = list(self.current_deg)
        self.startup_deg = list(self.current_deg)
        self.calibrated = calibrated
        self.min_deg = list(min_deg or DEFAULT_MIN_DEG)
        self.max_deg = list(max_deg or DEFAULT_MAX_DEG)
        self.speed_scale = 1.0
        self.command_seq = 0
        self.plan = None
        self.enabled = False
        self.holding = False
        self.rejected_goals = 0
        self.max_cycle_ms = 0
        self.last_goal_ms = None
        self.last_motion_ms = now_ms
        self.auto_save_armed = False
        # {从动关节: (主动关节, multiplier, offset)}，来自 URDF <mimic>。
        self.mimic = dict(mimic or {})

    # ---- 命令 ----
    def enable(self):
        if self.enabled:
            return False
        self.enabled = True
        self.holding = False
        return True

    def hold(self):
        cancelled = self.plan is not None
        self.plan = None
        self.target_deg = list(self.current_deg)
        if cancelled:
            self.holding = True
        return cancelled

    def release(self):
        cancelled = self.hold()
        self.enabled = False
        self.holding = False
        return cancelled

    def mirror_to(self, positions_deg, min_deg=None, max_deg=None):
        """镜像真机上报的姿态：直接采用，不夹限位、不走运动规划。

        只给「孪生当显示器」用（server.py --mirror-from）。不能走 apply_goal：
        真机限位与仿真 URDF 限位不是一回事（真机 J1 只有 ±20°、J2 下限 −90°，
        URDF 是 ±90° / −45°），按仿真限位夹一次，真机在范围内的姿态会被显示成
        另一个姿态——这正是「孪生状态对不上」的一种。
        """
        self.current_deg = [float(v) for v in positions_deg]
        self.target_deg = list(self.current_deg)
        self.plan = None
        self.last_goal_ms = None
        self.holding = False
        if min_deg is not None and max_deg is not None:
            self.min_deg = [float(v) for v in min_deg]
            self.max_deg = [float(v) for v in max_deg]

    def apply_goal(self, positions_deg, speed_scale=None):
        """未使能时拒收并计数；与固件一样，重复目标不重启轨迹。"""
        if not self.enabled:
            self.rejected_goals += 1
            return False
        previous_scale = self.speed_scale
        if speed_scale is not None:
            self.speed_scale = clamp(speed_scale, MIN_SPEED_SCALE, MAX_SPEED_SCALE)
        target = [clamp(v, lo, hi) for v, lo, hi in zip(positions_deg, self.min_deg, self.max_deg)]
        if target == self.target_deg:
            if self.speed_scale != previous_scale and self.plan is not None:
                self.plan = MotionPlan(self.current_deg, target, self.speed_scale)
            return True
        self.target_deg = target
        self.command_seq += 1
        self.holding = False
        plan = MotionPlan(self.current_deg, target, self.speed_scale)
        if plan.steps_total == 0:
            self.current_deg = list(target)
            self.plan = None
        else:
            self.plan = plan
        return True

    def set_speed_scale(self, value):
        self.speed_scale = clamp(value, MIN_SPEED_SCALE, MAX_SPEED_SCALE)
        if self.plan is not None:
            self.plan = MotionPlan(self.current_deg, self.target_deg, self.speed_scale)

    def set_limits(self, min_deg, max_deg):
        self.min_deg, self.max_deg = list(min_deg), list(max_deg)
        self.startup_deg = [clamp(v, a, b) for v, a, b in zip(self.startup_deg, self.min_deg, self.max_deg)]
        self.target_deg = [clamp(v, a, b) for v, a, b in zip(self.target_deg, self.min_deg, self.max_deg)]
        self.current_deg = [clamp(v, a, b) for v, a, b in zip(self.current_deg, self.min_deg, self.max_deg)]
        self.plan = MotionPlan(self.current_deg, self.target_deg, self.speed_scale)

    # ---- 控制周期 ----
    def tick(self, now_ms, goal_received=False):
        """跑一个 33 ms 周期：超时收敛 → 推进轨迹 → 自动记忆。返回是否发生过位移。"""
        if goal_received:
            self.last_goal_ms = now_ms
            self.auto_save_armed = True
        if self.last_goal_ms is not None and now_ms - self.last_goal_ms >= GOAL_TIMEOUT_MS:
            self.last_goal_ms = None
            self.hold()
        moved = self._step()
        if moved:
            self.last_motion_ms = now_ms
        if (self.auto_save_armed and self.enabled and self.plan is None
                and now_ms - self.last_motion_ms >= AUTO_SAVE_IDLE_MS):
            self.auto_save_armed = False
            if (not self.calibrated
                    or any(abs(a - b) > AUTO_SAVE_EPSILON_DEG
                           for a, b in zip(self.current_deg, self.startup_deg))):
                self.startup_deg = list(self.current_deg)
                self.calibrated = True
        return moved

    def _step(self):
        if self.plan is None:
            return False
        nxt = self.plan.next()
        if nxt is not None:
            self.current_deg = nxt
        if self.plan.complete():
            self.current_deg = list(self.target_deg)
            self.plan = None
        return True

    def note_cycle(self, elapsed_ms):
        self.max_cycle_ms = max(self.max_cycle_ms, int(elapsed_ms))

    # ---- 遥测：字段与 arm/src/protocol.rs 一一对应 ----
    def joint_positions(self):
        """展开到 URDF 关节（含从动轴），弧度。孪生渲染与相机用它。"""
        out = {'joint_%d' % (i + 1): v for i, v in enumerate(self.current_deg)}
        for slave, (master, multiplier, offset) in self.mimic.items():
            out[slave] = multiplier * out[master] + offset
        return out

    def telemetry(self):
        return {
            'type': 'joint_state',
            'seq': self.command_seq,
            'current_deg': self.current_deg,
            'target_deg': self.target_deg,
            'speed_scale': self.speed_scale,
            'startup_calibrated': self.calibrated,
            'startup_deg': self.startup_deg,
            'min_angle_deg': self.min_deg,
            'max_angle_deg': self.max_deg,
            'output_enabled': self.enabled,
            'holding': self.holding,
            'plan_steps_left': 0 if self.plan is None else max(self.plan.steps_total - self.plan.step_index, 0),
            'rejected_goals': self.rejected_goals,
            'max_cycle_ms': self.max_cycle_ms,
        }
