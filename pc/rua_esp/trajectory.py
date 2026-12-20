"""抓取轨迹几何：中转 → 接近 → 闭合 → 抬升，以及「夹持点 → 关节角」的换算。

纯运动学：只依赖 numpy 与 ik_solver，不碰 MuJoCo、不碰孪生、不驱动任何东西。
策略层（``policies/grasp.py``）与将来的诊断脚本共用这一份，避免「探针里跑通了、
策略里另抄一份常量」的漂移——上一版就是策略直接 import 探针脚本 ``grasp_flake``，
把仿真依赖和诊断输出一起拖进了执行路径。

标定出处：2026-12-12 ~ 12-13 的抓取实验（NO_WELD 纯摩擦，抬升 58 mm @ 硬块，
232 mm @ 桌面立块）。常量与当时一致，行为不变。

本臂的几何限制（不是 bug）：
  * 夹爪向下接近时，末端可达壳在 z<0.265 m 处几乎没有竖直连通，所以抓取点必须
    靠「先竖直中转、再下摆」的路径到达，不能一条直线插到底；
  * 夹持点在颚片之间，比 IK 收的工具原点沿工具 Y 深 PINCH_DEPTH，两者必须迭代换算。
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

import ik_solver as ik

ORDER = ['joint_%d' % i for i in range(1, 7)]

ROLL_DEG = 90.0                    # J4 滚转：夹爪两颚跨在物体两侧所需的角度
PINCH_DEPTH = 0.050                # 夹持点沿工具 Y 的插入深度（颚片外沿张口 50 mm）
TIP_OFFSET_Z = 0.0065              # 夹持点相对工具原点的 Z 偏移
JAW_PRE = -74.0                    # 接近张口：收到物体宽度附近，否则 36 mm 空程会把块扫飞
JAW_CLOSE_MAX = -90.0              # 闭合极限（机械限位内留 2°）
JAW_EXTRA = 8.0                    # 建立接触后再压的角度（补偿纯摩擦的夹持力）
JAW_HOLD = -82.0                   # 闭合保持角：首次接触约 −74°，再压 8° 停在 −82°

# 已验证标称抓取几何（2026-12-13 标定）：
#   * 夹持点 XY = 物体中心 XY `[0.240, 0.060]`，Z 由抓取高度给出；
#   * 预抓点高度固定 `0.300`（不随抓取高度下移）。若把预抓点随观测 Z 用旧
#     的 +0.170 m 偏移一起压低，在当前 IK 下预抓点 z 落在 0.08~0.20 m 不可达
#     带（如抓取 z=0.040 → 0.210 m）会无解；`trajectory.build` 与
#     `reachability.plan_grasp` 共用这一组几何，避免两处各算一套。
NOMINAL_GRASP_XY_M = (0.240, 0.060)
PRE_GRASP_M = np.array([0.195, 0.049, 0.300])

# 抬升位移（相对抓取点）：边收臂边抬，竖直硬抬会超出可达壳。
# 出处 2026-12-13 标定：grasp [0.240,0.060,0.130] → [0.225,0.056,0.335]。
LIFT_DELTA = np.array([-0.015, -0.004, 0.205])

# 迭代种子姿态：远端用当前 R 换算时会把夹持点当工具原点、超出工作空间，
# 所以固定一个「竖直中转后下摆」的种子。
SEED = {'joint_1': 75.0, 'joint_2': 35.0, 'joint_3': 42.0, 'joint_4': 90.0,
        'joint_5': JAW_PRE}

TRANSIT = {'joint_1': 75.0, 'joint_2': 0.0, 'joint_3': 0.0, 'joint_4': 90.0,
           'joint_5': JAW_PRE, 'joint_6': 0.0}


@dataclass
class Trajectory:
    """一条抓取轨迹的全部几何。点位单位米、角度单位度。"""
    grasp: np.ndarray
    pre: np.ndarray
    lift_end: np.ndarray
    approach: list = field(default_factory=list)   # APPROACH[0]=pre … [-1]=grasp
    lift: list = field(default_factory=list)       # [grasp, … , lift_end]
    jaw_pre: float = JAW_PRE

    def deg_target(self, joints_deg, zeros=True):
        """{关节名: 度} → 6 个弧度。缺的关节按 0 补（或按 zero 指定）。"""
        full = {name: 0.0 for name in ORDER} if zeros else {}
        full.update(joints_deg)
        return [math.radians(full[name]) for name in ORDER]


def build(grasp_z_mm=130.0, shift_x_mm=0.0, lift_steps=4, jaw_pre=JAW_PRE, check=True):
    """按抓取高度与工位横移量生成轨迹。

    grasp_z_mm 取物体被抓部位的绝对高度（场景 z=0 = 台面）；
    shift_x_mm 是工位沿 -x 的平移量，GRASP/PRE/LIFT 必须跟着移，否则差几十毫米。

    抬升终点按**相对抓取点的位移**算，不写绝对高度。绝对高度会让抬升量随抓取
    高度变化——抓得越高抬得越少，抓在 0.29 m 时甚至抬不动。位移量取自
    2026-12-13 标定（grasp=[0.240,0.060,0.130] → end=[0.225,0.056,0.335]）。

    check=True 时逐点验 IK 可解：无解当场报出是哪个点、哪一步，而不是跑到一半
    才停下——「能生成轨迹」和「这条轨迹抓得到」是两件事。
    """
    gz = grasp_z_mm / 1000.0
    sx = shift_x_mm / 1000.0
    grasp = np.array([NOMINAL_GRASP_XY_M[0] + sx, NOMINAL_GRASP_XY_M[1], gz])
    # 预位固定在已验证高度（不随抓取高度下移）；x/y 随工位平移。
    pre = np.array([PRE_GRASP_M[0] + sx, PRE_GRASP_M[1], PRE_GRASP_M[2]])
    approach = [grasp + (pre - grasp) * (1 - i / 8.0) for i in range(9)]
    lift_end = grasp + LIFT_DELTA
    steps = max(1, int(lift_steps))
    lift = [grasp] + [grasp + (LIFT_DELTA) * (i / steps) for i in range(1, steps + 1)]
    trajectory = Trajectory(grasp=grasp, pre=pre, lift_end=lift_end,
                            approach=approach, lift=lift, jaw_pre=float(jaw_pre))
    if check:
        _require_reachable(trajectory)
    return trajectory


def _require_reachable(trajectory):
    """逐点验 IK。任一不可解就抛，把「哪一段、哪个点、什么坐标」说清楚。"""
    for name, points, jaw in (('接近', trajectory.approach, trajectory.jaw_pre),
                              ('抬升', trajectory.lift[1:], JAW_HOLD)):
        for index, point in enumerate(points):
            try:
                tool_point(point, jaw)
            except ValueError as error:
                raise ValueError(
                    '抓取轨迹的「%s」第 %d 点 %s 不可达（%s）。'
                    '抓取高度 %.0f mm 超出本臂可达壳，请调 GRASP_Z_MM。'
                    % (name, index, np.round(point, 4).tolist(), error,
                       trajectory.grasp[2] * 1000)) from None


def tool_point(pinch, jaw_deg, roll_deg=ROLL_DEG, seed=None, iterations=8, tol=1e-4,
               fail_tol=5e-4):
    """夹持点 + 张口 → 6 个关节角的**度**数值。

    IK 收的是工具原点（比夹持点近 PINCH_DEPTH），两者互相依赖，所以固定种子姿态
    迭代到夹持点收敛。固定种子给出的初始偏移方向可能把工具原点一次推出可达壳
    （例如贴着壳边界的抬升终点），此时改用限位内最近解继续迭代，而不是直接放弃。
    迭代结束残余超过 ``fail_tol`` 即抛 ``ValueError``，不把未收敛解冒充可达。
    """
    seedq = dict(seed or SEED)
    seedq['joint_5'] = float(jaw_deg)
    seedq = {k: math.radians(v) for k, v in seedq.items()}
    rotation, _ = ik.fk(seedq)[ik.TOOL]
    command = np.asarray(pinch, dtype=float) - PINCH_DEPTH * rotation[:, 1] - TIP_OFFSET_Z * rotation[:, 2]
    solution = None
    residual = float('inf')
    for _ in range(iterations):
        try:
            solution = ik.solve_pose(tuple(command), roll=math.radians(roll_deg),
                                     current={'joint_5': math.radians(jaw_deg)})
        except ValueError:
            solution = ik.solve_pose_report(
                tuple(command), roll=math.radians(roll_deg),
                current={'joint_5': math.radians(jaw_deg)})['joints']
        rotation, position = ik.fk(solution)[ik.TOOL]
        error = np.asarray(pinch, dtype=float) - (np.asarray(position)
                                                  + PINCH_DEPTH * rotation[:, 1]
                                                  + TIP_OFFSET_Z * rotation[:, 2])
        residual = float(np.linalg.norm(error))
        if residual < tol:
            break
        command = command + error
    if solution is None or residual > fail_tol:
        raise ValueError('夹持点不可达或迭代未收敛：残余 %.2f mm' % (residual * 1000))
    target = {name: float(np.degrees(solution[name])) for name in ORDER[:4]}
    target['joint_5'] = float(jaw_deg)
    target['joint_6'] = 0.0
    return target


def nearest_tool_point(pinch, jaw_deg, roll_deg=ROLL_DEG, seed=None, iterations=3):
    """夹持点目标的最接近可达解（夹持点在限位内无解时返回最近点与偏差）。

    可达时与 ``tool_point`` 同一结果；无解时不抛错，而是调用
    ``ik_solver.solve_pose_report`` 得到限位内最近可达关节解，并按夹持点
    偏差迭代少量次数，返回最近夹持点、关节角与偏差供上层拒绝或换站位。
    """
    from ik_solver import solve_pose_report
    pinch_target = np.asarray(pinch, dtype=float)
    if pinch_target.shape != (3,) or not np.isfinite(pinch_target).all():
        raise ValueError('夹持点必须为 3 个有限数')
    try:
        joints = tool_point(pinch_target, jaw_deg, roll_deg=roll_deg, seed=seed)
        rotation, position = ik.fk({name: math.radians(value)
                                    for name, value in joints.items()})[ik.TOOL]
        achieved = (np.asarray(position) + PINCH_DEPTH * rotation[:, 1]
                    + TIP_OFFSET_Z * rotation[:, 2])
        return {'joints_deg': joints, 'nearest_pinch_m': achieved.tolist(),
                'deviation_m': float(np.linalg.norm(pinch_target - achieved)),
                'deviation_xyz_m': (pinch_target - achieved).tolist(),
                'iterations': 0, 'ik_reached_tool_origin': True,
                'reached': True, 'reason': None,
                'requested_pinch_m': pinch_target.tolist()}
    except ValueError:
        pass
    seedq = dict(seed or SEED)
    seedq['joint_5'] = float(jaw_deg)
    seedq = {k: math.radians(v) for k, v in seedq.items()}
    rotation, _ = ik.fk(seedq)[ik.TOOL]
    command = pinch_target - PINCH_DEPTH * rotation[:, 1] - TIP_OFFSET_Z * rotation[:, 2]
    best = None
    for iteration in range(max(1, int(iterations))):
        report = solve_pose_report(tuple(float(v) for v in command),
                                   roll=math.radians(roll_deg),
                                   current={'joint_5': math.radians(jaw_deg)})
        solution = report['joints']
        rotation, position = ik.fk(solution)[ik.TOOL]
        achieved = (np.asarray(position) + PINCH_DEPTH * rotation[:, 1]
                    + TIP_OFFSET_Z * rotation[:, 2])
        error = pinch_target - achieved
        deviation = float(np.linalg.norm(error))
        joints = {name: float(math.degrees(solution[name])) for name in ORDER[:4]}
        joints['joint_5'] = float(jaw_deg)
        joints['joint_6'] = float(math.degrees(solution.get('joint_6', 0.0)))
        candidate = {'joints_deg': joints, 'nearest_pinch_m': achieved.tolist(),
                     'deviation_m': deviation, 'deviation_xyz_m': error.tolist(),
                     'iterations': iteration + 1,
                     'ik_reached_tool_origin': bool(report['reached'])}
        if best is None or deviation < best['deviation_m'] - 1e-12:
            best = candidate
        if deviation <= 1e-4:
            break
        if report['reached']:
            # 工具原点精确可达：直接用解析 IK 继续修正夹持点偏差（不再跑最近搜索）。
            try:
                exact = ik.solve_pose(tuple(float(v) for v in command + error),
                                      roll=math.radians(roll_deg),
                                      current={'joint_5': math.radians(jaw_deg)})
            except ValueError:
                exact = None
            if exact is not None:
                rotation, position = ik.fk(exact)[ik.TOOL]
                achieved = (np.asarray(position) + PINCH_DEPTH * rotation[:, 1]
                            + TIP_OFFSET_Z * rotation[:, 2])
                error = pinch_target - achieved
                deviation = float(np.linalg.norm(error))
                joints = {name: float(math.degrees(exact[name])) for name in ORDER[:4]}
                joints['joint_5'] = float(jaw_deg)
                joints['joint_6'] = 0.0
                if deviation < best['deviation_m']:
                    best = {'joints_deg': joints, 'nearest_pinch_m': achieved.tolist(),
                            'deviation_m': deviation, 'deviation_xyz_m': error.tolist(),
                            'iterations': iteration + 1, 'ik_reached_tool_origin': True}
                if deviation <= 1e-4:
                    break
        command = command + error
    best['reached'] = bool(best['deviation_m'] <= 1e-4)
    best['reason'] = None if best['reached'] else 'pinch_unreachable_within_joint_limits'
    best['requested_pinch_m'] = pinch_target.tolist()
    return best


def close_series(jaw_pre=JAW_PRE, jaw_hold=-82.0, step=2.0):
    """闭合段：从接近张口分步收到保持角。

    分步而不是一次到位，是因为一建立接触就继续压会过冲——本臂没有夹持力反馈，
    真机靠舵机堵转电流、孪生靠接触，两头都只能靠「小步 + 停在标定值」。
    """
    values, angle = [], float(jaw_pre)
    direction = -abs(step) if jaw_hold < jaw_pre else abs(step)
    angle += direction
    while (direction < 0 and angle >= jaw_hold - 1e-9) or (direction > 0 and angle <= jaw_hold + 1e-9):
        values.append(round(angle, 3))
        angle += direction
    if not values or values[-1] != round(jaw_hold, 3):
        values.append(round(float(jaw_hold), 3))
    return values


if __name__ == '__main__':
    traj = build()
    print('grasp   =', np.round(traj.grasp, 4))
    print('pre     =', np.round(traj.pre, 4))
    print('lift_end=', np.round(traj.lift_end, 4))
    print('approach 点数 =', len(traj.approach), ' lift 点数 =', len(traj.lift))
    for i, point in enumerate(traj.approach):
        joints = tool_point(point, traj.jaw_pre)
        rotation, position = ik.fk({k: math.radians(v) for k, v in joints.items()})[ik.TOOL]
        # 自检必须比「夹持点」，不是工具原点——后者天生差一个插入深度（50 mm），
        # 拿它当残差会得到一个恒定的假误差。
        pinch = np.asarray(position) + PINCH_DEPTH * rotation[:, 1] + TIP_OFFSET_Z * rotation[:, 2]
        print('  approach[%d] 夹持点残差 %.2f mm' % (i, float(np.linalg.norm(pinch - point)) * 1000))
    print('close_series =', close_series())
