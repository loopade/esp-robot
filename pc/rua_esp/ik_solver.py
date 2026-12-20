"""机械臂解析 IK（仅位置 + roll），以及 200 组 URDF 回代校验。

    python ik_solver.py

模型来自 Fusion 导出的 arm_description（含嵌套云台，经 junction 接入仓库）。
只使用 J1/J2/J3 定位置，J4 是绕臂轴滚转、不改变末端位置，J5/J6 不参与。

关节限位与几何参数在**导入时**从 URDF 读出来算一次；URDF 变了就必须重新导入。
"""
from __future__ import annotations

import math
import os
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

# 正式模型经 junction 进仓库；tmp 里的副本会在清理时消失，不能当来源。
# 若 junction 断了（Fusion 未重导出 / 盘符变动），这里会明确报错而不是静默用旧模型。
_DEFAULT_XACRO = (Path(__file__).resolve().parents[2]
                  / 'pc' / 'arm_stack' / 'ros2_ws' / 'src' / 'arm_description' / 'urdf' / '机械臂.xacro')
XACRO = os.environ.get('ARM_XACRO', str(_DEFAULT_XACRO))
TAG = lambda e: e.tag.split('}')[-1]


def rot(axis, q):
    axis = np.asarray(axis, dtype=float)
    axis /= np.linalg.norm(axis)
    x, y, z = axis
    c, s = math.cos(q), math.sin(q)
    C = 1 - c
    return np.array([[c + x*x*C, x*y*C - z*s, x*z*C + y*s],
                     [y*x*C + z*s, c + y*y*C, y*z*C - x*s],
                     [z*x*C - y*s, z*y*C + x*s, c + z*z*C]])


def rpy_matrix(rpy):
    return rot((0, 0, 1), rpy[2]) @ rot((0, 1, 0), rpy[1]) @ rot((1, 0, 0), rpy[0])


def load(path=XACRO):
    if not os.path.exists(path):
        raise FileNotFoundError(
            '找不到 URDF：%s\n'
            '这是 Fusion 导出目录的 junction 入口。请确认导出已执行（'
            'fusion360-urdf-ros2 的 InstallURDFExporter.ps1 后从 Fusion 导出），'
            '或用 ARM_XACRO 环境变量指定路径。' % path)
    root = ET.parse(path).getroot()
    joints = {}
    for e in root:
        if TAG(e) != 'joint':
            continue
        o = e.find('origin')
        a = e.find('axis')
        lim = e.find('limit')
        m = e.find('mimic')
        joints[e.attrib['name']] = dict(
            type=e.attrib['type'], parent=e.find('parent').attrib['link'],
            child=e.find('child').attrib['link'],
            xyz=np.array([float(v) for v in o.attrib['xyz'].split()]),
            rpy=[float(v) for v in o.attrib['rpy'].split()],
            axis=np.array([float(v) for v in a.attrib['xyz'].split()]) if a is not None else None,
            limit=(float(lim.attrib['lower']), float(lim.attrib['upper'])) if lim is not None else None,
            mimic=(m.attrib['joint'], float(m.attrib['multiplier']),
                   float(m.attrib.get('offset', 0.0))) if m is not None else None)
    return joints


JOINTS = load()
J1_SLAVE_MULT = JOINTS['joint_1_slave']['mimic'][1]   # URDF <mimic>，当前导出 −0.75
MOVING = ('joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_5_slave')
TOOL = '夹爪_1'   # J4 的子 link，末端位置取它的原点


def fk(q=None, tool=TOOL):
    """返回 link -> (R, p)。q: {joint_name: rad}"""
    q = dict(q or {})
    # mimic 关节不能独立给值：J1 通过从动齿轮带动整条臂，漏掉会让 q1 完全不生效。
    for name, d in JOINTS.items():
        if d.get('mimic') and name not in q:
            master, mult, off = d['mimic']
            q[name] = mult * q.get(master, 0.0) + off
    frames = {'base_link': (np.eye(3), np.zeros(3))}
    pending = list(JOINTS.items())
    while pending:
        nxt = []
        for name, d in pending:
            if d['parent'] not in frames:
                nxt.append((name, d))
                continue
            Rp, pp = frames[d['parent']]
            R0 = rpy_matrix(d['rpy'])
            if d['type'] in ('revolute', 'continuous') and d['axis'] is not None:
                R0 = R0 @ rot(d['axis'], q.get(name, 0.0))
            p = pp + Rp @ d['xyz']
            frames[d['child']] = (Rp @ R0, p)
        if len(nxt) == len(pending):
            raise RuntimeError('FK 无法解析: %s' % [n for n, _ in nxt])
        pending = nxt
    return frames


# --- 从 URDF 零位提取几何参数 ---
_Z = fk()
# 带动整条臂的是 mimic 从动轴（J1中心轴），轴线在世界原点，不是电机齿轮轴。
C1 = _Z['J1中心轴_1'][1][:2]
P2 = _Z['J2臂_1'][1]
P3 = _Z['J3臂_1'][1]
P4 = _Z[TOOL][1]
Z2 = P2[2]

# J2 世界轴决定臂平面（J2/J3 同轴）：径向 e_r = axis2 × z，切向 e_t 为 e_r 顺时针 90°。
# 把水平 xy 投到平面坐标 (切向, 径向)，后续公式就与 base_link 朝向无关，
# 不再假定“径向 = +Y”（14:59 重新导出把 base 朝向改到 +X 后旧假定失效）。
_d2 = JOINTS['joint_2']
_Rp2 = _Z[_d2['parent']][0]
_axis2 = _Rp2 @ rpy_matrix(_d2['rpy']) @ np.asarray(_d2['axis'], dtype=float)
_axis2 = _axis2 / np.linalg.norm(_axis2)
if abs(_axis2[2]) > 1e-3:
    raise ValueError('J2 轴不在水平面，当前解析 IK 只支持水平 J2/J3 轴')
_er = np.array([_axis2[1], -_axis2[0]], dtype=float)
_er = _er / np.linalg.norm(_er)
_et = np.array([_er[1], -_er[0]], dtype=float)


def _to_plane(xy):
    """世界水平 xy -> (切向, 径向)，已减去 J1 轴位置 C1。"""
    v = np.asarray(xy, dtype=float) - C1
    return np.array([float(v @ _et), float(v @ _er)])


C1p = _to_plane(C1)
P2p, P3p, P4p = _to_plane(P2[:2]), _to_plane(P3[:2]), _to_plane(P4[:2])
YAW_ZERO = math.atan2(P4p[1] - C1p[1], P4p[0] - C1p[0])


def yaw_local(xy, psi):
    """世界 XY -> 绕从动偏航轴转 -psi 后的平面 (切向, 径向)。"""
    v = _to_plane(xy)
    c, s = math.cos(psi), math.sin(psi)
    return np.array([c*v[0] + s*v[1], -s*v[0] + c*v[1]])


# 零位时两段杆在 (径向, z) 平面的向量；J2 轴恰在偏航轴上，径向坐标为 0。
A = np.array([P3p[1] - P2p[1], P3[2] - P2[2]])
B = np.array([P4p[1] - P3p[1], P4[2] - P3[2]])
L1, L2 = np.linalg.norm(A), np.linalg.norm(B)
# A 与 B 在零位并不共线，余弦定理算出的是它们夹角的变化量，不是 q3 本身。
GAMMA = math.atan2(B[1], B[0]) - math.atan2(A[1], A[0])


def planar_angle_rot(v, q):
    """J2/J3 在 (径向, z) 平面内按关节正方向转 q 时向量的旋转。"""
    c, s = math.cos(q), math.sin(q)
    return np.array([c*v[0] + s*v[1], -s*v[0] + c*v[1]])


def ik(xyz):
    """给末端目标位置 (x,y,z) 米，产出 (q1 电机, q2, q3)，J4=0。

    J1 通过 mimic 从动轴带动整臂：从动轴转角 = multiplier × 电机角，
    所以电机角 = 偏航角 / multiplier（当前 URDF multiplier=−0.75，
    即电机角 = −偏航角/0.75）。
    """
    x, y, z = xyz
    X, Y = _to_plane((x, y))
    rxy = math.hypot(X, Y)
    # 俯仰只改变偏航局部系的 (径向, z)，切向恒等于零位工具点的切向偏移；
    # 用这个约束反解偏航角，不能用工具点方位角（俯仰会把它带偏）。
    a = P4p[0] - C1p[0]
    if rxy < 1e-9 or abs(a) > rxy + 1e-9:
        raise ValueError('目标 XY 与 J1 轴几何不相容')
    phi = math.atan2(Y, X)
    delta = math.acos(max(-1.0, min(1.0, a / rxy)))
    for psi in (phi - delta, phi + delta):
        c, s = math.cos(psi), math.sin(psi)
        rl = -s * X + c * Y
        P = np.array([rl - (P2p[1] - C1p[1]), z - Z2])
        r = np.linalg.norm(P)
        cos3 = (r*r - L1*L1 - L2*L2) / (2*L1*L2)
        if abs(cos3) > 1.0 + 1e-9:
            continue
        cos3 = max(-1.0, min(1.0, cos3))
        for q3 in (math.acos(cos3) + GAMMA, -math.acos(cos3) + GAMMA):
            W = A + planar_angle_rot(B, q3)
            q2 = math.atan2(W[1], W[0]) - math.atan2(P[1], P[0])
            yield psi / J1_SLAVE_MULT, q2, q3


def solve_pose(xyz, roll=0.0, current=None):
    """工具层入口 move(x,y,z,roll)：返回六个关节弧度值。

    J4 是绕臂轴的独立滚转，只改姿态不改末端位置；J5/J6 不参与抓取，
    保持当前值（默认 0）。多解时优先选靠近 current 且在限位内的那组。
    """
    current = current or {}
    cands = []
    for q1, q2, q3 in ik(xyz):
        if any(q < JOINTS[n]['limit'][0] - 1e-6 or q > JOINTS[n]['limit'][1] + 1e-6
               for n, q in (('joint_1', q1), ('joint_2', q2), ('joint_3', q3))):
            continue
        pose = {'joint_1': q1, 'joint_2': q2, 'joint_3': q3,
                'joint_4': float(roll),
                'joint_5': float(current.get('joint_5', 0.0)),
                'joint_6': float(current.get('joint_6', 0.0))}
        dist = sum((pose[n] - current.get(n, 0.0)) ** 2 for n in pose)
        cands.append((dist, pose))
    if not cands:
        raise ValueError('无满足限位的逆解')
    return min(cands, key=lambda x: x[0])[1]


# --- 最近可达解：无解时返回最近可达位姿与偏差，不静默截断 ---
_GRID_CACHE = {}
_GRID_STEP_DEG = 15.0


def _tool_position(q1, q2, q3, roll=0.0, current=None):
    current = current or {}
    q = {'joint_1': float(q1), 'joint_2': float(q2), 'joint_3': float(q3),
         'joint_4': float(roll),
         'joint_5': float(current.get('joint_5', 0.0)),
         'joint_6': float(current.get('joint_6', 0.0))}
    return fk(q)[TOOL][1].copy()


def _nearest_grid():
    """J1–J3 限位内粗网格工具原点位置（与 roll/J4 无关，缓存一次）。"""
    if _GRID_CACHE:
        return _GRID_CACHE['q'], _GRID_CACHE['pos']
    axes = []
    for name in ('joint_1', 'joint_2', 'joint_3'):
        low, high = JOINTS[name]['limit']
        n = max(2, int(math.ceil((high - low) / math.radians(_GRID_STEP_DEG))) + 1)
        axes.append(np.linspace(low, high, n))
    rows = []
    for q1 in axes[0]:
        for q2 in axes[1]:
            for q3 in axes[2]:
                rows.append((q1, q2, q3, *_tool_position(q1, q2, q3)))
    data = np.asarray(rows, dtype=np.float64)
    _GRID_CACHE['q'] = data[:, :3]
    _GRID_CACHE['pos'] = data[:, 3:]
    return _GRID_CACHE['q'], _GRID_CACHE['pos']


def _nearest_joints(xyz, roll=0.0, current=None):
    """从限位内采样网格出发做坐标下降，返回 (最接近目标的关节弧度, 最近点, 偏差向量)。"""
    target = np.asarray(xyz, dtype=np.float64)
    if target.shape != (3,) or not np.isfinite(target).all():
        raise ValueError('目标位置必须为 3 个有限数')
    qs, positions = _nearest_grid()
    errors = np.linalg.norm(positions - target, axis=1)
    index = int(np.argmin(errors))
    q = qs[index].copy()
    best = positions[index].copy()
    best_err = float(errors[index])
    bounds = [JOINTS[name]['limit'] for name in ('joint_1', 'joint_2', 'joint_3')]
    step = math.radians(5.0)
    while step > math.radians(0.02):
        improved = True
        while improved:
            improved = False
            for axis in range(3):
                for sign in (-1.0, 1.0):
                    trial = q.copy()
                    trial[axis] = max(bounds[axis][0],
                                      min(bounds[axis][1], trial[axis] + sign * step))
                    if trial[axis] == q[axis]:
                        continue
                    point = _tool_position(trial[0], trial[1], trial[2], roll=roll,
                                           current=current)
                    err = float(np.linalg.norm(point - target))
                    if err < best_err - 1e-12:
                        q, best, best_err = trial, point, err
                        improved = True
        step *= 0.25
    return q, best, target - best


def solve_pose_report(xyz, roll=0.0, current=None):
    """工具层可达性报告：有解精确到位；无解返回最近可达关节解与偏差（不下发、不截断）。

    返回字典字段：``reached``、``joints``（六关节弧度，总在限位内）、
    ``requested_xyz``、``nearest_xyz``、``deviation_m``、``deviation_xyz_m``、
    ``reason``（可达为 None，否则 ``unreachable_within_joint_limits``）。
    """
    target = np.asarray(xyz, dtype=np.float64)
    if target.shape != (3,) or not np.isfinite(target).all():
        raise ValueError('目标位置必须为 3 个有限数')
    current = current or {}
    try:
        pose = solve_pose(target, roll=roll, current=current)
    except ValueError:
        q, nearest, error = _nearest_joints(target, roll=roll, current=current)
        pose = {'joint_1': float(q[0]), 'joint_2': float(q[1]), 'joint_3': float(q[2]),
                'joint_4': float(roll),
                'joint_5': float(current.get('joint_5', 0.0)),
                'joint_6': float(current.get('joint_6', 0.0))}
        return {'reached': False, 'reason': 'unreachable_within_joint_limits',
                'joints': pose, 'requested_xyz': target.tolist(),
                'nearest_xyz': nearest.tolist(),
                'deviation_m': float(np.linalg.norm(error)),
                'deviation_xyz_m': error.tolist()}
    achieved = fk(pose)[TOOL][1]
    return {'reached': True, 'reason': None, 'joints': pose,
            'requested_xyz': target.tolist(),
            'nearest_xyz': achieved.tolist(),
            'deviation_m': float(np.linalg.norm(achieved - target)),
            'deviation_xyz_m': (target - achieved).tolist()}


def verify(n=200, seed=7):
    rng = np.random.default_rng(seed)
    errs = []
    for _ in range(n):
        q = {name: float(rng.uniform(lo, hi)) for name, lo, hi in (
            ('joint_1', -math.pi/2, math.pi/2),
            ('joint_2', -math.radians(45), math.radians(90)),
            ('joint_3', -math.pi/2, math.pi/2),
        )}
        target = fk(q)[TOOL][1]
        got = list(ik(target))
        best = min(got, key=lambda sol: max(
            abs(sol[0]-q['joint_1']), abs(sol[1]-q['joint_2']), abs(sol[2]-q['joint_3'])))
        q2 = dict(q)
        q2['joint_1'], q2['joint_2'], q2['joint_3'] = best
        err = np.linalg.norm(fk(q2)[TOOL][1] - target) * 1000
        errs.append(err)
    errs = np.array(errs)
    print('样本 %d  最大残差 %.4f mm  中位 %.4f mm  P95 %.4f mm  超 0.5mm %d' % (
        n, errs.max(), np.median(errs), np.percentile(errs, 95), (errs > 0.5).sum()))
    return errs


def verify_pose(n=200, seed=11):
    """带 roll 的工具层回代：位置必须回到原点，J4 必须等于给定 roll。"""
    rng = np.random.default_rng(seed)
    errs = []
    for _ in range(n):
        q = {'joint_1': float(rng.uniform(-math.pi/2, math.pi/2)),
             'joint_2': float(rng.uniform(-math.radians(45), math.radians(90))),
             'joint_3': float(rng.uniform(-math.pi/2, math.pi/2)),
             'joint_4': float(rng.uniform(-math.pi/2, math.pi/2))}
        target = fk(q)[TOOL][1]
        sol = solve_pose(target, roll=q['joint_4'], current=q)
        errs.append((np.linalg.norm(fk(sol)[TOOL][1] - target) * 1000,
                     abs(sol['joint_4'] - q['joint_4'])))
    e = np.array(errs)
    print('工具层 %d 组：位置最大 %.4f mm，roll 最大偏差 %.2e rad' % (n, e[:, 0].max(), e[:, 1].max()))
    return e


if __name__ == '__main__':
    print('URDF =', XACRO)
    print('J1中心(x,y)=', C1, ' J2z=', Z2)
    print('A=', A, 'B=', B, 'L1=', L1, 'L2=', L2, 'L1夹角补偿=', math.degrees(GAMMA))
    print('零位工具点=', P4)
    verify()
    verify_pose()
