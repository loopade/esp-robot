"""镂空棋盘格外参标定：求真实 RGB 光学系相对 URDF camera_optical_frame 的刚体变换。

背景
----
- 相机内参（彩色口）来自 pc/calibration/astra_pro_plus_060F.json，本脚本只求解外参。
- 靶标是 tools/astra/fixture/make_hole_grid.py 生成的 4x4 镂空棋盘格：3x3 内角点、
  格距 40 mm。角点物体坐标见 BOARD_OBJ（相对板中心的 3x3 网格，单位 m）。
- 相机挂在 joint_6 云台上，J6 是唯一改变相机位姿的关节（行程 -28°~0°）。实拍发现
  云台指令角与实际俯仰角不一致（先回零再切目标，图像纯旋转测得指令 -24° 只转约
  16.6°），项目主人 2026-12-20 接受近似值；因此除 manifest 给定 q6_deg 外，可用
  `--pitch-from-zero` 由同次回零帧与目标帧估计近似俯仰角。
- 同一块板可换位置摆多组（manifest 的 board 字段），每组有独立未知板位姿。单摆位在
  斜俯视角下平移弱方向误差可达 2 mm 量级；实测性合成对照里 3 个摆位可降到 <1 mm。

为什么有两种 board-mode（可辨识性，不是可调旋钮）
----------------------------------------------
状态 = 相机相对光学系的 6 DOF（X） + 每个摆位的标定板相对 base_link 位姿（B_g）。相机只绕
J6 轴（base Y 轴）转、板位姿未知，信息矩阵存在严格的零空间（`--self-test` 实测）：
- free（默认）：B_g 任意 6 DOF。X 只有 4/6 DOF 可辨识：绕相机 X 轴（俯仰）的旋转、
  沿相机 X 轴（左右）的平移都与重新摆放板不可区分；J6 零位整体偏置也落在这个
  不可辨识方向里。
- flat：板面水平（板 z 法向 = base_link +Z），B_g 只留 yaw + 3 维平移。板面朝向成为
  绝对参照，俯仰旋转变为可辨识，X 可辨识 5/6 DOF；仍剩沿相机 X 轴平移 1 个不可
  辨识方向（相机左右偏移与板的横向位置互相抵消）。前提是机身水平、板平贴台面。
不可辨识方向求解时冻结在初值（X=I、t=0，即 CAD 光学系原点与光轴），结果 JSON 的
`identifiability` 给出秩、零空间基向量与维数，不能把未辨识分量当已标定。

角点检测注意：板上的 6 mm 对角连接桥盖住每个内角点局部。默认 5x5 cornerSubPix 会被
桥拉偏 1~4 px（合成对照），本脚本用 11x11 窗口让黑桥外侧的方块边缘参与拟合，偏差
回到 ~0.4 px；窗口再大会在斜视角抓到邻角。

输出
----
结果 JSON 的 `extrinsic.T_optical_frame_rgb` 是 4x4 齐次阵（p_optical = T @ p_rgb；
相机系为 ROS 光学系 +Z 前 / +X 右 / +Y 下，单位 m）。`boards_in_base` 按摆位列出板位姿。

用法
----
    python -B -X utf8 tools/astra/extrinsic_calib.py --self-test
    python -B -X utf8 tools/astra/extrinsic_calib.py --manifest frames.json \\
        --out result.json --board-mode flat

manifest（图像路径相对 manifest 所在目录；board 为摆位编号，缺省 "A"）：
    {"frames": [
        {"name": "a1", "rgb": "a1.png", "q6_deg": -10.0, "board": "A"},
        {"name": "a2", "rgb": "a2.png", "q6_deg": -16.0, "board": "A"},
        {"name": "a3", "rgb": "a3.png", "q6_deg": -22.0, "board": "A"}], ...}
"split": "holdout" 的帧不参与拟合，只报留出残差；其 board 必须已在 calib 帧中出现
（用拟合出的板位姿预测新 J6 姿态）。至少 4 帧 calib，J6 摆幅 >= 5°。
加 `--pitch-from-zero` 时每帧另需 `"zero_rgb"`：用该帧与同次回零帧的角点射线纯旋转
角代替 `q6_deg`（忽略平移视差，属近似俯仰角；回零帧与目标帧需同一摆位）。

`--self-test` 用 URDF 关节链 + 彩色内参 + 实际靶标图案（含 6mm 桥与 3mm 边框）渲染
3 摆位 × 4 仰角图像，跑完整「渲染 → 角点检测 → 求解」闭环，并做可证伪反例
（板不平却按 flat 解须失败；拿错深度口内参时解出的外参须明显偏离真值）。注意：
J6 角的整体零位偏移与不可辨识方向等价、无法由图像发现（属假设前提），残差小也不
代表外参对；`--self-test` 不涉及真实标定，不冒充已标定。
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / 'pc' / 'rua_esp'))
sys.path.insert(0, str(HERE))          # pc/rua_esp 也有同名 camera.py，工具目录优先
from camera import camera_matrix, opencv_distortion, load_calibration  # noqa: E402
import ik_solver as kin  # noqa: E402

CALIB_PATH = ROOT / 'pc' / 'calibration' / 'astra_pro_plus_060F.json'
GRID = 4
CELL_M = 0.040
INNER = GRID - 1


def _run_corners() -> np.ndarray:
    """3x3 内角点物体坐标（m），顺序与 findChessboardCorners 在俯视下的输出顺序一致。

    4x4 棋盘 180° 对称且 3x3 网格对 D4 对称；此顺序让非反射的俯视检测直接得到板法向
    朝上（flat 模式要求），换 90°/180° 摆向只是板 yaw 吸收。
    """
    c = CELL_M
    return np.array([[(1 - s) * c, (r - 1) * c, 0.0]
                     for r in range(INNER) for s in range(INNER)], dtype=np.float64)


BOARD_OBJ = _run_corners()


# ----------------------------------------------------------------- 刚体与检测
def _T(R, t) -> np.ndarray:
    M = np.eye(4)
    M[:3, :3] = R
    M[:3, 3] = t
    return M


def _rotvec(rv) -> np.ndarray:
    R, _ = cv2.Rodrigues(np.asarray(rv, dtype=np.float64))
    return R


def _fk_optical(q6_deg: float):
    """URDF 链基座→camera_optical_frame：返回 (R, p)，q6 为给定俯仰角（负值=下俯）。"""
    R, p = kin.fk({'joint_6': math.radians(q6_deg)})['camera_optical_frame']
    return np.array(R, dtype=np.float64), np.array(p, dtype=np.float64)


def detect_corners(gray: np.ndarray):
    """检测 3x3 内角点并亚像素细化；失败返回 None。"""
    g = cv2.GaussianBlur(gray, (3, 3), 0)
    ok, corners = cv2.findChessboardCorners(
        g, (INNER, INNER), cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
    if not ok or corners is None:
        return None
    pts = cv2.cornerSubPix(
        gray, corners.reshape(-1, 1, 2).astype(np.float32), (11, 11), (-1, -1),
        (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 50, 0.001)).reshape(-1, 2)
    # 4x4 棋盘 D4 对称，findChessboardCorners 的行列起点/方向不稳定（实拍同一摆位
    # 0° 返回行序、-5°~-15° 返回列序）。按图像行（v 聚类）再从左上到右下排序，
    # 使同一摆位各帧的 9 个角点对应同一组板坐标；要求棋盘在图像里大致横平竖直
    # （倾角 < 约 15°），本项目立放/平放采集均满足。
    rows = pts[np.argsort(pts[:, 1])].reshape(3, 3, 2)
    rows = rows[np.arange(3)[:, None], np.argsort(rows[:, :, 0], axis=1)]
    return rows.reshape(-1, 2)


# ----------------------------------------------------------------- 残差与求解
def _group_dim(mode: str) -> int:
    return 6 if mode == 'free' else 4


def _residual(state, Ls, obs, gids, K, D):
    Rx, tx = state['R_x'], state['t_x']
    pts_b = [BOARD_OBJ @ g['R_b'].T + g['t_b'] for g in state['groups']]
    out = []
    for (Rl, tl), y, gi in zip(Ls, obs, gids):
        Rbc = Rl @ Rx
        tbc = Rl @ tx + tl
        pts_c = (pts_b[gi] - tbc) @ Rbc          # Rbc.T @ v，按行向量写
        proj, _ = cv2.projectPoints(pts_c, np.zeros(3), np.zeros(3), K, D)
        out.append((proj.reshape(-1, 2) - y).ravel())
    return np.concatenate(out)


def _apply(state, d, mode):
    """局部增量：旋转 rad、平移 m；X 右乘在相机系（相机在光学系里的位姿扰动）。"""
    Rx, tx = state['R_x'], state['t_x']
    out = {'R_x': Rx @ _rotvec(d[0:3]), 't_x': tx + Rx @ np.asarray(d[3:6]), 'groups': []}
    gd = _group_dim(mode)
    for i, g in enumerate(state['groups']):
        o = 6 + gd * i
        if mode == 'free':
            out['groups'].append({'R_b': g['R_b'] @ _rotvec(d[o:o + 3]),
                                  't_b': g['t_b'] + g['R_b'] @ np.asarray(d[o + 3:o + 6])})
        else:
            yaw = g['yaw'] + float(d[o])
            out['groups'].append({'yaw': yaw, 'R_b': kin.rot((0, 0, 1), yaw),
                                  't_b': g['t_b'] + np.asarray(d[o + 1:o + 4])})
    return out


def _jacobian(state, Ls, obs, gids, K, D, mode):
    gd = _group_dim(mode)
    n = 6 + gd * len(state['groups'])
    r0 = _residual(state, Ls, obs, gids, K, D)
    J = np.zeros((r0.size, n))
    for k in range(n):
        rot = k < 3 or (k >= 6 and ((k - 6) % gd == 0))
        h = 1e-6 if rot else 1e-5
        dp = np.zeros(n); dp[k] = h
        dm = np.zeros(n); dm[k] = -h
        J[:, k] = (_residual(_apply(state, dp, mode), Ls, obs, gids, K, D)
                   - _residual(_apply(state, dm, mode), Ls, obs, gids, K, D)) / (2 * h)
    return J


def _initial_state(thetas, obs, gids, K, D, mode):
    Ls = [_fk_optical(t) for t in thetas]
    ng = max(gids) + 1
    groups = []
    for gi in range(ng):
        i0 = gids.index(gi)
        ok, rvec, tvec = cv2.solvePnP(
            BOARD_OBJ, obs[i0].reshape(-1, 1, 2), K, D, flags=cv2.SOLVEPNP_IPPE)
        if not ok:
            raise ValueError('摆位 %d 首帧 solvePnP 失败，无法初始化板位姿' % gi)
        T_cam_board = _T(_rotvec(rvec.ravel()), tvec.ravel())
        T_board = _T(Ls[i0][0], Ls[i0][1]) @ T_cam_board   # X 初值 = 单位阵
        Rb, tb = T_board[:3, :3], T_board[:3, 3]
        if mode == 'flat':
            if Rb[2, 2] < 0.5:
                raise ValueError('摆位 %d 首帧板法向不朝 +Z（R[2,2]=%.2f），flat 模式不适用：'
                                 '确认标定板图案面朝上平放' % (gi, Rb[2, 2]))
            yaw = math.atan2(Rb[1, 0], Rb[0, 0])
            groups.append({'yaw': yaw, 'R_b': kin.rot((0, 0, 1), yaw), 't_b': tb.copy()})
        else:
            groups.append({'R_b': Rb.copy(), 't_b': tb.copy()})
    return {'R_x': np.eye(3), 't_x': np.zeros(3), 'groups': groups}, Ls


def _svd_report(J):
    U, S, Vt = np.linalg.svd(J, full_matrices=False)
    # 旋转参数 rad、平移参数 m 下两类灵敏度都在 1e2~1e4 px/单位；实测结构性零奇异值
    # ~1e-12·smax，可辨识最小方向 ~1e-2·smax。阈值取 1e-6。
    rank = int((S > 1e-6 * S[0]).sum())
    return U, S, Vt, rank


def solve_extrinsic(thetas, corner_obs, board_mode='free', groups=None, K=None, D=None, max_iter=80):
    """多帧 J6 多摆位求外参；返回 dict，不写盘。"""
    if K is None or D is None:
        K, D = _color_intrinsics()
    thetas = [float(t) for t in thetas]
    obs = [np.asarray(c, dtype=np.float64).reshape(INNER * INNER, 2) for c in corner_obs]
    gids = [0] * len(thetas) if groups is None else [int(g) for g in groups]
    if len(thetas) < 3:
        raise ValueError('至少需要 3 帧 J6 姿态')
    if len(set(gids)) != max(gids) + 1:
        raise ValueError('摆位编号必须从 0 连续')
    if max(thetas) - min(thetas) < 5.0:
        raise ValueError('J6 摆幅不足 5°（%.1f°），几何退化' % (max(thetas) - min(thetas)))
    state, Ls = _initial_state(thetas, obs, gids, K, D, board_mode)
    gd = _group_dim(board_mode)
    n = 6 + gd * len(state['groups'])

    r = _residual(state, Ls, obs, gids, K, D)
    cost = float(r @ r)
    lam = 1e-6
    for _ in range(max_iter):
        J = _jacobian(state, Ls, obs, gids, K, D, board_mode)
        U, S, Vt, rank = _svd_report(J)
        if rank == 0:
            raise ValueError('雅可比全零，无法求解')
        proj = U[:, :rank].T @ r
        denom = S[:rank] ** 2 + lam * S[0] ** 2
        step = -(Vt[:rank].T @ (S[:rank] * proj / denom))
        trial = _apply(state, step, board_mode)
        rt = _residual(trial, Ls, obs, gids, K, D)
        ct = float(rt @ rt)
        if ct < cost:
            state, r, cost = trial, rt, ct
            lam = max(lam / 3.0, 1e-12)
            if np.linalg.norm(step) < 1e-9:
                break
        else:
            lam *= 10.0
            if lam > 1e8:
                break

    J = _jacobian(state, Ls, obs, gids, K, D, board_mode)
    U, S, Vt, rank = _svd_report(J)
    nullity = 2 if board_mode == 'free' else 1
    res = {
        'board_mode': board_mode, 'params': n, 'rank': rank,
        'expected_rank': n - nullity, 'nullity': n - rank,
        'singular_values': S.tolist(), 'null_vectors': Vt[rank:].tolist(),
        'T_optical_frame_rgb': _T(state['R_x'], state['t_x']).tolist(),
        'boards_in_base': [_T(g['R_b'], g['t_b']).tolist() for g in state['groups']],
        'residual_px': r.tolist(), 'rms_px': float(np.sqrt(cost / r.size)),
        'max_abs_px': float(np.abs(r).max()),
        'frame_rms_px': [float(np.sqrt((rf @ rf) / rf.size))
                         for rf in r.reshape(len(thetas), -1)],
        'groups': gids,
    }
    return res


def _color_intrinsics():
    calib = load_calibration(str(CALIB_PATH))
    return camera_matrix(calib, 'color'), opencv_distortion(calib, 'color')


# ----------------------------------------------------------------- 质量判据
def quality_checks(result, holdout_rms=None, max_rms=1.0):
    """返回失败原因列表（空 = 通过）。"""
    reasons = []
    if result['rank'] != result['expected_rank']:
        reasons.append('rank_mismatch:%d/%d(expect %d)' % (
            result['rank'], result['params'], result['expected_rank']))
    if result['rms_px'] > max_rms:
        reasons.append('rms_px_too_high:%.3f>%.3f' % (result['rms_px'], max_rms))
    if holdout_rms is not None and holdout_rms > max_rms:
        reasons.append('holdout_rms_px_too_high:%.3f>%.3f' % (holdout_rms, max_rms))
    return reasons


def _holdout_rms(result, holdout_thetas, holdout_obs, holdout_gids, K, D):
    if not holdout_thetas:
        return None
    T = np.array(result['T_optical_frame_rgb'])
    Rx, tx = T[:3, :3], T[:3, 3]
    boards = [np.array(b) for b in result['boards_in_base']]
    errs = []
    for th, y, gi in zip(holdout_thetas, holdout_obs, holdout_gids):
        B = boards[gi]
        pts_b = BOARD_OBJ @ B[:3, :3].T + B[:3, 3]
        Rl, tl = _fk_optical(th)
        Rbc = Rl @ Rx
        tbc = Rl @ tx + tl
        pts_c = (pts_b - tbc) @ Rbc
        proj, _ = cv2.projectPoints(pts_c, np.zeros(3), np.zeros(3), K, D)
        errs.append((proj.reshape(-1, 2) - y).ravel())
    e = np.concatenate(errs)
    return float(np.sqrt((e @ e) / e.size))


# ----------------------------------------------------------------- 合成闭环
def _pattern_gray(pb_mm, bridges=True, border_mm=3.0):
    """按 make_hole_grid.py 的实际几何上色：黑格 (i+j)%2==0 + 内部角点 6mm 桥 + 3mm 外围框。"""
    x, y = pb_mm[..., 0], pb_mm[..., 1]
    half = GRID * CELL_M * 500.0            # 80 mm
    cell = CELL_M * 1000.0                  # 40 mm
    out = np.full(x.shape, 235.0, dtype=np.float64)
    inside = (np.abs(x) <= half + border_mm) & (np.abs(y) <= half + border_mm)
    inboard = (np.abs(x) <= half) & (np.abs(y) <= half)
    black = np.zeros(x.shape, bool)
    ix = np.floor((x + half) / cell).astype(int)
    iy = np.floor((y + half) / cell).astype(int)
    black |= inboard & (((ix + iy) % 2) == 0)
    black |= inside & ~inboard
    if bridges:
        for cx in (-cell, 0.0, cell):
            for cy in (-cell, 0.0, cell):
                black |= (np.abs(x - cx) <= border_mm) & (np.abs(y - cy) <= border_mm)
    out[inside] = 235.0
    out[black] = 30.0
    return out


def _render_board(T_board, T_base_cam, rays_norm, rng, noise=1.5):
    """给定板位姿与相机位姿，按实际靶标图案渲染灰度图（精确含畸变，逆映射）。"""
    R_bc, t_bc = T_base_cam[:3, :3], T_base_cam[:3, 3]
    dirs = rays_norm @ R_bc.T
    Rb, tb = T_board[:3, :3], T_board[:3, 3]
    n_b = Rb[:, 2]
    plane_d = float(n_b @ tb)
    with np.errstate(divide='ignore', invalid='ignore'):
        s = (plane_d - t_bc @ n_b) / (dirs @ n_b)
    hit = t_bc[None, None, :] + s[..., None] * dirs
    pb = (hit - tb) @ Rb                     # R^T @ v，按行向量写
    gray = _pattern_gray(pb * 1000.0)
    gray[(~np.isfinite(s)) | (s <= 0)] = 235.0
    gray = np.clip(gray + rng.normal(0, noise, gray.shape), 0, 255).astype(np.uint8)
    return gray


def _normalized_rays(K, D):
    calib = load_calibration(str(CALIB_PATH))
    W, H = calib['color']['width'], calib['color']['height']
    uu, vv = np.meshgrid(np.arange(W, dtype=np.float64), np.arange(H, dtype=np.float64))
    pts = np.stack([uu.ravel(), vv.ravel()], 1).reshape(-1, 1, 2)
    norm = cv2.undistortPoints(pts, K, D).reshape(H, W, 2)
    return np.concatenate([norm, np.ones((H, W, 1))], axis=2)


def _render_sequence(T_x, T_board, degs, rays, seed, save_dir=None, prefix='f'):
    rng = np.random.default_rng(seed)
    thetas, corners = [], []
    for i, deg in enumerate(degs):
        Rl, tl = _fk_optical(deg)
        gray = _render_board(T_board, _T(Rl, tl) @ T_x, rays, rng)
        det = detect_corners(gray)
        if det is None:
            raise RuntimeError('合成帧 %s%02d (J6=%.1f°) 角点检测失败' % (prefix, i, deg))
        if save_dir is not None:
            cv2.imwrite(str(Path(save_dir) / ('%s%02d.png' % (prefix, i))), gray)
        thetas.append(deg)
        corners.append(det)
    return thetas, corners


def _extrinsic_error(T_true, T_est):
    """X_est = X_true·G 的相机系残差 G（旋转角/轴 + 平移 mm）。"""
    G = np.linalg.inv(T_true) @ T_est
    rv, _ = cv2.Rodrigues(G[:3, :3])
    return math.degrees(np.linalg.norm(rv)), rv.ravel(), G[:3, 3] * 1000.0


def _corner_box(T_x, T_board, deg):
    Rl, tl = _fk_optical(deg)
    Tcb = np.linalg.inv(_T(Rl, tl) @ T_x)
    pts = BOARD_OBJ @ T_board[:3, :3].T + T_board[:3, 3]
    pts_c = pts @ Tcb[:3, :3].T + Tcb[:3, 3]
    proj, _ = cv2.projectPoints(pts_c, np.zeros(3), np.zeros(3), *_color_intrinsics())
    return proj.reshape(-1, 2)


def _self_test():
    keep = ROOT / '.workbuddy' / 'tmp' / 'extrinsic_selftest'
    keep.mkdir(parents=True, exist_ok=True)
    calib = load_calibration(str(CALIB_PATH))
    K, D = camera_matrix(calib, 'color'), opencv_distortion(calib, 'color')
    rays = _normalized_rays(K, D)
    W, H = calib['color']['width'], calib['color']['height']
    checks = []

    def record(name, ok, detail):
        checks.append(bool(ok))
        print('[%s] %s  %s' % ('PASS' if ok else 'FAIL', name, detail), flush=True)

    X_true = _T(_rotvec([math.radians(1.5), math.radians(-0.8), math.radians(0.5)]),
                np.array([0.005, 0.004, 0.006]))

    def flat_board(x, y, z, yaw):
        return _T(kin.rot((0, 0, 1), math.radians(yaw)), np.array([x, y, z]))

    placements = [
        ('P1', flat_board(0.35, 0.020, 0.0, 6.0), [-10.0, -16.0, -22.0, -27.0], [-13.0]),
        ('P2', flat_board(0.42, -0.040, 0.0, -12.0), [-8.0, -14.0, -20.0, -26.0], [-17.0]),
        ('P3', flat_board(0.38, 0.070, 0.0, 24.0), [-11.0, -17.0, -23.0, -27.0], [-14.0]),
    ]
    for _, B, degs, holds in placements:
        for deg in degs + holds:
            p = _corner_box(X_true, B, deg)
            if p[:, 0].min() < 5 or p[:, 0].max() > W - 5 or p[:, 1].min() < 5 or p[:, 1].max() > H - 5:
                raise RuntimeError('合成几何设计错误：J6=%.1f° 角点出画 %s' % (deg, p.round(1).tolist()))

    th_c, obs_c, gids_c, th_h, obs_h, gids_h = [], [], [], [], [], []
    for gi, (name, B, degs, holds) in enumerate(placements):
        t, o = _render_sequence(X_true, B, degs, rays, 100 + gi, keep, name + '_cal')
        th_c += t; obs_c += o; gids_c += [gi] * len(t)
        t, o = _render_sequence(X_true, B, holds, rays, 200 + gi, keep, name + '_hold')
        th_h += t; obs_h += o; gids_h += [gi] * len(t)

    # 1) flat 模式：3 个平放摆位 → 秩 17/18（仅剩沿相机 X 轴平移不可辨），留出仰角小残差
    r_flat = solve_extrinsic(th_c, obs_c, 'flat', gids_c, K, D)
    hold = _holdout_rms(r_flat, th_h, obs_h, gids_h, K, D)
    q = quality_checks(r_flat, hold, 1.0)
    ang, rv, tr = _extrinsic_error(X_true, np.array(r_flat['T_optical_frame_rgb']))
    record('flat_solve_quality', not q,
           'rms=%.3f px holdout=%.3f px rank=%d/%d q=%s'
           % (r_flat['rms_px'], hold, r_flat['rank'], r_flat['params'], q))
    record('flat_recover_observable',
           ang < 0.25 and abs(tr[1]) < 1.0 and abs(tr[2]) < 1.0,
           'rot=%.3f deg (rv=%s), trans_err_mm=(%.2f, %.2f, %.2f) [x 不可辨]'
           % (ang, np.round(np.degrees(rv), 3).tolist(), tr[0], tr[1], tr[2]))

    # 2) free 模式：同一批帧，秩亏 2（3 个摆位仍有绕/沿 J6 轴 2 个不可辨方向）
    r_free = solve_extrinsic(th_c, obs_c, 'free', gids_c, K, D)
    ang_f, rv_f, tr_f = _extrinsic_error(X_true, np.array(r_free['T_optical_frame_rgb']))
    record('free_rank_deficiency',
           r_free['rank'] == r_free['params'] - 2 and r_free['nullity'] == 2,
           'rank=%d/%d nullity=%d' % (r_free['rank'], r_free['params'], r_free['nullity']))
    record('free_pitch_unidentifiable',
           abs(math.degrees(rv_f[0])) > 0.3 and r_free['rms_px'] <= 1.0,
           'X differs from truth: pitch=%.2f° trans_x=%.2f mm, rms=%.3f px (flat rms=%.3f)'
           % (math.degrees(rv_f[0]), tr_f[0], r_free['rms_px'], r_flat['rms_px']))

    # 3) 反例：板实际倾斜 10° 却按 flat 解 → 残差必须超阈值（假设可证伪）
    B_tilt = placements[0][1] @ _T(kin.rot((1, 0, 0), math.radians(10.0)), np.zeros(3))
    th_t, obs_t = _render_sequence(X_true, B_tilt, placements[0][2], rays, 300, keep, 'tilt')
    try:
        r_tilt = solve_extrinsic(th_t, obs_t, 'flat', None, K, D)
        record('flat_assumption_falsifiable', bool(quality_checks(r_tilt, None, 1.0)),
               'tilted board under flat model: rms=%.2f px (>1.0 required)' % r_tilt['rms_px'])
    except ValueError as exc:
        record('flat_assumption_falsifiable', True, 'flat init rejected: %s' % exc)

    # 4) 反例：拿错内参（深度口 fx=577.9/D 代替彩色口 544.3）→ 残差未必超限，但解出的
    #    外参必须明显偏出容差（合成真值可判；真实数据没有真值，所以只能靠真值自检证明敏感）
    Kd, Dd = camera_matrix(calib, 'depth'), opencv_distortion(calib, 'depth')
    try:
        r_bad = solve_extrinsic(th_c, obs_c, 'flat', gids_c, Kd, Dd)
        ang_b, _, tr_b = _extrinsic_error(X_true, np.array(r_bad['T_optical_frame_rgb']))
        record('wrong_intrinsics_bias_detected',
               ang_b > 0.3 or max(abs(tr_b)) > 2.0,
               'depth intrinsics on color frames: rms=%.2f px, rot_err=%.2f°, trans_err_mm=(%.1f, %.1f, %.1f)'
               % (r_bad['rms_px'], ang_b, tr_b[0], tr_b[1], tr_b[2]))
    except ValueError as exc:
        record('wrong_intrinsics_bias_detected', True, 'rejected: %s' % exc)

    print('self-test %d/%d PASS (images: %s)' % (sum(checks), len(checks), keep))
    return 0 if all(checks) else 1


# ----------------------------------------------------------------- CLI
def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _param_order_text(mode, ng):
    g = ('[d_board_rot_rad(3), d_board_trans_m(3)]' if mode == 'free'
         else '[d_board_yaw_rad(1), d_board_trans_m(3)]')
    return '[d_rot_rad(3), d_trans_m(3)] + %d×%s' % (ng, g)


def _pitch_from_zero_pair(zero_corners, target_corners, K, D):
    """由零位帧与目标帧的角点射线求相机纯旋转角（FK 约定，负值=下俯，单位度）。

    只把相机在 J6 下的转动当作纯旋转（忽略平移视差，约几像素量级），用于云台
    指令角与实际转角不一致时的近似俯仰角；不是精密角度测量，不替代量角器/编码器。
    """
    def rays(c):
        p = cv2.undistortPoints(np.asarray(c, np.float64).reshape(-1, 1, 2),
                                K, D).reshape(-1, 2)
        v = np.hstack([p, np.ones((len(p), 1))])
        return v / np.linalg.norm(v, axis=1, keepdims=True)
    v0 = rays(zero_corners)
    v1 = rays(target_corners)
    U, _, Vt = np.linalg.svd(v0.T @ v1)
    R = Vt.T @ U.T
    if np.linalg.det(R) < 0:
        Vt[-1] *= -1
        R = Vt.T @ U.T
    rv, _ = cv2.Rodrigues(R)
    return -math.degrees(float(np.linalg.norm(rv)))


def run_manifest(manifest_path: Path, out_path: Path, board_mode: str, max_rms: float,
                 pitch_from_zero: bool = False):
    data = json.loads(manifest_path.read_text(encoding='utf-8'))
    frames = data.get('frames') or []
    base = manifest_path.parent
    records, calib, holdout = [], [], []
    board_index, groups = {}, []
    K, D = _color_intrinsics()
    for f in frames:
        name = f.get('name') or f['rgb']
        raw = Path(f['rgb'])
        img_path = (raw if raw.is_absolute() else base / raw).resolve()
        if not img_path.is_file():
            raise FileNotFoundError('缺帧：%s' % img_path)
        gray = cv2.imread(str(img_path), cv2.IMREAD_GRAYSCALE)
        if gray is None:
            raise ValueError('读不了图：%s' % img_path)
        if gray.shape != (480, 640):
            raise ValueError('%s 尺寸 %s 不是 640x480，彩色口内参不适用' % (img_path.name, gray.shape[::-1]))
        corners = detect_corners(gray)
        if corners is None:
            raise ValueError('%s 未检到 3x3 内角点（9 角）' % img_path.name)
        if pitch_from_zero:
            if 'zero_rgb' not in f:
                raise ValueError('%s 缺 zero_rgb，无法由图像求俯仰角' % name)
            zraw = Path(f['zero_rgb'])
            zpath = (zraw if zraw.is_absolute() else base / zraw).resolve()
            zgray = cv2.imread(str(zpath), cv2.IMREAD_GRAYSCALE)
            if zgray is None or zgray.shape != (480, 640):
                raise ValueError('零位帧不可用：%s' % zpath)
            zcorners = detect_corners(zgray)
            if zcorners is None:
                raise ValueError('%s 零位帧未检到 3x3 内角点' % zpath.name)
            q6 = _pitch_from_zero_pair(zcorners, corners, K, D)
        else:
            q6 = float(f['q6_deg'])
        split = f.get('split', 'calib')
        board = f.get('board', 'A')
        if split == 'calib':
            if board not in board_index:
                board_index[board] = len(groups)
                groups.append(board)
            gi = board_index[board]
            calib.append((q6, corners, gi))
        else:
            if board not in board_index:
                raise ValueError('holdout 帧 %s 的 board=%r 未在 calib 中出现，'
                                 '其板位姿未知无法评估留出残差' % (name, board))
            gi = board_index[board]
            holdout.append((q6, corners, gi))
        rec = {'name': name, 'rgb': str(img_path), 'sha256': _sha256(img_path),
               'q6_deg': q6, 'board': board, 'split': split}
        if pitch_from_zero:
            rec['q6_deg_command'] = f.get('q6_deg')
        records.append(rec)
    if len(calib) < 4:
        raise ValueError('calib 帧不足 4（%d）' % len(calib))
    result = solve_extrinsic([q for q, _, _ in calib], [c for _, c, _ in calib], board_mode,
                             [g for _, _, g in calib], K, D)
    hold_rms = (_holdout_rms(result, [q for q, _, _ in holdout], [c for _, c, _ in holdout],
                             [g for _, _, g in holdout], K, D) if holdout else None)
    reasons = quality_checks(result, hold_rms, max_rms)

    ci = 0
    for rec in records:
        if rec['split'] == 'calib':
            rec['rms_px'] = result['frame_rms_px'][ci]
            ci += 1
    ng = len(groups)
    out = {
        'schema': 'astra_camera_extrinsic_v1',
        'calibration_id': load_calibration(str(CALIB_PATH))['calibration_id'],
        'board': {'squares': GRID, 'cell_m': CELL_M, 'inner_corners': INNER * INNER},
        'board_mode': board_mode,
        'pitch_source': 'image_zero_pair_pure_rotation' if pitch_from_zero else 'manifest_q6_deg',
        'extrinsic': {
            'parent': 'camera_optical_frame',
            'child': 'rgb_optical',
            'convention': 'p_parent = T @ p_child; child 为 ROS 光学系 +Z 前 +X 右 +Y 下; 单位 m',
            'T_optical_frame_rgb': result['T_optical_frame_rgb'],
        },
        'boards_in_base': dict(zip(groups, result['boards_in_base'])),
        'identifiability': {
            'placements': ng, 'params': result['params'], 'rank': result['rank'],
            'nullity': result['nullity'], 'expected_rank': result['expected_rank'],
            'singular_values': result['singular_values'],
            'null_vectors': result['null_vectors'],
            'param_order': _param_order_text(board_mode, ng),
            'note': ('free：X 可辨识 4/6，不可辨识=绕相机 X 轴旋转与沿相机 X 轴平移；'
                     'flat：X 可辨识 5/6，仅剩沿相机 X 轴平移不可辨识（需机身/板面水平前提）。'
                     '不可辨识分量冻结在初值 X=I,t=0。'),
        },
        'quality': {
            'rms_px': result['rms_px'], 'max_abs_px': result['max_abs_px'],
            'holdout_rms_px': hold_rms, 'max_rms_px_limit': max_rms,
            'status': 'ok' if not reasons else 'failed', 'reasons': reasons,
        },
        'frames': records,
    }
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(out, indent=2, ensure_ascii=False), encoding='utf-8')
    print('外参标定 %s  mode=%s placements=%d rank=%d/%d rms=%.3f px holdout=%s status=%s'
          % (manifest_path.name, board_mode, ng, result['rank'], result['params'],
             result['rms_px'], '%.3f' % hold_rms if hold_rms is not None else '-', out['quality']['status']))
    print('T_optical_frame_rgb =')
    print(np.array2string(np.array(result['T_optical_frame_rgb']), precision=6))
    print('已写入 %s' % out_path)
    return 0 if not reasons else 1


def main(argv=None):
    ap = argparse.ArgumentParser(description='镂空棋盘格外参标定（J6 多姿态多摆位）与合成闭环自检')
    ap.add_argument('--self-test', action='store_true', help='合成闭环 + 判定性反例')
    ap.add_argument('--manifest', help='帧清单 JSON')
    ap.add_argument('--out', help='结果 JSON')
    ap.add_argument('--board-mode', choices=('free', 'flat'), default='free')
    ap.add_argument('--pitch-from-zero', action='store_true',
                    help='每帧由同次回零帧与目标帧角点求俯仰角（manifest 帧需含 zero_rgb），'
                         '替代 q6_deg；忽略平移视差，属近似角度')
    ap.add_argument('--max-rms-px', type=float, default=1.0)
    a = ap.parse_args(argv)
    if a.self_test:
        return _self_test()
    if not a.manifest or not a.out:
        ap.error('需要 --manifest 和 --out（或 --self-test）')
    try:
        return run_manifest(Path(a.manifest).resolve(), Path(a.out).resolve(),
                            a.board_mode, a.max_rms_px, a.pitch_from_zero)
    except (OSError, ValueError, KeyError, json.JSONDecodeError) as exc:
        print('[ERROR] %s' % exc, file=sys.stderr)
        return 2


if __name__ == '__main__':
    raise SystemExit(main())
