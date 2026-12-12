"""按云台角度扫一遍近场：地面平面拟合 + 可见地面距离区间。

    python tools/astra/fov_scan.py --angles 0,-14,-28
    python tools/astra/fov_scan.py --angles -28 --dry-run    # 不动舵机，只采当前姿态

云台角是 joint_6（0° 水平、负值低头）。下发时只改第 6 轴，其余五轴按控制台
当前 target 原样回填，不改变臂的姿态。相机离地高度和光轴俯仰角由地面平面拟合
直接量出来，不依赖 CAD / URDF 外参。

输出（每个角度一行）：有效像素、地面内点、相机离地高度 h、光轴相对地面的俯仰角、
沿地面从光心正下方起算的可见前向距离区间 [s1%, s99%]。
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import time
import urllib.request

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from camera import Astra, depth_to_xyz  # noqa: E402
from capture import save_png  # noqa: E402

API = "http://127.0.0.1:8080"


def post(path: str, body: dict) -> dict:
    req = urllib.request.Request(API + path, data=json.dumps(body).encode(),
                                 headers={"Content-Type": "application/json"}, method="POST")
    with urllib.request.urlopen(req, timeout=3) as resp:
        return json.loads(resp.read() or b"{}")


def get_state() -> dict:
    with urllib.request.urlopen(API + "/api/state", timeout=3) as resp:
        return json.loads(resp.read())


def set_gimbal(host: str, deg6: float) -> None:
    """只改 joint_6，其余五轴回填当前 target（弧度）。"""
    st = get_state()
    arm = st.get("arm") or {}
    target = arm.get("target_deg") or [0.0] * 5
    post("/api/arm/control", {"host": host, "action": "enable"})
    pose = [np.deg2rad(a) for a in target[:5]] + [np.deg2rad(deg6)]
    deadline = time.time() + 1.2          # 400 ms 无续发会 hold，先连发一段时间
    while time.time() < deadline:
        post("/api/arm", {"host": host, "position": pose, "speed_scale": 1.0})
        time.sleep(0.1)
    time.sleep(1.5)                        # 等舵机走完再采


def fit_floor(xyz: np.ndarray, iters: int = 400, tol: float = 20.0):
    """RANSAC 拟合地面。返回 (法向 n, 距离 d, 内点掩码)，平面为 n·P = d，单位 mm。"""
    pts = xyz.reshape(-1, 3)
    pts = pts[pts[:, 2] > 0]
    if len(pts) < 100:
        return None, None, None
    rng = np.random.default_rng(0)
    best = (0, None, None)
    for _ in range(iters):
        s = pts[rng.choice(len(pts), 3, replace=False)]
        n = np.cross(s[1] - s[0], s[2] - s[0])
        norm = np.linalg.norm(n)
        if norm < 1e-6:
            continue
        n = n / norm
        if abs(n[1]) < 0.6:               # 相机系 y 朝下：地面法向必须接近竖直
            continue
        d = float(n @ s[0])
        cnt = int((np.abs(pts @ n - d) < tol).sum())
        if cnt > best[0]:
            best = (cnt, n, d)
    if best[1] is None:
        return None, None, None
    n, d = best[1], best[2]
    for _ in range(3):                     # 用内点重拟合三轮，避免初值偏
        mask_all = np.abs(pts @ n - d) < tol
        sub = pts[mask_all]
        if len(sub) < 100:
            return None, None, None
        c = sub.mean(axis=0)
        _, _, vh = np.linalg.svd(sub - c, full_matrices=False)
        n = vh[2] / np.linalg.norm(vh[2])
        if n[1] > 0:
            n = -n
        d = float(n @ c)
    mask_all = np.abs(pts @ n - d) < tol
    return n, d, mask_all


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--angles", default="0", help="joint_6 角度（度），逗号分隔")
    ap.add_argument("--frames", type=int, default=20)
    ap.add_argument("--outdir", default=".workbuddy/tmp/fov")
    ap.add_argument("--host", default="192.168.0.175")
    ap.add_argument("--dry-run", action="store_true", help="不下发舵机命令，只采当前姿态")
    args = ap.parse_args()
    os.makedirs(args.outdir, exist_ok=True)

    angles = [float(a) for a in args.angles.split(",") if a.strip()]
    rows = []
    cam = Astra.open()
    print("%6s %8s %8s %9s %9s   %s" % ("云台°", "有效%", "地面点", "最下可见", "地面 RMS", "h(mm) / 俯仰° / 前向距离 s(mm) 1%~99%"))
    for ang in angles:
        if not args.dry_run:
            set_gimbal(args.host, ang)
        else:
            time.sleep(0.5)
        frames = cam.depth_frames(args.frames)
        depth = np.median(np.stack([f["depth"] for f in frames]), axis=0).astype(np.uint16)
        tag = "%+.0f" % ang
        np.savez_compressed(os.path.join(args.outdir, f"gimbal{tag}.npz"),
                            depth=depth, angle_deg=ang,
                            calibration_id=cam.calib.get("calibration_id"))
        save_png(depth, os.path.join(args.outdir, f"gimbal{tag}.png"), cam.calib)

        xyz = depth_to_xyz(depth, cam.calib)
        n, d, mask = fit_floor(xyz)
        valid = 100.0 * (depth > 0).mean()
        pts = xyz.reshape(-1, 3)
        pts = pts[pts[:, 2] > 0]
        y_max = pts[:, 1].max()          # 相机系 y 朝下：最下方可见点下倾多少毫米
        if n is None:
            print("%6s %7.1f%% %8s %8.0f mm %9s   （没拟合出地面）" % (tag, valid, "-", y_max, "-"))
            rows.append((ang, valid, 0, y_max, None, None, None, None))
            continue
        rms = float(np.sqrt(np.mean((pts[mask] @ n - d) ** 2)))
        h = abs(d)
        pitch = np.degrees(np.arcsin(abs(n[2])))
        inl_pts = pts[mask]
        if rms > 10.0 or len(inl_pts) < 3000:
            # 内点散得开、点又够多才算真平面；否则多半是把箱子/墙拼成的伪平面
            print("%6s %7.1f%% %8d %8.0f mm %8.1f   平面不可信（RMS>10mm 或内点<3000），不报 h" % (tag, valid, len(inl_pts), y_max, rms))
            rows.append((ang, valid, len(inl_pts), y_max, rms, None, None, None))
            continue
        # 光轴在地面上的投影方向 = 前向；s 从光心正下方起算
        z_axis = np.array([0.0, 0.0, 1.0])
        fwd = z_axis - (z_axis @ n) * n
        fwd /= np.linalg.norm(fwd)
        s = inl_pts @ fwd
        s1, s99 = np.percentile(s, 1), np.percentile(s, 99)
        rows.append((ang, valid, len(inl_pts), y_max, rms, h, pitch, (s1, s99)))
        print("%6s %7.1f%% %8d %8.0f mm %8.1f   h=%.0f  俯仰=%.1f°  s=%.0f~%.0f"
              % (tag, valid, len(inl_pts), y_max, rms, h, pitch, s1, s99))

    out = os.path.join(args.outdir, "summary.json")
    with open(out, "w", encoding="utf-8") as f:
        json.dump([{"angle_deg": r[0], "valid_pct": r[1], "floor_pts": r[2], "y_max_mm": r[3],
                    "plane_rms_mm": r[4], "h_mm": r[5], "pitch_deg": r[6],
                    "s_near_mm": r[7][0] if r[7] else None,
                    "s_far_mm": r[7][1] if r[7] else None} for r in rows],
                  f, ensure_ascii=False, indent=2)
    print("已写入", out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
