"""用已知尺寸的平面靶标验证「深度 + 出厂内参」的尺寸精度（任务 F 第一层）。

为什么不量距离而量尺寸
----------------------
此前 60/100 cm 那组数据的真值靠目测，1.4% 的读数误差与 1.2% 的传感器比例误差
无法区分（见 ASTRA_CAMERA.md）。靶标法不需要知道相机离它多远：只要纸的真实边长
已知，深度 + 内参反投算出它在三维里的边长，误差就是纯粹的尺度误差。

用法
----
    python tools/astra/size_check.py --npz rec.npz --roi 240,170,400,380 --truth 210x297

--roi 是纸在深度图上的像素范围 x0,y0,x1,y1（左上闭、右下开）。纸要摆正——四边与
图像行列大致平行，脚本会把四条边的三维长度分别打出来，上下差 >2 mm 就说明摆斜了。

结论口径
--------
只报「宽」「高」两个尺寸误差和四条边的一致度，不报单点。视场边缘的测试要单独
做一次：把纸挪到画面左上/右上等位置重测，若边缘尺寸系统性偏大，说明深度图并非
已经过畸变校正，需要把畸变模型补进反投。
"""
from __future__ import annotations

import argparse
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from camera import load_calibration, opencv_distortion  # noqa: E402


def load_depth(path: str) -> tuple[np.ndarray, dict]:
    z = np.load(path, allow_pickle=False)
    depth = z["depth"]
    calib = json.loads(str(z["calib_json"])) if "calib_json" in z else load_calibration()
    return np.median(depth, axis=0), calib


def backproject(u, v, depth_mm, calib) -> np.ndarray:
    c = calib["depth"]
    z = float(depth_mm[v, u])
    return np.array([(u - c["cx"]) * z / c["fx"], (v - c["cy"]) * z / c["fy"], z])


def fit_plane(pts: np.ndarray, iters: int = 5):
    """最小二乘 + 迭代去离群，返回 (法向, d, 残差 RMS)。平面：n·X + d = 0"""
    keep = np.ones(len(pts), bool)
    n = d = None
    for _ in range(iters):
        p = pts[keep]
        if len(p) < 20:
            break
        c = p.mean(0)
        _, _, vh = np.linalg.svd(p - c, full_matrices=False)
        n = vh[2]
        d = -float(n @ c)
        resid = np.abs(pts @ n + d)
        mad = np.median(np.abs(resid[keep] - np.median(resid[keep])))
        keep = resid < max(3 * 1.4826 * mad, 1.0)
    rms = float(np.sqrt(np.mean((pts[keep] @ n + d) ** 2))) if keep.sum() >= 20 else float("nan")
    return n, d, rms, int(keep.sum())


def rect_on_plane(roi, calib, n, d) -> list[np.ndarray]:
    """把 ROI 四角像素沿视线投到平面上，得到纸四角的三维坐标。"""
    c = calib["depth"]
    x0, y0, x1, y1 = roi
    out = []
    for u, v in ((x0, y0), (x1 - 1, y0), (x1 - 1, y1 - 1), (x0, y1 - 1)):
        ray = np.array([(u - c["cx"]) / c["fx"], (v - c["cy"]) / c["fy"], 1.0])
        t = -d / float(n @ ray)
        out.append(ray * t)
    return out


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--npz", required=True)
    ap.add_argument("--roi", required=True, help="x0,y0,x1,y1")
    ap.add_argument("--truth", default="210x297", help="纸的真实宽高，毫米，例如 210x297")
    ap.add_argument("--label", default="", help="这次测点叫什么，写进结果便于回头填误差表")
    args = ap.parse_args()

    depth, calib = load_depth(args.npz)
    x0, y0, x1, y1 = (int(t) for t in args.roi.split(","))
    if not (0 <= x0 < x1 <= depth.shape[1] and 0 <= y0 < y1 <= depth.shape[0]):
        print(f"[FAIL] roi 越界，图像为 {depth.shape[1]}x{depth.shape[0]}")
        return 2

    sub = depth[y0:y1, x0:x1]
    valid = sub > 0
    if valid.mean() < 0.5:
        print(f"[FAIL] ROI 内有效深度只有 {valid.mean() * 100:.1f}%，靶标可能不在量程或全是洞")
        return 2

    vv, uu = np.nonzero(valid)
    pts = np.stack([
        (uu + x0 - calib["depth"]["cx"]) * sub[valid] / calib["depth"]["fx"],
        (vv + y0 - calib["depth"]["cy"]) * sub[valid] / calib["depth"]["fy"],
        sub[valid].astype(np.float64),
    ], axis=-1)

    n, d, rms, kept = fit_plane(pts)
    if not np.isfinite(rms) or rms > 2.0:
        print(f"[WARN] 平面拟合残差 RMS {rms:.2f} mm（{kept} 点），靶标可能不平或 ROI 混进了别的东西")

    corners = rect_on_plane((x0, y0, x1, y1), calib, n, d)
    edges = [float(np.linalg.norm(corners[i] - corners[(i + 1) % 4])) for i in range(4)]
    top, right, bottom, left = edges
    width = (top + bottom) / 2
    height = (left + right) / 2

    tw, th = (float(t) for t in args.truth.lower().split("x"))
    dist = float(n @ np.array([0, 0, 1]))          # |n·z|≈1 表示靶标正对相机
    tilt = float(np.degrees(np.arccos(min(1.0, abs(dist)))))

    label = f" [{args.label}]" if args.label else ""
    print(f"=== 尺寸误差{label} ===")
    print(f"测点中心深度   {np.median(sub[valid]):.0f} mm   有效 {valid.mean() * 100:.1f}%   平面残差 {rms:.2f} mm")
    print(f"平面倾角       {tilt:.1f}°（>3° 会让投影边长偏大，需重摆靶标）")
    print(f"四边长(mm)     上 {top:.1f}  右 {right:.1f}  下 {bottom:.1f}  左 {left:.1f}")
    print(f"宽 测得 {width:.1f} / 真值 {tw:.1f}  →  {width - tw:+.1f} mm ({(width / tw - 1) * 100:+.2f}%)")
    print(f"高 测得 {height:.1f} / 真值 {th:.1f}  →  {height - th:+.1f} mm ({(height / th - 1) * 100:+.2f}%)")
    if max(top, bottom) - min(top, bottom) > 2.0 or max(left, right) - min(left, right) > 2.0:
        print("[WARN] 对边长度不一致 >2 mm，靶标没摆正或边界像素把背景算进去了")

    k = opencv_distortion(calib, "depth")
    print(f"（参考）深度畸变 OpenCV 顺序 [k1,k2,p1,p2,k3] = {np.round(k, 5).tolist()}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
