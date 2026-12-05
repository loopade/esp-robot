"""把深度点云投到彩色图上，验证出厂 D2C 外参是否可用。

G（指物叠加）和「用彩色定边界、深度定平面」都依赖这一步：如果两幅图对不上，
后面所有彩色像素都只能算「大概在那里」。

    python tools/astra/align_check.py --npz rec.npz --out align.png

输出一张把深度按颜色铺在彩色图上的叠加图，以及覆盖率。判断标准是**边缘**：
物体的轮廓应该在同一处断开，不是深度色块整体偏移几像素。

注意
----
彩色图本身带畸变，投影必须过 cv2.projectPoints 把畸变加上，否则画面边缘会偏
好几个像素——那是把 SDK 的参数用错，不是外参不准。
"""
from __future__ import annotations

import argparse
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from camera import camera_matrix, depth_to_xyz, load_calibration, opencv_distortion  # noqa: E402


def project_to_color(depth_mm: np.ndarray, calib: dict):
    """深度图像素 → 彩色图像素。返回 (u, v, z_color, valid)。"""
    import cv2

    xyz = depth_to_xyz(depth_mm, calib)                 # 深度系，mm
    R = np.array(calib["depth_to_color"]["rotation"], dtype=np.float64).reshape(3, 3)
    t = np.array(calib["depth_to_color"]["translation"], dtype=np.float64)
    pc = xyz @ R.T + t                                  # 彩色系，mm
    valid = xyz[..., 2] > 0
    pts = pc[valid].reshape(-1, 1, 3)
    K = camera_matrix(calib, "color")
    D = opencv_distortion(calib, "color")
    uv, _ = cv2.projectPoints(pts.astype(np.float64), np.zeros(3), np.zeros(3), K, D)
    uv = uv.reshape(-1, 2)
    z = pc[..., 2][valid]
    ok = (uv[:, 0] >= 0) & (uv[:, 0] < calib["color"]["width"]) & \
         (uv[:, 1] >= 0) & (uv[:, 1] < calib["color"]["height"])
    u = np.full(depth_mm.shape, np.nan, np.float32)
    v = np.full(depth_mm.shape, np.nan, np.float32)
    zc = np.zeros(depth_mm.shape, np.float32)
    yy, xx = np.nonzero(valid)
    u[yy[ok], xx[ok]] = uv[ok, 0]
    v[yy[ok], xx[ok]] = uv[ok, 1]
    zc[yy[ok], xx[ok]] = z[ok]
    return u, v, zc, ok


def alignment_score(rgb: np.ndarray, depth_mm: np.ndarray, calib: dict) -> float:
    """深度边缘处的彩色梯度加权均值。对齐越好越大，随机错位约 0.02。

    这是唯一能判方向的指标。覆盖率不行：镜像前后覆盖率几乎一样（49% vs 51%），
    按覆盖率择优会选到错的那个。
    """
    import cv2

    h, w = depth_mm.shape
    dv = depth_mm.astype(np.float32)
    dv[dv == 0] = np.nan
    edge = np.zeros((h, w), np.float32)
    edge[:, :w - 1] += np.nan_to_num(np.abs(np.diff(dv, axis=1)))
    edge[:h - 1, :] += np.nan_to_num(np.abs(np.diff(dv, axis=0)))
    edge = np.clip(edge / 60.0, 0, 1)

    g = cv2.cvtColor(rgb, cv2.COLOR_BGR2GRAY).astype(np.float32)
    grad = np.hypot(cv2.Sobel(g, cv2.CV_32F, 1, 0, 3), cv2.Sobel(g, cv2.CV_32F, 0, 1, 3))
    grad /= grad.max() + 1e-6

    u, v, _, _ = project_to_color(depth_mm, calib)
    ok = np.isfinite(u) & (edge > 0.15)
    if ok.sum() < 50:
        return 0.0
    uu = np.round(u[ok]).astype(np.int64)
    vv = np.round(v[ok]).astype(np.int64)
    inside = (uu >= 0) & (uu < w) & (vv >= 0) & (vv < h)
    e = edge[ok][inside]
    s = grad[vv[inside], uu[inside]]
    return float((s * e).sum() / e.sum())


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--npz", required=True)
    ap.add_argument("--out", required=True)
    args = ap.parse_args()

    import cv2

    z = np.load(args.npz, allow_pickle=False)
    depth = np.median(z["depth"], axis=0)
    calib = json.loads(str(z["calib_json"])) if "calib_json" in z else load_calibration()
    if "rgb" not in z:
        print("[FAIL] npz 里没有彩色，采集时加 --rgb")
        return 2
    rgb = z["rgb"]

    h, w = depth.shape
    u, v, zc, _ = project_to_color(depth, calib)
    # 把稀疏投影铺成稠密：每个彩色像素保留最近的深度
    flat = np.full(w * h, np.inf, np.float32)
    uu = np.round(u[np.isfinite(u)]).astype(np.int64)
    vv = np.round(v[np.isfinite(v)]).astype(np.int64)
    zz = zc[np.isfinite(u)]
    sel = (uu >= 0) & (uu < w) & (vv >= 0) & (vv < h)
    np.minimum.at(flat, vv[sel] * w + uu[sel], zz[sel])
    dense = np.where(np.isfinite(flat), flat, 0).reshape(h, w).astype(np.float32)
    cover = float((dense > 0).mean())

    vis = rgb.copy()
    mask = dense > 0
    lo, hi = np.percentile(dense[mask], [5, 95]) if mask.any() else (400, 1500)
    norm = np.clip((dense - lo) / max(hi - lo, 1), 0, 1)
    color = cv2.applyColorMap((norm * 255).astype(np.uint8), cv2.COLORMAP_TURBO)
    vis[mask] = (0.35 * vis[mask] + 0.65 * color[mask]).astype(np.uint8)
    cv2.imwrite(args.out, vis)
    score = alignment_score(rgb, depth, calib)
    print(f"彩色图深度覆盖 {cover * 100:.1f}%，边缘对齐得分 {score:.3f}（对齐好 ≥0.04，错位约 0.02）")
    print(f"已写入 {args.out}")
    print("检查方式：看物体轮廓在彩色和深度色块上是否在同一处断开。整体偏移几像素说明外参有问题；"
          "只有边缘颜色发虚说明是深度与彩色的分辨率/遮挡差异，正常。")
    print("深度已在采集时翻回彩色坐标系。若得分掉到 0.02 附近，先查 npz 里有没有 "
          "depth_in_color_frame 标志——旧数据是镜像的，需要手动 [:, ::-1]。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
