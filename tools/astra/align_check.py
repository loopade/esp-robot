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
    print(f"彩色图深度覆盖 {cover * 100:.1f}%，已写入 {args.out}")
    print("检查方式：看物体轮廓在彩色和深度色块上是否在同一处断开。整体偏移几像素说明外参有问题；"
          "只有边缘颜色发虚说明是深度与彩色的分辨率/遮挡差异，正常。")
    print("注意：覆盖率不能用来判断变换方向（两个方向都差不多），方向已于 2026-12-04 用纸的四边"
          "投影实测确认——按 SDK 定义（P_color = R·P_depth + t）贴边，反向会整体右移约 25 px。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
