"""用已知尺寸的平面靶标验证「深度 + 出厂内参」的尺寸精度（任务 F 第一层）。

为什么不量距离而量尺寸
----------------------
此前 60/100 cm 那组数据的真值靠目测，1.4% 的读数误差与 1.2% 的传感器比例误差
无法区分（见 ASTRA_CAMERA.md）。靶标法不需要知道相机离它多远：只要纸的真实边长
已知，深度 + 内参反投算出它在三维里的边长，误差就是纯粹的尺度误差。

为什么用深度定边界而不是彩色
----------------------------
实测（2026-12-04，`align_check`）：出厂 D2C 把深度投到彩色图后，纸的四边比彩色
照片里的实际边缘宽约 5%，而深度图上纸与墙的台阶非常干净。彩色定边界反而引入误差。
彩色只用来确认「这一块是纸」，边界交给深度台阶。

纸边不完全平怎么办
------------------
逐行/逐列独立求边界，每行用该行纸面的深度折算，不假设整张纸共面。逐行结果的中位
数作为尺寸，10–90% 分位反映边缘翘起/圆角造成的离散。

用法
----
    python tools/astra/size_check.py --npz rec.npz
    python tools/astra/size_check.py --npz rec.npz --roi 180,60,460,400 --png out.png
    python tools/astra/size_check.py --npz rec.npz --truth 210x297 --label 70cm-center
"""
from __future__ import annotations

import argparse
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from camera import depth_to_xyz, load_calibration  # noqa: E402


def subpixel_peak(g: np.ndarray, i: int) -> float:
    """在 g[i-1], g[i], g[i+1] 上做抛物线拟合，返回亚像素峰位。"""
    k = max(1, min(i, len(g) - 2))
    a, b, c = g[k - 1], g[k], g[k + 1]
    den = a - 2 * b + c
    return k + (0.5 * (a - c) / den if abs(den) > 1e-9 else 0.0)


def find_target(depth: np.ndarray, roi, calib: dict) -> tuple[np.ndarray, float]:
    """在 ROI 内取「比周围更近的那块平坦区域」作为靶标，返回 (掩码, 靶标深度中位)。

    两步。第一步只按「比背景近 40 mm」粗选，用来拿一块种子；第二步用种子拟合平面，
    再把「到平面距离 < 5 mm」的像素收进来。必须这样分两步，因为靶标很少正对相机：
    偏航 23° 的 A4 左右两端深度差 100 mm，只用深度阈值会把纸从中间切断，右侧半张
    纸被当成背景（2026-12-05 实测：纸宽 200 px 只认出 56 px）。
    """
    import cv2

    x0, y0, x1, y1 = roi
    sub = depth[y0:y1, x0:x1]
    valid = sub > 0
    if valid.sum() < 1000:
        raise RuntimeError("ROI 内有效深度太少")
    z_near = float(np.percentile(sub[valid], 3))
    cand = (valid & (np.abs(sub.astype(np.float32) - z_near) < 40)).astype(np.uint8)
    cand = cv2.morphologyEx(cand, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    n, lab, stats, _ = cv2.connectedComponentsWithStats(cand, 8)
    if n < 2:
        raise RuntimeError("ROI 内找不到比背景更近的连通块，靶标可能不在量程")
    mask = (lab == 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA])))

    xyz = depth_to_xyz(depth, calib)[y0:y1, x0:x1]
    for _ in range(3):
        pts = xyz[mask]
        pts = pts[pts[:, 2] > 0]
        if pts.shape[0] < 500:
            break
        c = pts.mean(0)
        rms = np.linalg.svd(pts - c, full_matrices=False)[1][-1] / np.sqrt(len(pts))
        normal = np.linalg.svd(pts - c, full_matrices=False)[2][-1]
        grow = (valid & (np.abs((xyz - c) @ normal) < max(5.0, 2.5 * rms))).astype(np.uint8)
        grow = cv2.morphologyEx(grow, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        k, lb, st, _ = cv2.connectedComponentsWithStats(grow, 8)
        if k < 2:
            break
        grown = lb == 1 + int(np.argmax(st[1:, cv2.CC_STAT_AREA]))
        gx, gy = np.nonzero(grown)
        # 吞到 ROI 边上就是连成背景了（纸和墙共面时平面会长进去），退回上一步
        if gx.min() == 0 or gy.min() == 0 or gx.max() == grown.shape[1] - 1 or gy.max() == grown.shape[0] - 1:
            break
        mask = grown

    mask = cv2.morphologyEx(mask.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    ys, xs = np.nonzero(mask)
    z_fg = float(np.median(sub[mask > 0]))
    tilt = 0.0
    pts = xyz[mask > 0]
    if pts.shape[0] > 500:
        cc = pts.mean(0)
        nt = np.linalg.svd(pts - cc, full_matrices=False)[2][-1]
        if nt[2] < 0:
            nt = -nt
        tilt = float(np.degrees(np.arctan2(abs(nt[0]), nt[2])))
    print(f"靶标 深度 {z_fg:.0f} mm  包围盒 x {xs.min() + x0}..{xs.max() + x0} "
          f"y {ys.min() + y0}..{ys.max() + y0}  {xs.max() - xs.min() + 1}×{ys.max() - ys.min() + 1} px"
          f"  偏航 {tilt:.0f}°")
    full = np.zeros_like(depth, np.uint8)
    full[y0:y1, x0:x1] = mask
    return full, z_fg


def scan_line(profile: np.ndarray, lo: int, hi: int, fg: float):
    """在一行（列）的 [lo,hi) 里找靶标的两个亚像素边界，连同边界内侧的深度。

    边界内侧各取 3 px 的中位深度，是因为靶标很少严格正对相机：倾斜 17° 时一行内
    深度会变化 60~70 mm，用整行中位深度折算会系统性偏短约 3%（210 mm 差 7 mm）。
    """
    seg = profile[lo:hi].astype(np.float32)
    inside = np.abs(seg - fg) < 40
    idx = np.nonzero(inside)[0]
    if idx.size < 20 or idx[0] <= 1 or idx[-1] >= len(seg) - 2:
        return None                      # 边界落在扫描窗口外，这一行不算
    g = np.abs(np.diff(seg))

    def z_in(i: int, step: int) -> float:
        """取边界内侧 3 px 的中位深度。step=+1 表示内侧在右边（左边界），-1 反之。"""
        w = seg[i:i + 3] if step > 0 else seg[max(i - 2, 0):i + 1]
        w = w[w > 0]
        return float(np.median(w)) if w.size else fg

    return (lo + subpixel_peak(g, idx[0]), lo + subpixel_peak(g, idx[-1]),
            z_in(idx[0], +1), z_in(idx[-1], -1))


def edge_steps(depth: np.ndarray, mask: np.ndarray, band: int = 8) -> dict:
    """靶标四条边两侧的深度落差（mm）。落差太小就没有边界可找，量出来的数不可信。

    带子取 8 px 是因为紧贴边界常有 2~3 px 空洞（台阶处的无效像素），太窄会把空洞
    当成「没有落差」。
    """
    x0, y0, x1, y1 = cv2_bounds(mask)
    H, W = depth.shape
    out = {}
    for name, inside, outside in (
        ("左", depth[y0:y1, x0:x0 + band], depth[y0:y1, max(x0 - band, 0):x0]),
        ("右", depth[y0:y1, x1 - band:x1], depth[y0:y1, x1:min(x1 + band, W)]),
        ("上", depth[y0:y0 + band, x0:x1], depth[max(y0 - band, 0):y0, x0:x1]),
        ("下", depth[y1 - band:y1, x0:x1], depth[y1:min(y1 + band, H), x0:x1]),
    ):
        a, b = inside[inside > 0], outside[outside > 0]
        if a.size < 20 or b.size < 20:
            out[name] = -1.0             # 两侧有效像素不够，判不出
        else:
            out[name] = abs(float(np.median(a)) - float(np.median(b)))
    return out


def cv2_bounds(mask: np.ndarray):
    ys, xs = np.nonzero(mask)
    return int(xs.min()), int(ys.min()), int(xs.max()) + 1, int(ys.max()) + 1


def measure(depth: np.ndarray, mask: np.ndarray, calib: dict):
    c = calib["depth"]
    cx, cy, fx, fy = c["cx"], c["cy"], c["fx"], c["fy"]
    x0, y0, x1, y1 = cv2_bounds(mask)
    pad = 12
    H, W = depth.shape

    def fg_of(profile, a, b):
        seg = profile[a:b]
        seg = seg[seg > 0]
        return float(np.median(seg)) if seg.size else 0.0

    widths, heights = [], []
    for y in range(y0 + pad, y1 - pad):
        e = scan_line(depth[y], max(x0 - pad, 0), min(x1 + pad, W), fg_of(depth[y], x0, x1))
        if e:
            l, r, zl, zr = e
            dx = (r - cx) * zr / fx - (l - cx) * zl / fx
            widths.append(float(np.hypot(dx, zr - zl)))
    dT = depth.T
    for x in range(x0 + pad, x1 - pad):
        e = scan_line(dT[x], max(y0 - pad, 0), min(y1 + pad, H), fg_of(dT[x], y0, y1))
        if e:
            t, b, zt, zb = e
            dy = (b - cy) * zb / fy - (t - cy) * zt / fy
            heights.append(float(np.hypot(dy, zb - zt)))

    if len(widths) < 10 or len(heights) < 10:
        steps = edge_steps(depth, mask)
        weak = [k for k, v in steps.items() if v < 40]
        msg = f"有效扫描太少（宽 {len(widths)} 行 / 高 {len(heights)} 列）。"
        if weak:
            msg += (f" 四边深度落差 {' '.join(f'{k}{steps[k]:.0f}mm' for k in steps)}，"
                    f"{'/'.join(weak)}边不足 40 mm —— 深度里那条边断不开。"
                    "靶标要放在比背景明显更远的支撑上（离墙 30~50 cm），别贴着墙。")
        raise RuntimeError(msg)
    return (float(np.median(widths)), float(np.median(heights)),
            float(np.percentile(widths, 10)), float(np.percentile(widths, 90)),
            float(np.percentile(heights, 10)), float(np.percentile(heights, 90)),
            len(widths), len(heights))
    return (float(np.median(widths)), float(np.median(heights)),
            float(np.percentile(widths, 10)), float(np.percentile(widths, 90)),
            float(np.percentile(heights, 10)), float(np.percentile(heights, 90)),
            len(widths), len(heights))


def save_vis(depth: np.ndarray, mask: np.ndarray, path: str):
    import cv2
    vis = np.clip((depth.astype(np.float32) - 400) / 1100, 0, 1)
    vis[depth == 0] = 0
    img = cv2.applyColorMap((vis * 255).astype(np.uint8), cv2.COLORMAP_TURBO)
    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    cv2.drawContours(img, cnts, -1, (255, 255, 255), 1)
    x, y, w, h = cv2.boundingRect(max(cnts, key=cv2.contourArea))
    cv2.rectangle(img, (x, y), (x + w, y + h), (0, 0, 0), 1)
    cv2.imwrite(path, img)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--npz", required=True)
    ap.add_argument("--roi", help="大范围 x0,y0,x1,y1，省略则用全图")
    ap.add_argument("--truth", default="210x297", help="纸的真实宽高，毫米")
    ap.add_argument("--label", default="")
    ap.add_argument("--png", help="输出核对图")
    args = ap.parse_args()

    z = np.load(args.npz, allow_pickle=False)
    depth = np.median(z["depth"], axis=0)
    calib = json.loads(str(z["calib_json"])) if "calib_json" in z else load_calibration()
    roi = tuple(int(t) for t in args.roi.split(",")) if args.roi else \
        (0, 0, depth.shape[1], depth.shape[0])

    mask, z_fg = find_target(depth, roi, calib)
    steps = edge_steps(depth, mask)
    print("四边深度台阶 " + "  ".join(f"{k}{v:.0f}mm" for k, v in steps.items())
          + "（<40 mm 说明那条边与背景共面，边界可能靠不住）")
    w, h, w10, w90, h10, h90, nw, nh = measure(depth, mask, calib)
    tw, th = (float(t) for t in args.truth.lower().split("x"))

    label = f" [{args.label}]" if args.label else ""
    print(f"\n=== 尺寸误差{label} ===")
    print(f"宽 {w:7.1f} / 真值 {tw:.1f}  →  {w - tw:+6.1f} mm ({(w / tw - 1) * 100:+.2f}%)   "
          f"逐行 10–90% 分位 {w10:.1f}–{w90:.1f}（{nw} 行）")
    print(f"高 {h:7.1f} / 真值 {th:.1f}  →  {h - th:+6.1f} mm ({(h / th - 1) * 100:+.2f}%)   "
          f"逐列 10–90% 分位 {h10:.1f}–{h90:.1f}（{nh} 列）")
    print(f"纸面深度中位 {z_fg:.0f} mm；" +
          ("边缘像素越界或圆角会抬高尺寸，分位区间宽说明纸边确实不平" if (w90 - w10) > 3 or (h90 - h10) > 3
           else "逐行/逐列一致性良好"))
    if args.png:
        save_vis(depth, mask, args.png)
        print(f"核对图 {args.png}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
