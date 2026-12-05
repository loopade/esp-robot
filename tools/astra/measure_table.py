"""任务 F 误差表：把四角 × 三档的采集汇总成一张表。

每格连采 ≥3 帧，脚本对每帧独立测双凸台中心距，取均值和标准差。
格子定义与文件清单写在 manifest.json（放采集目录，不入库）；格式见下方 DEFAULT。

    python tools/astra/measure_table.py --manifest .workbuddy/tmp/astra-check/manifest.json

为什么要均值而不是单帧：0.7 m 处凸台直径只占 23 px，±1 px 边缘混合就是 ±4%
的单次散布；八帧实测均值收敛到 0.63%，单帧做不到 0.3%。每格必须采 ≥3 帧。
"""
from __future__ import annotations

import argparse
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from camera import load_calibration  # noqa: E402
from spacing_check import find_posts, shape_stats  # noqa: E402

DEFAULT = {
    "truth": 99.95,
    "bar": 29.84,
    "positions": ["center", "left-top", "right-top", "left-bottom", "right-bottom"],
    "distances": ["0.7m", "1.2m", "2.0m"],
    "entries": [],     # {"pos": "center", "dist": "0.7m", "files": ["dp_r1.npz", ...]}
}


def measure_one(path: str, calib: dict, bar: float,
                roi: tuple[int, int, int, int] | None = None) -> tuple[float, float, float]:
    """返回 (中心距 mm, 顶面等效直径 mm 的均值, 两凸台深度差 mm)。

    roi 可选：边缘档全图搜索会被背景假圆干扰，用已验证的锚点窗口锁定。
    """
    data = np.load(path)
    depth = np.median(data["depth"], axis=0).astype(np.float32)
    if roi is None:
        roi = (0, 0, depth.shape[1], depth.shape[0])
    posts = find_posts(depth, bar, calib, roi)
    posts.sort(key=lambda p: p["u"])
    c = calib["depth"]
    # 与 spacing_check.py 一致：用 refine_top_centroid 的加权质心，不用 core
    # mask 的像素平均。1.2 m 处 core 被深度量化黏连撑偏，会把 −0.1% 测成 −4%。
    pts = [np.array([
        (p["u"] - c["cx"]) * p["z"] / c["fx"],
        (p["v"] - c["cy"]) * p["z"] / c["fy"],
        p["z"],
    ]) for p in posts]
    d = float(np.linalg.norm(pts[0] - pts[1]))
    # 判据用 find_posts 的顶面 z，不用三维点云质心的 z：后者在坏帧上会把
    # 错抓的背景与真凸台平均，反而洗掉深度差（r4 错帧 152mm → 质心 1.8mm）。
    dz = abs(float(posts[0]["z"] - posts[1]["z"]))
    dm = [shape_stats(p["core"], p["z"], c["fx"], c["fy"])[0] for p in posts]
    # refine 质心偏移超顶面半径 20%：权重窗口抓偏（r4 dv=5.32 px），
    # 深度差自检抓不到。返回负数 dz 让主循环按坏帧剔除。
    r_px = 0.5 * bar * np.sqrt(c["fx"] * c["fy"]) / np.mean([p["z"] for p in posts])
    z_mean = np.mean([p["z"] for p in posts])
    lim = 0.30 if z_mean > 900 else 0.20   # 1.2 m 边缘固有偏移 22~25%，放宽
    if any(np.hypot(p["u"] - p["u_raw"], p["v"] - p["v_raw"]) > lim * r_px
           for p in posts):
        dz = float("inf")
    return d, float(np.nanmean(dm)), dz


def main() -> int:
    ap = argparse.ArgumentParser(description="任务 F 双凸台误差表")
    ap.add_argument("--manifest", required=True)
    args = ap.parse_args()

    with open(args.manifest, encoding="utf-8") as fh:
        mf = json.load(fh)
    root = os.path.dirname(os.path.abspath(args.manifest))
    calib = load_calibration()
    truth, bar = mf.get("truth", DEFAULT["truth"]), mf.get("bar", DEFAULT["bar"])
    positions, distances = mf["positions"], mf["distances"]
    cells = {}
    rois = {}
    for e in mf["entries"]:
        cells[(e["pos"], e["dist"])] = e["files"]
        if "roi" in e:
            rois[(e["pos"], e["dist"])] = tuple(int(v) for v in e["roi"].split(","))

    print(f"标定 {calib.get('calibration_id')}  真值 {truth:.2f} mm  "
          f"凸台直径 {bar:.2f} mm\n")
    cell_w = 32
    print(f"{'位置':<14}" + "".join(f"{d:>{cell_w}}" for d in distances))
    print("-" * (14 + cell_w * len(distances)))
    for pos in positions:
        row = f"{pos:<14}"
        for dist in distances:
            files = cells.get((pos, dist), [])
            if not files:
                row += f"{'—':>{cell_w}}"
                continue
            vals, dzs, bad = [], [], 0
            roi = rois.get((pos, dist))
            for fn in files:
                d, dm, dz = measure_one(os.path.join(root, fn), calib, bar, roi)
                # 单帧深度差>3mm：识别错帧（如抓到背景）或该帧靶标歪了。
                # 逐帧剔除，不能让它混进均值——坏帧常因巧合算出「看着正常」的数。
                if dz > 3.0:
                    bad += 1
                    continue
                vals.append(d)
                dzs.append(dz)
            a = np.array(vals)
            if len(a) == 0:
                row += f"{'全坏帧':>{cell_w}}"
                continue
            mean, sd = a.mean(), a.std(ddof=1) if len(a) > 1 else 0.0
            err = (mean - truth) / truth * 100
            flag = f" -{bad}bad" if bad else ""
            cell = f"{mean:.2f}±{sd:.2f} ({err:+.2f}%) n={len(a)}{flag}"
            row += f"{cell:>{cell_w}}"
        print(row)

    print("\n标注：— 未采；± 为逐帧标准差；-Nbad 有 N 帧深度差>3mm（识别错或靶标歪），"
          "已逐帧剔除。整格都坏说明靶标没摆平，须重摆重采")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
