"""采一叠深度帧存成 npz，供离线测量与误差表复现。

    python tools/astra/capture.py --frames 30 --out A:/tmp/a4_70cm.npz
    python tools/astra/capture.py --frames 30 --out ... --png A:/tmp/a4_70cm.png

npz 内容：depth (n,H,W) uint16 毫米、index (n,) uint64、timestamp_us (n,) uint64、
          calibration_id 与 calib_json（采集时的标定全文，避免标定换了却对不上号）。
"""
from __future__ import annotations

import argparse
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from camera import Astra  # noqa: E402


def save_png(depth: np.ndarray, path: str, calib: dict):
    """按固定量程出灰度图，不用分位拉伸——拉伸会把平墙铺成彩虹，看结构会误判。"""
    try:
        import cv2
    except ImportError:
        print("（未装 opencv，跳过 png）")
        return
    d = depth.astype(np.float32)
    lo, hi = 400.0, 1500.0
    vis = np.clip((d - lo) / (hi - lo), 0, 1)
    vis[d == 0] = 0
    gray = (vis * 255).astype(np.uint8)
    cv2.imwrite(path, cv2.applyColorMap(gray, cv2.COLORMAP_TURBO))


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--frames", type=int, default=30)
    ap.add_argument("--out", required=True)
    ap.add_argument("--png")
    args = ap.parse_args()

    with Astra.open() as cam:
        frames = cam.depth_frames(args.frames)
        calib = cam.calib

    if not frames:
        print("[FAIL] 一帧都没取到")
        return 1

    depth = np.stack([f["depth"] for f in frames])
    idx = np.array([f["index"] for f in frames], dtype=np.uint64)
    ts = np.array([f["timestamp_us"] for f in frames], dtype=np.uint64)

    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    np.savez_compressed(
        args.out,
        depth=depth, index=idx, timestamp_us=ts,
        calibration_id=calib["calibration_id"], calib_json=json.dumps(calib),
    )

    valid = depth[depth > 0]
    med = int(np.median(valid)) if valid.size else 0
    gaps = np.diff(idx.astype(np.int64)) if idx.size > 1 else np.array([0])
    span = (ts[-1] - ts[0]) / 1e6 if ts.size > 1 else 0.0
    print(f"帧数 {len(frames)}  有效像素 {valid.size / depth.size * 100:.1f}%  中位深度 {med} mm")
    print(f"帧号步长 {sorted(set(gaps.tolist()))}  （>1 表示掉帧）")
    print(f"时间戳跨度 {span:.2f}s → {len(frames) / span:.1f} fps" if span else "时间戳跨度 0")
    print(f"已写入 {args.out}")

    if args.png:
        save_png(np.median(depth, axis=0), args.png, calib)
        print(f"已写入 {args.png}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
