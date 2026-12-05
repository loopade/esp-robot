"""采一叠深度帧（可连同彩色）存成 npz，供离线测量与误差表复现。

    python tools/astra/capture.py --frames 30 --out A:/tmp/a4_70cm.npz --png A:/tmp/a4_70cm.png
    python tools/astra/capture.py --frames 30 --out ... --rgb            # 同时存一张彩色

npz 内容：depth (n,H,W) uint16 毫米、index (n,) uint64、timestamp_us (n,) uint64、
          rgb (H,W,3) uint8 BGR（仅 --rgb 时）、calibration_id 与 calib_json
          （采集时的标定全文，避免标定换了却对不上号）。

彩色走的是设备自己的 UVC 通道（PID 050F），与深度不同源、不同时：静态场景无所谓，
有运动时必须另做时间对齐。

深度落盘前已水平翻回彩色坐标系（流本身是镜像的），npz 里 `depth_in_color_frame` 为真。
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


def grab_rgb(index: int, width: int, height: int) -> np.ndarray | None:
    """从 UVC 抓一帧 BGR。尺寸必须与出厂彩色内参一致，否则内参不适用。"""
    try:
        import cv2
    except ImportError:
        print("（未装 opencv，跳过彩色）")
        return None
    cap = cv2.VideoCapture(index, cv2.CAP_DSHOW)
    if not cap.isOpened():
        print(f"[WARN] 打不开彩色设备 {index}，跳过")
        return None
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    frame = None
    for _ in range(5):          # 前几帧常是空的/曝光未稳定
        ok, f = cap.read()
        if ok:
            frame = f
    cap.release()
    if frame is None:
        print(f"[WARN] 彩色设备 {index} 没有出帧，跳过")
        return None
    if frame.shape[:2] != (height, width):
        print(f"[WARN] 彩色实际 {frame.shape[1]}x{frame.shape[0]}，与标定的 {width}x{height} 不符，"
              "内参不适用，请改 --rgb-size 或换设备")
    return frame


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--frames", type=int, default=30)
    ap.add_argument("--out", required=True)
    ap.add_argument("--png")
    ap.add_argument("--rgb", action="store_true", help="同时抓一张彩色存进 npz")
    ap.add_argument("--rgb-index", type=int, default=0, help="UVC 设备索引（本机 Pro Plus 彩色是 0）")
    args = ap.parse_args()

    with Astra.open() as cam:
        frames = cam.depth_frames(args.frames)
        calib = cam.calib

    if not frames:
        print("[FAIL] 一帧都没取到")
        return 1

    # 深度流出图相对彩色是水平镜像的（2026-12-05 实测，见 ASTRA_CAMERA.md）。
    # 镜像不只是「看着反了」：它把主点变成 (W-1)-cx，直接反投会让整片点云左右偏
    # 约 5.7 px，越靠边偏得越多。这里翻一次，落盘的深度就回到彩色/标定坐标系。
    depth = np.stack([f["depth"] for f in frames])[:, :, ::-1]
    idx = np.array([f["index"] for f in frames], dtype=np.uint64)
    ts = np.array([f["timestamp_us"] for f in frames], dtype=np.uint64)
    payload = {"depth": depth, "index": idx, "timestamp_us": ts,
               "depth_in_color_frame": True,
               "calibration_id": calib["calibration_id"], "calib_json": json.dumps(calib)}

    if args.rgb:
        c = calib["color"]
        rgb = grab_rgb(args.rgb_index, c["width"], c["height"])
        if rgb is not None:
            payload["rgb"] = rgb

    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    np.savez_compressed(args.out, **payload)

    valid = depth[depth > 0]
    med = int(np.median(valid)) if valid.size else 0
    gaps = np.diff(idx.astype(np.int64)) if idx.size > 1 else np.array([0])
    span = (ts[-1] - ts[0]) / 1e6 if ts.size > 1 else 0.0
    print(f"帧数 {len(frames)}  有效像素 {valid.size / depth.size * 100:.1f}%  中位深度 {med} mm")
    print(f"帧号步长 {sorted(set(gaps.tolist()))}  （>1 表示掉帧）")
    print(f"时间戳跨度 {span:.2f}s → {len(frames) / span:.1f} fps" if span else "时间戳跨度 0")
    if "rgb" in payload:
        print(f"彩色 {payload['rgb'].shape[1]}x{payload['rgb'].shape[0]} BGR 已存")
    print(f"已写入 {args.out}")

    if args.png:
        save_png(np.median(depth, axis=0), args.png, calib)
        print(f"已写入 {args.png}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
