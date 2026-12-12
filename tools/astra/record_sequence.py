"""采一段连续 RGB-D 序列，存成 TUM 格式供 RTAB-Map 里程计使用。

为什么需要这个（与 capture.py 的区别）
------------------------------------
capture.py 的 --rgb 只抓"一张"彩色配一叠深度，是静态测量用的。里程计要的是
连续成对帧：深度连续取 + 彩色连续取 + 按时间配对。本模块做这件事。

已知约束（实测）
----------------
1. SDK 报 "Current device does not support frame sync"：深度走 SDK v1（PID_060F），
   彩色走独立 UVC（PID_050F），两条 USB 流无硬件同步。
2. 用采集进程的 time.perf_counter() 给两流各自打 stamp（同一时钟域，可比）。
   不用 SDK 的 timestamp_us（设备时钟）和 UVC 的时间（另一套），两者不同源。
3. 深度流出图相对彩色是水平镜像的，落盘前翻回来（见 ASTRA_CAMERA.md）。
4. 深度是 mm（uint16），TUM 格式是 1/5000（uint16，5000=1m）→ 存时 ×5。
5. 相机内参：depth fx=577.9 / color fx=544.3（pc/calibration/astra_pro_plus_060F.json），
   与 TUM 的 517.3 不同，RTAB-Map 会从序列目录的 calib.yaml 读。

用法
----
    python tools/astra/record_sequence.py --out A:/tmp/seq_own --seconds 12
    # 车由另一个进程驱动（demo_drive.py），本模块只管采集
"""
from __future__ import annotations

import argparse
import json
import os
import queue
import sys
import threading
import time

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from camera import Astra, load_calibration  # noqa: E402

TUM_DEPTH_SCALE = 5.0  # 1mm -> 5 units (TUM: 5000 units = 1m)


def depth_worker(cam, q, stop, stats):
    """连续取深度帧，每帧打 perf_counter stamp。"""
    while not stop.is_set():
        frames = cam.depth_frames(1, timeout_ms=1000)
        if not frames:
            time.sleep(0.005)
            continue
        f = frames[0]
        stamp = time.perf_counter()
        d = f["depth"][:, ::-1]  # 水平翻回彩色坐标系
        q.put(("depth", stamp, d, f["index"]))
        stats["depth"] += 1


def color_worker(cap, q, stop, stats):
    """连续取彩色帧，每帧打 perf_counter stamp。"""
    while not stop.is_set():
        ok, frame = cap.read()
        if not ok or frame is None:
            time.sleep(0.005)
            continue
        stamp = time.perf_counter()
        q.put(("color", stamp, frame, None))
        stats["color"] += 1


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True, help="输出目录（TUM 格式：rgb/ depth/ rgb.txt depth.txt）")
    ap.add_argument("--seconds", type=float, default=12.0, help="采集时长")
    ap.add_argument("--rgb-index", type=int, default=0, help="UVC 彩色设备索引")
    ap.add_argument("--max-diff", type=float, default=0.02, help="配对最大时间差（秒），TUM 标准 0.02")
    args = ap.parse_args()

    calib = load_calibration()
    c = calib["color"]
    w, h = c["width"], c["height"]

    os.makedirs(os.path.join(args.out, "rgb"), exist_ok=True)
    os.makedirs(os.path.join(args.out, "depth"), exist_ok=True)

    cap = cv2.VideoCapture(args.rgb_index, cv2.CAP_DSHOW)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
    if not cap.isOpened():
        print("[FAIL] 彩色 UVC 打不开")
        return 1

    stop = threading.Event()
    q = queue.Queue()
    stats = {"depth": 0, "color": 0}

    print(f"采集 {args.seconds}s → {args.out}")
    with Astra.open() as cam:
        td = threading.Thread(target=depth_worker, args=(cam, q, stop, stats), daemon=True)
        tc = threading.Thread(target=color_worker, args=(cap, q, stop, stats), daemon=True)
        td.start()
        tc.start()

        # 缓冲两流最新帧，按 stamp 最近邻配对
        latest = {"depth": None, "color": None}
        pairs = []
        t0 = time.perf_counter()
        while time.perf_counter() - t0 < args.seconds:
            try:
                kind, stamp, data, idx = q.get(timeout=0.1)
            except queue.Empty:
                continue
            latest[kind] = (stamp, data, idx)
            d, cframe = latest["depth"], latest["color"]
            if d is None or cframe is None:
                continue
            if abs(d[0] - cframe[0]) <= args.max_diff:
                ts = (d[0] + cframe[0]) / 2.0 - t0  # 序列起点归零，秒
                pairs.append((ts, d[1], cframe[1], d[2]))
                latest["depth"] = None
                latest["color"] = None

        stop.set()
        td.join(timeout=2)
        tc.join(timeout=2)
    cap.release()

    # 落盘 TUM 格式
    lines_rgb, lines_depth = [], []
    for i, (ts, depth, rgb, idx) in enumerate(pairs):
        name = f"{ts:.6f}"
        rgb_path = f"rgb/{name}.png"
        dep_path = f"depth/{name}.png"
        cv2.imwrite(os.path.join(args.out, rgb_path), rgb)
        dep_tum = np.round(depth.astype(np.float32) * TUM_DEPTH_SCALE).astype(np.uint16)
        cv2.imwrite(os.path.join(args.out, dep_path), dep_tum)
        lines_rgb.append(f"{ts:.6f} {rgb_path}\n")
        lines_depth.append(f"{ts:.6f} {dep_path}\n")

    with open(os.path.join(args.out, "rgb.txt"), "w", encoding="ascii") as f:
        f.writelines(lines_rgb)
    with open(os.path.join(args.out, "depth.txt"), "w", encoding="ascii") as f:
        f.writelines(lines_depth)

    # 写 calib.yaml（RTAB-Map 从序列目录读；local_transform 是相机光轴系，depth 与 color 同源）
    d = calib["depth"]
    fx, fy, cx, cy = d["fx"], d["fy"], d["cx"], d["cy"]
    calib_yaml = f"""%YAML:1.0
---
camera_name: astra_pro_plus_060F
image_width: {w}
image_height: {h}
camera_matrix:
   rows: 3
   cols: 3
   data: [ {fx:.6f}, 0., {cx:.6f}, 0., {fy:.6f}, {cy:.6f}, 0., 0., 1. ]
local_transform:
   rows: 3
   cols: 4
   data: [ 0., 0., 1., 0., -1., 0., 0., 0., 0., -1., 0., 0. ]
"""
    with open(os.path.join(args.out, "calib.yaml"), "w", encoding="ascii") as f:
        f.write(calib_yaml)

    span = pairs[-1][0] - pairs[0][0] if len(pairs) > 1 else 0
    print(f"深度帧 {stats['depth']}  彩色帧 {stats['color']}  配对 {len(pairs)}  跨度 {span:.2f}s")
    if span > 0:
        print(f"配对帧率 {len(pairs)/span:.1f} fps")
    if len(pairs) < 10:
        print("[WARN] 配对帧太少，里程计可能跑不出结果")
    return 0


if __name__ == "__main__":
    sys.exit(main())
