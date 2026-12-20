"""生成镂空棋盘格标定板 STL —— 单色黑色 PETG 打印，白格镂空透出白纸。

思路（项目主人提出）：只有黑色材料也能做棋盘格——黑 PETG 当黑格，白格透出白纸当白格。
用 RGB 直接检测角点（findChessboardCorners），不依赖深度，
可在 0.3~0.5m 真实工作距离标定，绕开 Astra <0.6m 无深度的约束。

结构（经合成角点检测 + 连通性实测，见工作日志 2026-12-20）：
- 黑格实心方块 (i+j)%2==0，内角交汇点加 bridge 宽黑块把对角黑格连成一整块；
  单独摆放方块+桥的简单做法会留下非流形边（水密 FAIL、连通块 10），不能用。
  改为把黑格+桥栅格化成占据图，追踪外轮廓后挤出成板 -> 单连通、水密。
- bridge 物理 6mm -> 0.4m 处约 8px：角点检测 PASS；>=16px(约12mm) FAIL，留余量。
- 「黑细框+白孔」整块板实测 FAIL（黑框是连续网格线，非棋盘格），不用。
- 外围细边框 3mm：加固 1mm 薄层边缘（最外圈白格镂空、仅对角桥连，边缘脆弱）；
  实测贴边框/留隙框在正视+噪声+透视下角点检测均 20/20，不影响检测。

用法：
    python -B -X utf8 tools/astra/fixture/make_hole_grid.py
    # 参数：--grid 4 --cell 40 --bridge 6 --border 3 --plate-t 1 --res 1 --out xxx.stl
"""
from __future__ import annotations

import argparse
import os
import struct
from collections import deque

import numpy as np


def _tri(a, b, c) -> bytes:
    a, b, c = np.asarray(a), np.asarray(b), np.asarray(c)
    n = np.cross(b - a, c - a)
    ln = float(np.linalg.norm(n))
    n = n / ln if ln > 0 else n
    return struct.pack("<12fH",
                       float(n[0]), float(n[1]), float(n[2]),
                       float(a[0]), float(a[1]), float(a[2]),
                       float(b[0]), float(b[1]), float(b[2]),
                       float(c[0]), float(c[1]), float(c[2]), 0)


def occupancy(grid: int, cell: float, bridge: float, border: float, res: int) -> np.ndarray:
    """栅格化黑格+桥+外围边框为布尔占据图（行=y, 列=x）。"""
    span = int(grid * cell * res)
    b = int(border * res)
    W = span + 2 * b
    occ = np.zeros((W, W), bool)
    # 外围细边框：加固薄层边缘（一整圈）
    occ[:b, :] = True
    occ[-b:, :] = True
    occ[:, :b] = True
    occ[:, -b:] = True
    # 黑格相对棋盘原点平移 b
    for i in range(grid):
        for j in range(grid):
            if (i + j) % 2 == 0:
                x0, y0 = b + int(i * cell * res), b + int(j * cell * res)
                L = int(cell * res)
                occ[x0:x0 + L, y0:y0 + L] = True
    h = int(bridge / 2.0 * res)
    for i in range(1, grid):
        for j in range(1, grid):
            cx, cy = b + int(i * cell * res), b + int(j * cell * res)
            occ[cx - h:cx + h, cy - h:cy + h] = True
    return occ


def build(grid, cell, bridge, border, pt, res):
    """占据体素挤出：每个占据体素输出上下表面 + 暴露侧壁。
    体素网格天然流形，保证水密（每条边恰 2 面）与连通（占据区单连通）。"""
    occ = occupancy(grid, cell, bridge, border, res)
    H, W = occ.shape
    total = grid * cell + 2 * border
    scale = total / W  # mm per voxel
    tris = []
    P = lambda x, y, z: (x * scale, y * scale, z)
    for x in range(W):
        for y in range(H):
            if not occ[x, y]:
                continue
            # 顶面 (z=pt, +z)
            tris.append(_tri(P(x, y, pt), P(x + 1, y, pt), P(x + 1, y + 1, pt)))
            tris.append(_tri(P(x, y, pt), P(x + 1, y + 1, pt), P(x, y + 1, pt)))
            # 底面 (z=0, -z)
            tris.append(_tri(P(x, y, 0), P(x + 1, y + 1, 0), P(x + 1, y, 0)))
            tris.append(_tri(P(x, y, 0), P(x, y + 1, 0), P(x + 1, y + 1, 0)))
            # 侧壁：仅当邻格为空才输出（相邻体素共享面不输出 -> 内部无冗余面）
            if x == 0 or not occ[x - 1, y]:
                tris.append(_tri(P(x, y, 0), P(x, y + 1, 0), P(x, y + 1, pt)))
                tris.append(_tri(P(x, y, 0), P(x, y + 1, pt), P(x, y, pt)))
            if x == W - 1 or not occ[x + 1, y]:
                tris.append(_tri(P(x + 1, y + 1, 0), P(x + 1, y, 0), P(x + 1, y, pt)))
                tris.append(_tri(P(x + 1, y + 1, 0), P(x + 1, y, pt), P(x + 1, y + 1, pt)))
            if y == 0 or not occ[x, y - 1]:
                tris.append(_tri(P(x + 1, y, 0), P(x, y, 0), P(x, y, pt)))
                tris.append(_tri(P(x + 1, y, 0), P(x, y, pt), P(x + 1, y, pt)))
            if y == H - 1 or not occ[x, y + 1]:
                tris.append(_tri(P(x, y + 1, 0), P(x + 1, y + 1, 0), P(x + 1, y + 1, pt)))
                tris.append(_tri(P(x, y + 1, 0), P(x + 1, y + 1, pt), P(x, y + 1, pt)))
    return tris, (total, total, pt)


def main() -> int:
    ap = argparse.ArgumentParser(description="生成镂空棋盘格标定板（黑 PETG + 白纸背板，整块连通水密）")
    ap.add_argument("--grid", type=int, default=4)
    ap.add_argument("--cell", type=float, default=40.0)
    ap.add_argument("--bridge", type=float, default=6.0)
    ap.add_argument("--border", type=float, default=3.0, help="外围细边框 mm；加固薄层边缘，不影响角点检测")
    ap.add_argument("--plate-t", type=float, default=1.0, help="薄层板厚 mm；0.2mm 层高约 5 层，够硬且省料")
    ap.add_argument("--res", type=int, default=1, help="每 mm 栅格数；1mm 精度足够且面数可控（约 5.4 万面）")
    ap.add_argument("--out", default=os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                                  "hole_grid_4x4.stl"))
    a = ap.parse_args()
    if a.bridge > 9.0:
        raise SystemExit("bridge >9mm 在 0.4m 处角点检测会 FAIL，请 <=9")

    tris, ext = build(a.grid, a.cell, a.bridge, a.border, a.plate_t, a.res)
    header = b"hole-grid chessboard connected watertight black PETG".ljust(80, b"\0")
    with open(a.out, "wb") as f:
        f.write(header)
        f.write(struct.pack("<I", len(tris)))
        for t in tris:
            f.write(t)

    print(f"已写入 {a.out}")
    print(f"  三角面 {len(tris)}  包围盒 {ext[0]:.0f}x{ext[1]:.0f}x{ext[2]:.0f} mm")
    print(f"  棋盘格 {a.grid}x{a.grid}（内角点 {a.grid - 1}x{a.grid - 1}），格距 {a.cell:.1f} mm")
    print(f"  对角连接桥 {a.bridge:.1f} mm，外围边框 {a.border:.1f} mm，整块连通，背面贴白纸当白格")
    print("  0.4m 处格子约 54px、桥约 8px（角点检测 PASS 区间）")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
