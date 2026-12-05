"""用「双凸台靶标」验证深度尺寸精度（任务 F 第一层）。

与 size_check.py 的分工
-----------------------
size_check 量矩形靶标的**外轮廓边长**（找边界，取极值）；本脚本量两个凸台**顶面
质心的三维间距**（取平均）。为什么后者更稳：边缘取极值时，深度图边缘那一两个
像素的混合带直接进结果；质心是全局平均，同一圈混合带在两侧对称抵消。

为什么不再用 A4 纸（2026-12-05 定论）
------------------------------------
ISO 216 对 150~600 mm 档的裁切公差是 ±2.0 mm，A4 的 210×297 正落在该档，所以
「纸宽 210」自带 ±0.95% 的不确定度，比要验证的 0.3% 还大。再加上纸每次上支撑
形状都变，四角测试的前提「同一块物理靶标」不成立。

为什么不用「画面里最近的像素」定位凸台
------------------------------------
两个 Ø30 凸台在 0.7 m 处只占 0.33% 的像素，分位到 2% 就落到底板上了，会把整片
板面当成一个"块"（合数据上就是这样被抓到，直径算出 776 mm）。改成沿深度方向
以 3 mm 步长扫描，并用卡尺直径反推的**面积上限**排除大平面，用二阶矩长短轴比
排除长条（门框、桌沿）。

真值从卡尺来
------------
靶标由 tools/astra/fixture/make_target.py 生成 STL，打印后**必须用卡尺实测**：
外距 L_out（两凸台外侧，外卡爪）、内距 L_in（内侧，内卡爪）、直径 D。
中心距两条路径互相校验：
    c1 = L_out − D            （要求 D 恰好等于两凸台的平均直径）
    c2 = (L_out + L_in) / 2
c2 是**几何恒等式**：L_out = C + (D1+D2)/2、L_in = C − (D1+D2)/2，相加即得
2C，与两凸台是否等径无关。c1 只在 D = (D1+D2)/2 时成立，而卡尺只量了一个
凸台。所以同时给了 --outer 与 --inner 时真值取 c2，c1 降为交叉校验；
两者相差 >0.2 mm 就是某处量错了（或两凸台直径不等），先不要比误差。
实测例（2026-12-05，名义 100）：c2 = 99.95、c1 = 100.00，差 0.05 mm —— 说明
所量凸台比两凸台平均直径小 0.05 mm，不是量错。

坐标约定
--------
npz 里的深度已由 capture.py 翻回彩色系（depth_in_color_frame）。这里沿用
size_check 的反投（直接用 calib["depth"] 的主点）。整体镜像对**两点距离**没有
影响，所以尺寸结论成立；将来要做投影到彩色，才需要另补符号。

用法
----
    python tools/astra/spacing_check.py --npz x.npz --outer 130.4 --inner 70.3 \\
        --bar 30.1 --label 0.7m-左上
"""

import argparse
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from camera import load_calibration  # noqa: E402

TOL_TOP = 6.0        # 顶面判定：与扫描深度差 6 mm 内（凸台高 12 mm，留一半余量）
TOL_CORE = 3.5       # 顶面收紧：再按块内中位深度切一圈，去掉侧壁斜坡与边缘混合
MIN_AREA = 40        # 0.7 m 处 Ø30 约 480 px，2.0 m 处约 59 px
STEP_MM = 3.0        # 沿深度扫描的步长；必须小于凸台高度的一半
SCAN_SPAN = 150.0    # 最多在最近端往深处扫多远
MAX_ELLIPT = 1.25    # 长短轴比上限。实测真凸台顶面 1.03~1.18，板面上的假圆 1.38
MIN_Z = 300.0        # 扫描下限。不能从「全图最浅」起：地板等近处大平面会占掉分位数
MAX_Z = 3000.0       # 扫描上限，2 m 档留余量
# 扫描起点固定的代价：3 mm 步长在不同深度上切到顶面边缘的相位不同，质心有
# 0.3~0.6 mm 的抖动（合成数据实测）。这是算法的噪声地板，不是靶标或相机的问题。


def shape_stats(mask: np.ndarray, z: float, fx: float, fy: float):
    """顶面像素的二阶中心矩 → (等效直径 mm, 长短轴比)。均匀圆盘 λ = r²/4。"""
    ys, xs = np.nonzero(mask)
    if xs.size < 8:
        return float("nan"), float("inf")
    u = xs.astype(np.float64) - xs.mean()
    v = ys.astype(np.float64) - ys.mean()
    cuu, cvv, cuv = (u * u).mean(), (v * v).mean(), (u * v).mean()
    mid, rad = (cuu + cvv) / 2.0, np.sqrt(((cuu - cvv) / 2.0) ** 2 + cuv ** 2)
    l1, l2 = mid + rad, mid - rad
    if l2 <= 0:
        return float("nan"), float("inf")
    d_px = 4.0 * np.sqrt(np.sqrt(l1 * l2))
    return float(d_px * z / np.sqrt(fx * fy)), float(np.sqrt(l1 / l2))


def refine_top_centroid(sub: np.ndarray, u0: float, v0: float, z0: float,
                        bar: float, fx: float, fy: float):
    """在初始质心周围开固定窗口，用「比底板近多少」做权重重算顶面质心。

    自适应 mask（|z−z_med|<=TOL_CORE）在边缘混合带上会左右不对称：实测横放时
    右凸台 D_moment 被撑到 35~39 mm（卡尺 29.84），质心跟着偏。固定窗口 + 深度
    加权让侧壁斜坡只占小权重，且窗口半径由物理直径定，不随阈值相位乱跳。
    返回 (u, v, z, 窗口有效权重和)。
    """
    h, w = sub.shape
    yy, xx = np.mgrid[0:h, 0:w]
    r = 0.5 * bar * np.sqrt(fx * fy) / z0      # 顶面物理半径 → 像素
    r_in, r_out = 0.75 * r, 1.15 * r
    d2 = (xx - u0) ** 2 + (yy - v0) ** 2
    win = d2 <= r_out ** 2
    ring = win & (d2 >= r_in ** 2) & (sub > 0)
    if ring.sum() < 12:
        return u0, v0, z0, 0.0
    bg = float(np.median(sub[ring]))           # 底板附近深度作基准
    weights = np.clip(bg - sub, 0, None)       # 顶面比底板近 → 权重高
    weights[(~win) | (sub <= 0)] = 0.0
    tot = float(weights.sum())
    if tot <= 0:
        return u0, v0, z0, 0.0
    # z 仍返回 z0（扫描得到的原始顶面深度），不用加权深度：权重 bg−sub 会让
    # 浅的侧壁斜坡拿高权重，把 z 系统性拉浅 1~5 mm（实测 0.7 m 拉浅 ~2 mm、
    # 1.2 m ~5 mm），直接污染反投的 X/Y 尺度。质心用加权、深度用原始值。
    return (float((xx * weights).sum() / tot), float((yy * weights).sum() / tot),
            float(z0), tot)


def find_posts(depth: np.ndarray, bar: float, calib: dict, roi):
    """沿深度扫描找两个凸台顶面。第二块用自适应深度，斜看时两凸台可差几十毫米。

    扫描范围必须覆盖全量程，不能从「画面最浅处」起：实测中地板被 SDK 报成
    367 mm 且占了 72% 有效像素，0.05% 分位就落在地板上，714/717 mm 的凸台
    被整体跳过。筛选靠的是「直径≈卡尺值 + 圆度≈1 + 面积上限」，不是「最近」。
    """
    x0, y0, x1, y1 = roi
    sub = depth[y0:y1, x0:x1]
    valid = sub > 0
    c = calib["depth"]
    f = float(np.sqrt(c["fx"] * c["fy"]))
    used = np.zeros_like(valid, np.uint8)
    posts = []

    for _ in range(2):
        rem = valid & (used == 0)
        if rem.sum() < MIN_AREA:
            break
        block = None
        z_stop = min(float(np.max(sub[rem])), MAX_Z)
        z = MIN_Z
        best, best_a, best_lab = None, 0, None
        while z <= z_stop:
            d_px = bar * z / f
            max_area = 3.0 * np.pi * (d_px / 2.0) ** 2 + 150.0
            cand = (rem & (np.abs(sub - z) <= TOL_TOP)).astype(np.uint8)
            cand = cv2.morphologyEx(cand, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
            n, lab, stats, _ = cv2.connectedComponentsWithStats(cand, 8)
            for i in range(1, n):
                a = int(stats[i, cv2.CC_STAT_AREA])
                if not (MIN_AREA <= a <= max_area) or a <= best_a:
                    continue
                dm, ratio = shape_stats(lab == i, z, c["fx"], c["fy"])
                # 面积上限在大深度下会放到上万 px，整片墙都能进来。真正区分
                # 凸台和墙/板的是「物理直径≈卡尺值」：墙在任意深度下都不会
                # 恰好是 Ø30 的圆。这一步不能省。
                if not (0.55 * bar <= dm <= 1.60 * bar) or ratio > MAX_ELLIPT:
                    continue
                best, best_a, best_lab = i, a, lab.copy()
            z += STEP_MM
        if best_lab is not None:
            block = best_lab == best
        else:
            break

        z_med = float(np.median(sub[block]))
        core = block & (np.abs(sub - z_med) <= TOL_CORE)
        if core.sum() < 0.35 * block.sum():           # 顶面被切得太多，退回整块
            core = block
        ys, xs = np.nonzero(core)
        u_raw, v_raw = float(xs.mean()), float(ys.mean())
        u, v, z, wsum = refine_top_centroid(sub, u_raw, v_raw, z_med,
                                            bar, c["fx"], c["fy"])
        posts.append({
            "u": u + x0,
            "v": v + y0,
            "z": z,
            "u_raw": u_raw + x0,
            "v_raw": v_raw + y0,
            "z_raw": z_med,
            "n_block": int(block.sum()),
            "n_core": int(core.sum()),
            "wsum": wsum,
            "core": core,
            "rms": float(np.std(sub[core])),
        })
        used = (cv2.dilate(block.astype(np.uint8), np.ones((11, 11), np.uint8)) > 0).astype(np.uint8)

    if len(posts) < 2:
        raise RuntimeError(
            f"只找到 {len(posts)} 个凸台顶面。检查：①靶标是否比周围近 40 mm 以上；"
            f"②两个凸台是否都完整在画面内；③画面里有没有更近的东西（手、书堆前沿）"
            f"抢占了扫描起点；④--bar 是否填了实测直径（面积上限靠它算）。")
    return posts


def main() -> int:
    ap = argparse.ArgumentParser(description="双凸台靶标深度尺寸验证")
    ap.add_argument("--npz", required=True)
    ap.add_argument("--outer", type=float, required=True, help="外距 mm（卡尺外卡爪实测）")
    ap.add_argument("--inner", type=float, help="内距 mm（卡尺内卡爪实测，用于交叉校验）")
    ap.add_argument("--bar", type=float, required=True, help="凸台直径 mm（卡尺实测）")
    ap.add_argument("--truth", type=float, help="直接给中心距真值，跳过外距/直径推算")
    ap.add_argument("--label", default="")
    ap.add_argument("--roi", default="", help="x0,y0,x1,y1，默认全图")
    ap.add_argument("--png", help="输出标注图")
    args = ap.parse_args()

    calib = load_calibration()
    c = calib["depth"]

    data = np.load(args.npz)
    depth = np.median(data["depth"], axis=0).astype(np.float32)
    H, W = depth.shape
    roi = tuple(int(v) for v in args.roi.split(",")) if args.roi else (0, 0, W, H)
    x0, y0, _, _ = roi

    try:
        posts = find_posts(depth, args.bar, calib, roi)
    except RuntimeError as e:
        print(f"错误：{e}")
        return 1
    posts.sort(key=lambda p: p["u"])

    # 距离用 refine_top_centroid 的加权质心，不用 core mask 的像素平均：
    # 1.2 m 处两凸台间距只 54 px、顶面直径 16 px，深度量化把相邻台阶黏成
    # 一片时 core 会被撑偏（实测 D_moment 42.5 vs 卡尺 29.84，距离 −4.2%）。
    # 固定窗口 + 深度加权的质心把侧壁低权重压掉，同样帧给 −0.1%。
    pts = []
    for p in posts:
        pts.append(np.array([
            (p["u"] - c["cx"]) * p["z"] / c["fx"],
            (p["v"] - c["cy"]) * p["z"] / c["fy"],
            p["z"],
        ]))
    stats = [shape_stats(p["core"], p["z"], c["fx"], c["fy"]) for p in posts]

    dist = float(np.linalg.norm(pts[0] - pts[1]))
    px_dist = float(abs(posts[0]["u"] - posts[1]["u"]))

    if args.truth:
        truth, src, alt = args.truth, "命令行 --truth", None
    elif args.inner:
        truth, src = (args.outer + args.inner) / 2.0, "(外距+内距)/2"
        alt = (args.outer - args.bar, "外距−直径")
    else:
        truth, src, alt = args.outer - args.bar, "外距−直径", None
    err = dist - truth
    rel = err / truth * 100.0

    print(f"靶标 {args.label or os.path.basename(args.npz)}  "
          f"深度中位 {np.median(depth[depth > 0]):.0f} mm  有效 {(depth > 0).mean() * 100:.1f}%")
    print(f"{'':<4}{'质心(u,v)':>16}{'深度':>7}{'顶面px':>8}{'D_moment':>10}{'圆度':>7}{'平面RMS':>9}")
    for name, p, (dm, ratio) in zip(("左", "右"), posts, stats):
        print(f"{name:<4}{p['u']:7.1f},{p['v']:6.1f}{p['z']:7.0f}{p['n_core']:8d}"
              f"{dm:10.1f}{ratio:7.2f}{p['rms']:9.2f}")

    dz = abs(pts[0][2] - pts[1][2])
    print(f"\n像素间距 {px_dist:.1f} px   三维中心距 {dist:.2f} mm")
    print(f"卡尺真值 {truth:.2f} mm（{src}）  误差 {err:+.2f} mm（{rel:+.2f}%）")
    if dz > 3.0:
        print(f"⚠ 两凸台深度差 {dz:.1f} mm（>3）—— 靶标没摆平/斜对相机，"
              f"三维距离会被姿态污染，这格不要记入传感器误差表，请重新摆正再采")

    if alt is not None:
        gap = abs(alt[0] - truth)
        print(f"交叉校验 {alt[1]} = {alt[0]:.2f} mm，与真值差 {gap:.2f} mm"
              + ("  ← >0.2 mm，某处量错了，先别看误差" if gap > 0.2 else "  正常"))

    # 直径只作参考，不作严格判据：深度边缘混合是双向的（正对时外扩、斜放时内缩），
    # 实测同一帧两种阈值能差 8 mm。致命错认（抓到整片板面）在 find_posts 的
    # max_area 阶段已被挡掉；这里只拦量级错误。
    bad = [(n, dm) for n, (dm, _) in zip(("左", "右"), stats)
           if not (0.5 * args.bar < dm < 2.0 * args.bar)]
    for n, dm in bad:
        print(f"⚠ {n}凸台等效直径 {dm:.1f} mm，与卡尺 {args.bar:.1f} 不是同一量级 —— "
              "顶面识别不干净，此次间距不要采信")
    # refine 质心相对 raw 质心的偏移。正常 <1 px；超过顶面半径 20% 说明
    # 权重窗口抓到侧壁/背景（实测 r4 一个凸台 dv=5.32 px → 距离虚高 4.7 mm），
    # 深度差自检抓不到这种单帧失败。
    r_px = 0.5 * args.bar * np.sqrt(c["fx"] * c["fy"]) / np.mean([p["z"] for p in posts])
    z_mean = np.mean([p["z"] for p in posts])
    # 阈值按深度放宽：1.2 m 边缘处窗口加权的固有偏移就到 22~25%，方向稳定
    # （两凸台反向），不是抓偏；0.7 m 正常帧 <10%，r4 坏帧 45%。
    lim = 0.30 if z_mean > 900 else 0.20
    for n, p in zip(("左", "右"), posts):
        shift = np.hypot(p["u"] - p["u_raw"], p["v"] - p["v_raw"])
        if shift > lim * r_px:
            print(f"⚠ {n}凸台质心修正偏移 {shift:.2f} px（顶面半径 {r_px:.1f} px 的 "
                  f"{shift/r_px*100:.0f}%，阈值 {lim*100:.0f}%）—— "
                  "顶面权重窗口抓偏，此次间距不要采信")
    if not bad:
        if abs(rel) < 0.3:
            print("判定：<0.3%，这档可用")
        elif abs(rel) < 1.0:
            print("判定：0.3~1%，如实记入误差表（直径与圆度都正常，说明不是识别问题）")
        else:
            print("判定：>1%，先怀疑摆位/识别，别当成传感器误差")

    if args.png:
        d = depth.copy()
        ok = d > 0
        lo, hi = np.percentile(d[ok], [5, 95]) if ok.any() else (400, 1500)
        vis = cv2.applyColorMap((np.clip((d - lo) / max(hi - lo, 1), 0, 1) * 255).astype(np.uint8),
                                cv2.COLORMAP_TURBO)
        for p in posts:
            cv2.drawMarker(vis, (int(round(p["u"])), int(round(p["v"]))),
                           (255, 255, 255), cv2.MARKER_CROSS, 13, 1)
        cv2.line(vis, (int(posts[0]["u"]), int(posts[0]["v"])),
                 (int(posts[1]["u"]), int(posts[1]["v"])), (0, 255, 0), 1)
        cv2.putText(vis, f"{dist:.1f} vs {truth:.1f} ({rel:+.2f}%)", (8, 22),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1, cv2.LINE_AA)
        cv2.imwrite(args.png, vis)
        print(f"标注图 {args.png}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
