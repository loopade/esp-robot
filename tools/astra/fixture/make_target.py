"""生成「双凸台靶标」STL——用来替代 A4 纸做深度尺寸验证。

为什么不是纸（2026-12-05）：
  ISO 216 对 150~600 mm 这一档的裁切公差是 ±2.0 mm，A4 的 210×297 正落在
  该档，所以「纸宽 210」本身就是 ±0.95% 的不确定度——比要验证的 0.3% 还大。
  加上纸每次上支撑形状都变，四角测试的前提「同一块物理靶标」不成立。

为什么是两个凸台而不是一块方板：
  找边界取的是极值，边缘任何一侧的深度混合带都直接进结果；质心是全局平均，
  混合带在两侧对称抵消。所以量「两个凸台顶面的三维中心距」，基线由卡尺
  实测，不确定度 0.05~0.1 mm（0.05~0.1% of 100 mm）。

为什么凸台高 12 mm：
  顶面与板面有 12 mm 台阶，深度图才能把顶面单独切出来。纸面平面拟合 RMS
  实测 1.9 mm，12 mm 是 6σ，够。再高就会在斜看时被圆柱侧壁遮挡。

打印：平躺、圆柱朝上、无需支撑；板 140×45 是窄长条，比方形板更不容易翘边。
顶层层数建议 ≥4，否则顶面走线有间隙，深度图上会出现小坑。

卡尺必须以成品实测为准，不要用这里的名义值。实测（2026-12-05，PLA）：
中心距 100 → 99.95（直线方向只缩 0.05%），但凸台直径 30 → 29.84（缩 0.53%）。
圆弧特征比直线特征缩得多，所以「外距−直径」算出来的中心距会偏大 0.05 mm，
真值要用 (外距+内距)/2 —— 那是几何恒等式，不含直径。
"""

import argparse
import os

import trimesh


def build(spacing: float, diameter: float, height: float,
          plate_l: float, plate_w: float, plate_t: float, sections: int) -> trimesh.Trimesh:
    r = diameter / 2.0
    if plate_l < spacing + diameter + 8.0:
        raise ValueError("底板太短：两端要各留 4 mm 以上余量，卡尺才卡得住外缘")
    if plate_w < diameter + 8.0:
        raise ValueError("底板太窄：宽度方向也要留 4 mm 以上")

    plate = trimesh.creation.box(extents=(plate_l, plate_w, plate_t))
    plate.apply_translation((0, 0, plate_t / 2.0))

    posts = []
    for x in (-spacing / 2.0, spacing / 2.0):
        # 圆柱从 z=0 一直伸到板面以上 height，与底板做并集时不留共面接缝
        c = trimesh.creation.cylinder(radius=r, height=plate_t + height, sections=sections)
        c.apply_translation((x, 0, (plate_t + height) / 2.0))
        posts.append(c)

    mesh = trimesh.boolean.union([plate] + posts, engine="manifold")
    mesh.merge_vertices()
    return mesh


def main() -> int:
    ap = argparse.ArgumentParser(description="生成双凸台靶标 STL")
    ap.add_argument("--spacing", type=float, default=100.0, help="两凸台中心距 mm")
    ap.add_argument("--diameter", type=float, default=30.0, help="凸台直径 mm")
    ap.add_argument("--height", type=float, default=12.0, help="凸台高出板面 mm")
    ap.add_argument("--plate", default="140x45x4", help="底板 长x宽x厚 mm")
    ap.add_argument("--sections", type=int, default=96)
    ap.add_argument("--out", default=os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                                  "dual_post.stl"))
    args = ap.parse_args()

    pl, pw, pt = (float(v) for v in args.plate.lower().split("x"))
    mesh = build(args.spacing, args.diameter, args.height, pl, pw, pt, args.sections)

    if not mesh.is_watertight:
        raise RuntimeError("并集结果不是水密网格，切片软件可能会自行修补或报错")

    ext = mesh.extents
    print(f"网格  水密 {mesh.is_watertight}  三角面 {len(mesh.faces)}  "
          f"体积 {mesh.volume / 1000:.1f} cm³")
    print(f"包围盒 {ext[0]:.1f} × {ext[1]:.1f} × {ext[2]:.1f} mm  "
          f"(长 应={pl:.0f}  宽 应={pw:.0f}  高 应={pt + args.height:.0f})")
    mesh.export(args.out)
    print(f"已写入 {args.out}")

    print("\n卡尺要量的三个数（名义值，实测为准）：")
    print(f"  外距  {args.spacing + args.diameter:.2f} mm   （两个凸台外侧之间，外卡爪）")
    print(f"  内距  {args.spacing - args.diameter:.2f} mm   （两个凸台内侧之间，内卡爪）")
    print(f"  直径  {args.diameter:.2f} mm   （任一凸台）")
    print("  中心距两条路径：(外距+内距)/2 是几何恒等式（不含直径，优先用）；"
          "外距−直径 要求两个凸台等径。两者差 >0.2 mm 说明量错了或两凸台不等径。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
