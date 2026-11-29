"""ROS 2 描述包静态一致性检查（不需要安装 ROS 2）。

检查 Fusion URDF 导出包的 link/joint/mesh 引用是否自洽：
link 名唯一、joint 的 parent/child 有效、mesh 指向的 STL 存在、
scale 一致、mimic 指向有效关节、从 base_link 可达全部 link 且只有一个根。

Windows 本机没有 ROS 2 时用它做离线校验；它不能替代 colcon build 与
RViz 加载，后者才是任务 E 的完整验收。

用法：
    python tools/urdf_static_check.py [包目录]

默认包目录为 D:\\OneDrive\\Design\\3D\\机械臂\\ros2\\arm_description。
"""

import os
import re
import sys
import xml.etree.ElementTree as ET

DEFAULT_PKG = r"D:\OneDrive\Design\3D\机械臂\ros2\arm_description"
EXPECTED_SCALE = "0.001 0.001 0.001"


def _tag(tag):
    return tag.split("}")[-1]


def check(pkg):
    xacro = os.path.join(pkg, "urdf", "机械臂.xacro")
    mesh_dir = os.path.join(pkg, "meshes")
    root = ET.parse(xacro).getroot()

    links = [e.attrib["name"] for e in root if _tag(e.tag) == "link"]
    joints = [e for e in root if _tag(e.tag) == "joint"]
    link_set = set(links)
    joint_names = {e.attrib.get("name") for e in joints}
    errors = []

    if len(link_set) != len(links):
        dup = sorted({n for n in links if links.count(n) > 1})
        errors.append("重复 link: " + ", ".join(dup))

    # mesh 引用的 STL 与 scale
    missing_stl = set()
    bad_scale = set()
    for e in root.iter():
        if _tag(e.tag) != "mesh":
            continue
        m = re.search(r"meshes/([^\s]+?)\.stl", e.attrib.get("filename", ""))
        if m and not os.path.exists(os.path.join(mesh_dir, m.group(1) + ".stl")):
            missing_stl.add(m.group(1))
        if e.attrib.get("scale") != EXPECTED_SCALE:
            bad_scale.add(str(e.attrib.get("scale")))
    if missing_stl:
        errors.append("STL 缺失: " + ", ".join(sorted(missing_stl)))
    if bad_scale:
        errors.append("scale 异常: " + ", ".join(sorted(bad_scale)))

    # joint 的 parent/child、mimic 目标，并建父子图
    parents = {}
    mimics = []
    for j in joints:
        name = j.attrib.get("name")
        parent = j.find("parent")
        child = j.find("child")
        p = parent.attrib["link"] if parent is not None else None
        c = child.attrib["link"] if child is not None else None
        for role, v in (("parent", p), ("child", c)):
            if v not in link_set:
                errors.append("joint %s 的 %s 无效: %s" % (name, role, v))
        if p and c:
            if c in parents:
                errors.append("link 多父: %s" % c)
            parents[c] = p
        mimic = j.find("mimic")
        if mimic is not None:
            tgt = mimic.attrib.get("joint")
            mimics.append((name, tgt, mimic.attrib.get("multiplier")))
            if tgt not in joint_names:
                errors.append("mimic 目标不存在: %s -> %s" % (name, tgt))

    # 从 base_link 遍历，检查唯一根与可达性
    roots = link_set - set(parents)
    if roots != {"base_link"}:
        errors.append("根节点异常: " + ", ".join(sorted(roots)))
    seen = {"base_link"}
    frontier = ["base_link"]
    while frontier:
        n = frontier.pop()
        for c, p in parents.items():
            if p == n and c not in seen:
                seen.add(c)
                frontier.append(c)
    unreachable = link_set - seen
    if unreachable:
        errors.append("从 base_link 不可达: " + ", ".join(sorted(unreachable)))

    stl_count = len([f for f in os.listdir(mesh_dir) if f.lower().endswith(".stl")])
    print("包目录: %s" % pkg)
    print("link=%d joint=%d STL=%d" % (len(links), len(joints), stl_count))
    for src, tgt, mult in mimics:
        print("mimic: %s -> %s x%s" % (src, tgt, mult))
    if errors:
        print("FAIL:")
        for e in errors:
            print("  - " + e)
        return 1
    print("PASS: 静态一致性校验通过（不替代 colcon build / RViz）")
    return 0


if __name__ == "__main__":
    pkg = sys.argv[1] if len(sys.argv) > 1 else DEFAULT_PKG
    sys.exit(check(pkg))
