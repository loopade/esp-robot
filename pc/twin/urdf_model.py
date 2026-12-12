"""读取 Fusion 导出的 xacro：只取几何、惯性和关节，不展开 include。

导出器写出的是单文件 URDF，`<xacro:include>` 只引入材质表、ros2_control 和
gazebo 标签。材质颜色本身写在名字里（`mat_f6f6f3`），控制插件与 gazebo 标签
对几何没有影响，所以这里不解析它们，也不假装解析失败要重写文件。

路径里的 `$(find arm_description)` 一律按网格文件名解析到同一个 meshes 目录。
"""
from __future__ import annotations

import os
import xml.etree.ElementTree as ET

import numpy as np

TAG = lambda e: e.tag.split('}')[-1]  # noqa: E731


def _floats(text, n):
    values = [float(v) for v in (text or '').split()]
    if len(values) != n:
        raise ValueError('期望 %d 个数，得到 %r' % (n, text))
    return values


def _rgba_from_material(name):
    """`mat_f6f6f3` → 0..1 的线性不透明色；Fusion 导出器把十六进制写进了名字。"""
    if name and name.startswith('mat_') and len(name) == 10:
        try:
            rgb = [int(name[4 + 2 * i:6 + 2 * i], 16) / 255.0 for i in range(3)]
            return tuple(round(v, 4) for v in rgb) + (1.0,)
        except ValueError:
            pass
    return (0.75, 0.75, 0.75, 1.0)


def _origin(elem):
    node = elem.find('origin')
    if node is None:
        return [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]
    return _floats(node.get('xyz', '0 0 0'), 3), _floats(node.get('rpy', '0 0 0'), 3)


def _surface(elem, meshes_dir):
    """visual / collision 的公共部分：origin + 网格文件名 + 缩放。"""
    xyz, rpy = _origin(elem)
    geom = elem.find('geometry')
    if geom is None:
        return None
    mesh = geom.find('mesh')
    if mesh is None:  # 本项目导出器只写 mesh；出现 box/cylinder 说明模型换了来源
        raise ValueError('只支持 mesh 几何，遇到 %s' % ET.tostring(geom, encoding='unicode'))
    filename = mesh.get('filename')
    basename = os.path.basename(filename.replace('\\', '/'))
    scale = _floats(mesh.get('scale', '1 1 1'), 3)
    material = elem.find('material')
    rgba = _rgba_from_material(material.get('name')) if material is not None else None
    return dict(xyz=xyz, rpy=rpy, mesh=os.path.join(meshes_dir, basename),
                mesh_name=os.path.splitext(basename)[0], scale=scale, rgba=rgba)


def load_robot(urdf_path, meshes_dir):
    """返回 {root, links, joints, children}；children[parent] 按文件顺序保留。"""
    root_elem = ET.parse(urdf_path).getroot()
    links, joints = {}, {}
    for elem in root_elem:
        tag = TAG(elem)
        if tag == 'link':
            inertial_node = elem.find('inertial')
            inertial = None
            if inertial_node is not None:
                ixyz, irpy = _origin(inertial_node)
                inertia = inertial_node.find('inertia')
                keys = ('ixx', 'ixy', 'ixz', 'iyy', 'iyz', 'izz')
                inertial = dict(
                    xyz=ixyz, rpy=irpy,
                    mass=float(inertial_node.find('mass').get('value')),
                    inertia={k: float(inertia.get(k)) for k in keys})
            visuals = [s for s in (_surface(v, meshes_dir) for v in elem.findall('visual')) if s]
            collisions = [s for s in (_surface(c, meshes_dir) for c in elem.findall('collision')) if s]
            links[elem.get('name')] = dict(inertial=inertial, visuals=visuals, collisions=collisions)
        elif tag == 'joint':
            o = elem.find('origin')
            axis = elem.find('axis')
            limit = elem.find('limit')
            mimic = elem.find('mimic')
            joints[elem.get('name')] = dict(
                type=elem.get('type'),
                parent=elem.find('parent').get('link'),
                child=elem.find('child').get('link'),
                xyz=_floats(o.get('xyz', '0 0 0'), 3) if o is not None else [0.0, 0.0, 0.0],
                rpy=_floats(o.get('rpy', '0 0 0'), 3) if o is not None else [0.0, 0.0, 0.0],
                axis=_floats(axis.get('xyz'), 3) if axis is not None else None,
                limit=(float(limit.get('lower')), float(limit.get('upper'))) if limit is not None else None,
                mimic=(mimic.get('joint'), float(mimic.get('multiplier', 1.0)),
                       float(mimic.get('offset', 0.0))) if mimic is not None else None)

    parents = {j['child']: j['parent'] for j in joints.values()}
    roots = [name for name in links if name not in parents]
    if len(roots) != 1:
        raise ValueError('URDF 应当只有一个根 link，实际 %r' % roots)
    children = {}
    for name, joint in joints.items():
        children.setdefault(joint['parent'], []).append(name)
    return dict(root=roots[0], links=links, joints=joints, children=children)


def rpy_matrix(rpy):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr]])


def quat_from_matrix(R):
    """矩阵 → MuJoCo 的 wxyz 四元数。"""
    m = np.asarray(R, dtype=float)
    trace = m[0, 0] + m[1, 1] + m[2, 2]
    if trace > 0:
        s = np.sqrt(trace + 1.0) * 2
        q = [0.25 * s, (m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s]
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = np.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2
        q = [(m[2, 1] - m[1, 2]) / s, 0.25 * s, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s]
    elif m[1, 1] > m[2, 2]:
        s = np.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2
        q = [(m[0, 2] - m[2, 0]) / s, (m[0, 1] + m[1, 0]) / s, 0.25 * s, (m[1, 2] + m[2, 1]) / s]
    else:
        s = np.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2
        q = [(m[1, 0] - m[0, 1]) / s, (m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, 0.25 * s]
    return [float(v) for v in q]
