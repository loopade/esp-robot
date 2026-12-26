"""URDF → MuJoCo MJCF。

只做一件事：把同一份几何原样搬进物理引擎。CAD 里没有的量（舵机刚度与堵转力矩、
桌面高度、物体质量与摩擦）不在这里硬编码，全部来自 scene.json 并标注来源；
相机内参直接读 pc/calibration 下的标定文件，不复制粘贴。
"""
from __future__ import annotations

import json
import math
import os

import numpy as np

import urdf_model

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_SCENE = os.path.join(HERE, 'scene.json')
DEFAULT_URDF = 'D:/OneDrive/Design/3D/机械臂/ros2/arm_description/urdf/机械臂.xacro'
DEFAULT_MESHES = 'D:/OneDrive/Design/3D/机械臂/ros2/arm_description/meshes'
DEFAULT_CALIB = os.path.normpath(os.path.join(HERE, '..', 'calibration', 'astra_pro_plus_060F.json'))
DEFAULT_OPTICAL_EXTRINSIC = os.path.normpath(
    os.path.join(HERE, '..', 'calibration', 'rgb_optical_extrinsic.json'))


def _escape(name):
    return (name.replace('&', '&amp;').replace('<', '&lt;').replace('>', '&gt;')
            .replace('"', '&quot;'))


def _vec(values, fmt='%.6f'):
    return ' '.join(fmt % v for v in values)


def _yaw_attr(obj):
    """物体的偏航属性（scene 里 yaw 为弧度）：让物体的某个面正对夹爪的闭合方向。"""
    yaw = float(obj.get('yaw', 0.0))
    if not yaw:
        return ''
    return ' quat="%s"' % _vec(_yaw_quat(math.degrees(yaw)))


def _valid_inertia(inertia, rpy, label):
    """URDF 的惯量张量不一定能被物理引擎接受，这里做两件事并如实记账。

    ① 小件惯量在导出时被四舍五入到 1e-6 量级，会出现零主惯量（张量奇异），
       把零主惯量抬到 1e-7 kg·m² 的下限；
    ② 主惯量可能违反三角不等式（本项目 base_link 就是），把两个小的抬到边界。
    两者都只动主惯量、不改主轴方向，改动会写进 notes。
    """
    R = urdf_model.rpy_matrix(rpy)
    tensor = np.array([[inertia['ixx'], inertia['ixy'], inertia['ixz']],
                       [inertia['ixy'], inertia['iyy'], inertia['iyz']],
                       [inertia['ixz'], inertia['iyz'], inertia['izz']]], dtype=float)
    tensor = R @ tensor @ R.T          # MuJoCo 的 fullinertia 必须写在 link 自身坐标系
    eigvals, eigvecs = np.linalg.eigh(tensor)
    changed = []
    if eigvals.min() <= 1e-9:
        eigvals = np.clip(eigvals, 1e-7, None)
        changed.append('零主惯量抬到 1e-7')
    if eigvals[-1] >= (eigvals[0] + eigvals[1]) * (1 - 1e-9):
        eigvals[0] = eigvals[1] = eigvals[-1] / 2 * (1 + 2e-3)
        changed.append('三角不等式越界，两个小主惯量抬到边界')
    if not changed:
        return (inertia['ixx'], inertia['iyy'], inertia['izz'],
                inertia['ixy'], inertia['ixz'], inertia['iyz']), None
    fixed = eigvecs @ np.diag(eigvals) @ eigvecs.T
    return ((float(fixed[0, 0]), float(fixed[1, 1]), float(fixed[2, 2]),
             float(fixed[0, 1]), float(fixed[0, 2]), float(fixed[1, 2])),
            '%s：%s' % (label, '；'.join(changed)))


def load_calibration(path=DEFAULT_CALIB):
    """近场渲染用彩色口内参：实拍参考图来自彩色口，渲染内参必须与之一致。

    旧版读 depth 口（fx=577.90），与彩色实拍（fx=544.30）差 6.17%，同样的
    三维点投影像素错位。此处只取内参数值；畸变不在 MuJoCo 渲染里模拟，留作
    独立记录。镜像按标定文件 frame_notes 处理——仿真彩色图不镜像。
    """
    with open(path, 'r', encoding='utf-8') as handle:
        calib = json.load(handle)
    color = calib['color']
    return dict(width=color['width'], height=color['height'], fx=color['fx'], fy=color['fy'],
                cx=color['cx'], cy=color['cy'], calibration_id=calib['calibration_id'])


class SceneBuilder:
    def __init__(self, scene_path=DEFAULT_SCENE, urdf_path=DEFAULT_URDF, meshes_dir=DEFAULT_MESHES,
                 mount=None, drop_objects=False):
        with open(scene_path, 'r', encoding='utf-8') as handle:
            self.scene = json.load(handle)
        if drop_objects:
            # 镜像真机时，场景里的仿真物体并不存在于现场；留着只会显示成一个
            # 现场没有的方块。物体要等测出现场位置后再按实测放回场景。
            self.scene['objects'] = []
        if mount:
            if mount not in self.scene['camera']['mounts']:
                raise ValueError('未知相机安装位 %s，可选 %s'
                                 % (mount, list(self.scene['camera']['mounts'])))
            self.scene['camera']['active'] = mount
        self.robot = urdf_model.load_robot(urdf_path, meshes_dir)
        self.meshdir = meshes_dir
        self.assumed = []   # 没有测量来源的量，验收报告要原样列出来
        self.notes = []     # 建模过程中对 CAD 数据做过的转换

    # ---- 资产 ----
    def _assets(self):
        meshes, materials = {}, {}
        for link in self.robot['links'].values():
            for entry in link['visuals'] + link['collisions']:
                meshes.setdefault(entry['mesh_name'], entry['mesh'])
                if entry.get('rgba'):
                    materials.setdefault(entry['mesh_name'], entry['rgba'])
        lines = ['  <asset>']
        for key, path in sorted(meshes.items()):
            lines.append('    <mesh name="%s" file="%s" scale="0.001 0.001 0.001"/>'
                         % (_escape(key), _escape(os.path.basename(path))))
        for key, rgba in sorted(materials.items()):
            lines.append('    <material name="%s" rgba="%s"/>' % (_escape(key), _vec(rgba, '%.4f')))
        for obj in self.scene.get('objects', []):
            if obj.get('shape') != 'mesh':
                continue
            mesh_path = obj['mesh_file'] if os.path.isabs(obj['mesh_file']) \
                else os.path.normpath(os.path.join(HERE, obj['mesh_file']))
            if not os.path.isfile(mesh_path):
                raise ValueError('%s: mesh_file 不存在: %s' % (obj['name'], mesh_path))
            scale = obj.get('mesh_scale', [1.0, 1.0, 1.0])
            lines.append('    <mesh name="%s_mesh" file="%s" scale="%s"/>'
                         % (_escape(obj['name']), _escape(mesh_path), _vec(scale, '%.6f')))
        # 地板棋盘：直接照抄 MuJoCo 官方场景（menagerie / humanoid）的预设，不改参数。
        # plane 本身是无限平面，配一张 2d checker + texuniform 就是「无限棋盘」，
        # 所以别人那些画面里并没有铺很多格子，只是一张纹理。
        lines.append('    <texture name="texplane" type="2d" builtin="checker" '
                     'rgb1=".2 .3 .4" rgb2=".1 0.15 0.2" width="512" height="512" '
                     'mark="cross" markrgb=".8 .8 .8"/>')
        lines.append('    <material name="matplane" reflectance="0.3" texture="texplane" '
                     'texrepeat="1 1" texuniform="true"/>')
        lines.append('  </asset>')
        return lines

    # ---- 几何 ----
    def _geom_lines(self, link, indent, allow_collision, jaw=False):
        pad = ' ' * indent
        out = []
        for entry in link['visuals']:
            out.append('%s<geom type="mesh" mesh="%s"%s group="0" contype="0" conaffinity="0" material="%s"/>'
                       % (pad, _escape(entry['mesh_name']), self._pose(entry), _escape(entry['mesh_name'])))
        if allow_collision:
            if jaw:
                groups = 'contype="4" conaffinity="2"'
                color = '0.15 0.75 0.25 0.25'
            else:
                groups = 'contype="1" conaffinity="2"'
                color = '0.25 0.45 0.95 0.25'
            pad_attr = self._pad_attrs() if jaw else ''
            for entry in link['collisions']:
                out.append('%s<geom type="mesh" mesh="%s"%s group="3" %s%s rgba="%s"/>'
                           % (pad, _escape(entry['mesh_name']), self._pose(entry), groups,
                              pad_attr, color))
        return out

    def _pad_attrs(self):
        """夹爪指垫的接触参数（scene.collision.jaw_pad，可选）。

        真实指垫是橡胶/TPU，静止摩擦远高于 CAD 里的铝/树脂面，且可压缩——夹持力来自
        指垫压缩而不是颚片穿透物体。缺省（不写 jaw_pad）时保持 MuJoCo 默认接触参数。
        """
        pad = self.scene.get('collision', {}).get('jaw_pad')
        if not pad:
            return ''
        out = ''
        if 'friction' in pad:
            out += ' friction="%s"' % _vec(pad['friction'], '%.3f')
        if 'condim' in pad:
            out += ' condim="%d"' % int(pad['condim'])
        if 'solref' in pad:
            out += ' solref="%s"' % _vec(pad['solref'], '%.4f')
        if 'solimp' in pad:
            out += ' solimp="%s"' % _vec(pad['solimp'], '%.4f')
        return out

    @staticmethod
    def _pose(entry):
        out = ''
        if any(abs(v) > 1e-12 for v in entry['xyz']):
            out += ' pos="%s"' % _vec(entry['xyz'])
        if any(abs(v) > 1e-12 for v in entry['rpy']):
            out += ' quat="%s"' % _vec(urdf_model.quat_from_matrix(urdf_model.rpy_matrix(entry['rpy'])))
        return out

    # ---- 体 ----
    def _body_lines(self, link_name, indent):
        link = self.robot['links'][link_name]
        pad = ' ' * indent
        out = []
        inertial = link['inertial']
        # 纯坐标系 link（如 camera_optical_frame）没有惯性也不该有质量；它由
        # fixed joint 挂在父 link 下，在 MJCF 中是无质量静态 body，不写 inertial。
        # 不能为了让它通过这里而往 URDF 里塞假质量。
        if inertial is not None:
            values, note = _valid_inertia(inertial['inertia'], inertial['rpy'], link_name)
            if note:
                self.notes.append(note)
            ixx, iyy, izz, ixy, ixz, iyz = values
            out.append('%s<inertial pos="%s" mass="%.12g" fullinertia="%s"/>'
                       % (pad, _vec(inertial['xyz']), inertial['mass'],
                          _vec([ixx, iyy, izz, ixy, ixz, iyz], '%.12g')))
        jaw = link_name in self.scene.get('collision', {}).get('jaw_links', [])
        out += self._geom_lines(link, indent, allow_collision=True, jaw=jaw)
        mount = self._mount()
        cam_link = 'camera_optical_frame' if mount.get('from_optical_frame') else mount['link']
        if link_name == cam_link:
            out.append(self._camera_line(indent))
        for joint_name in self.robot['children'].get(link_name, []):
            out += self._child_lines(joint_name, self.robot['joints'][joint_name], indent + 2)
        return out

    def _mount(self):
        camera = self.scene['camera']
        return camera['mounts'][camera['active']]

    def _camera_line(self, indent):
        cam = dict(self.scene['camera'])
        mount = self._mount()
        cam.update(mount)
        path = cam['calibration'] if os.path.isabs(cam['calibration']) \
            else os.path.normpath(os.path.join(HERE, cam['calibration']))
        intrinsic = load_calibration(path)
        sx, sy = cam['pixel_size_m']
        principal = ((intrinsic['width'] / 2 - intrinsic['cx']) * sx / intrinsic['width'],
                     (intrinsic['height'] / 2 - intrinsic['cy']) * sy / intrinsic['height'])
        focal = (intrinsic['fx'] * sx / intrinsic['width'], intrinsic['fy'] * sy / intrinsic['height'])

        if mount.get('from_optical_frame'):
            # 相机挂在 URDF 的 camera_optical_frame link 下，位姿由关节链正解给出，
            # 不再读 scene 里的 assumed quat/pos。片内 pos/quat 解释见 _optical_cam_pose()。
            pos, quat = self._optical_cam_pose()
        else:
            pos, quat = cam['pos_m'], cam['quat']
        return ('%s<camera name="%s" pos="%s" quat="%s" sensorsize="%.9g %.9g" resolution="%d %d" '
                'focal="%.9g %.9g" principal="%.9g %.9g"/>'
                % (' ' * indent, _escape(cam['name']), _vec(pos),
                   _vec(quat), sx, sy, intrinsic['width'], intrinsic['height'],
                   focal[0], focal[1], principal[0], principal[1]))

    def _optical_cam_pose(self):
        """返回挂在 camera_optical_frame 下的相机相对该 link 的 pos/quat。

        camera_optical_frame 是 ROS 光学系（+Z 光轴前、+X 右、+Y 下），而 MuJoCo
        相机看向自身 -Z、+Y 为上。要使两者对齐，相机需在光系里绕 X 轴翻 180°：
        翻后相机 -Z 指向光系 +Z（前），相机 +Y 指向光系 -Y（上），+X 不变（右）。
        真实 RGB 光心/光轴相对该系的近似外参来自 pc/calibration/rgb_optical_extrinsic.json
        （T 映射 rgb_optical -> camera_optical_frame）；该文件标注 status=approximate，
        rms 1.486 px 未达 1 px 合格线，不能当 G0 独立证据。
        """
        frame = 'camera_optical_frame'
        if frame not in self.robot['links']:
            raise ValueError('URDF 缺少 %s，from_optical_frame 机位无法生成；请先重新导出 xacro'
                             % frame)
        with open(DEFAULT_OPTICAL_EXTRINSIC, 'r', encoding='utf-8') as handle:
            data = json.load(handle)
        T = np.asarray(data['T_optical_frame_rgb'], dtype=float)
        if T.shape != (4, 4) or not np.allclose(T[3], [0, 0, 0, 1], atol=1e-9):
            raise ValueError('外参矩阵格式错误：%s' % DEFAULT_OPTICAL_EXTRINSIC)
        R, t = T[:3, :3], T[:3, 3]
        # 相机局部系相对 rgb 光学系：绕 X 轴 π（MuJoCo 看向 -Z、+Y 朝上）
        R_body = R @ np.diag([1.0, -1.0, -1.0])
        return t.tolist(), urdf_model.quat_from_matrix(R_body)

    def _child_lines(self, joint_name, joint, indent):
        pad = ' ' * indent
        head = '%s<body name="%s" pos="%s" quat="%s">' % (
            pad, _escape(joint['child']), _vec(joint['xyz']),
            _vec(urdf_model.quat_from_matrix(urdf_model.rpy_matrix(joint['rpy']))))
        out = [head]
        if joint['type'] != 'fixed':
            axis = joint['axis'] or [0, 0, 1]
            if joint['type'] == 'continuous':
                limit = 'limited="false"'
            else:
                lo, hi = joint['limit']
                limit = 'range="%.9g %.9g" limited="true"' % (lo, hi)
            out.append('%s  <joint name="%s" type="hinge" axis="%s" %s%s/>'
                       % (pad, _escape(joint_name), _vec(axis), limit,
                          self._armature_attr(joint_name)))
        out += self._body_lines(joint['child'], indent + 2)
        out.append('%s</body>' % pad)
        return out

    def _armature_attr(self, joint_name):
        """关节电枢惯量（scene.servo.joints[*].armature，可选）。

        URDF/Fusion 的关节惯量只含连杆本身。真实舵机还要再加上电机转子经减速比
        反射到输出轴的那一份，量级比塑料颚片大一到两个数量级。缺了它，0.1765 N·m
        的堵转力矩作用在 1e-5 kg·m² 上会让颚片在 1 ms 内冲到 20 rad/s，闭合瞬间
        把物体打飞——这是「仿真里抓不住、现实中一抓就住」的主要原因之一。
        不写 armature 时行为与之前完全一致。
        """
        spec = self.scene.get('servo', {}).get('joints', {}).get(joint_name) or {}
        value = spec.get('armature')
        if value is None:
            return ''
        return ' armature="%.9g"' % float(value)

    # ---- 世界 ----
    def _object_lines(self, obj):
        head = '    <body name="%s" pos="%s"%s' % (_escape(obj['name']), _vec(obj['pos'], '%.4f'),
                                                 _yaw_attr(obj))
        # 任务 T 的靶标必须留在世界原位，不能像可抓物体那样有自由关节并被重力带走。
        body = [head + ('><freejoint/>' if not obj.get('static', False) else '>')]
        rgba = _vec(obj['rgba'], '%.4f')
        friction = _vec(obj['friction'], '%.4f')
        groups = 'group="0" contype="2" conaffinity="7"'
        if obj['shape'] == 'box':
            a, b, c = obj['half_extent']
            inertia = [obj['mass'] / 3 * (b * b + c * c), obj['mass'] / 3 * (a * a + c * c),
                       obj['mass'] / 3 * (a * a + b * b)]
            body.append('      <geom type="box" size="%s" rgba="%s" friction="%s" %s%s/>'
                        % (_vec(obj['half_extent'], '%.4f'), rgba, friction, groups,
                           (' solref="%.4f %.2f"' % tuple(obj['solref'])) if obj.get('solref') else ''))
        elif obj['shape'] == 'compound':
            # 复合体：一个刚体、多个几何。用于有颈部的物体（颈 + 法兰），
            # 使「夹住颈部上提、法兰被两颚挡住」成为几何锁合，而不是只靠摩擦。
            parts = obj['parts']
            total = float(sum(p['mass'] for p in parts))
            if abs(total - float(obj['mass'])) > 1e-9:
                raise ValueError('%s：parts 质量之和 %.6g 与 mass %.6g 不一致'
                                 % (obj['name'], total, obj['mass']))
            inertia = [0.0, 0.0, 0.0]
            for part in parts:
                m = float(part['mass'])
                if part['shape'] == 'cylinder':
                    r, hh = float(part['radius']), float(part['half_height'])
                    i_local = [m / 12 * (3 * r * r + 4 * hh * hh)] * 2 + [m * r * r / 2]
                    geom = ('<geom type="cylinder" pos="%s" size="%.4f %.4f"'
                            % (_vec(part['offset'], '%.4f'), r, hh))
                else:
                    a, b, c = (float(v) for v in part['half_extent'])
                    i_local = [m / 3 * (b * b + c * c), m / 3 * (a * a + c * c),
                               m / 3 * (a * a + b * b)]
                    geom = ('<geom type="box" pos="%s" size="%s"'
                            % (_vec(part['offset'], '%.4f'), _vec(part['half_extent'], '%.4f')))
                dz = float(part['offset'][2])
                inertia = [inertia[0] + i_local[0] + m * dz * dz,
                           inertia[1] + i_local[1] + m * dz * dz,
                           inertia[2] + i_local[2]]
                body.append('      %s rgba="%s" friction="%s" %s/>' % (geom, rgba, friction, groups))
        elif obj['shape'] == 'cylinder':
            r, h = obj['half_extent']
            inertia = [obj['mass'] / 12 * (3 * r * r + 4 * h * h)] * 2 + [obj['mass'] * r * r / 2]
            body.append('      <geom type="cylinder" size="%.4f %.4f" rgba="%s" friction="%s" %s/>'
                        % (r, h, rgba, friction, groups))
        elif obj['shape'] == 'mesh':
            # 真实网格家具：visual 用网格本身（和机械臂自身 link 的 visual mesh 同一套写法，
            # group=0 contype=0 conaffinity=0，不参与碰撞，只负责渲染/视觉识别用的真实轮廓）；
            # collision 用一个盒子代理（和 box/compound 分支同样的做法——此前的纯几何体占位
            # 版本本来就是拿盒子近似碰撞，这里没有倒退，只是把"看得见的形状"换成了真实网格，
            # "摸得着的碰撞"仍是工程上常见的盒子代理，两者不是一回事，不能混为一谈）。
            # 碰撞盒沿用机械臂自身 link 的写法（group=3、低 alpha），默认不渲染、不会盖住
            # 真实网格的可见外形——如果碰撞盒也用 group=0 同色实心，会和同尺寸的网格完全重叠，
            # 看上去就和之前的纯盒子占位没有区别，这不是"真实网格"该有的效果。
            a, b, c = obj['collision_half_extent']
            inertia = [obj['mass'] / 3 * (b * b + c * c), obj['mass'] / 3 * (a * a + c * c),
                       obj['mass'] / 3 * (a * a + b * b)]
            body.append('      <geom type="mesh" mesh="%s_mesh" group="0" contype="0" conaffinity="0" '
                        'rgba="%s"/>' % (_escape(obj['name']), rgba))
            body.append('      <geom type="box" size="%s" rgba="0.25 0.45 0.95 0.2" friction="%s" '
                        'group="3" contype="2" conaffinity="7"%s/>'
                        % (_vec(obj['collision_half_extent'], '%.4f'), friction,
                           (' solref="%.4f %.2f"' % tuple(obj['solref'])) if obj.get('solref') else ''))
            self.notes.append(
                '%s：真实网格来源 Objaverse（CC BY 4.0，经 objaverse pip 包下载 .glb 再用 trimesh '
                '转 .obj），但 Objaverse 资产本身不带公制尺度标定，已按常见家具尺寸重新缩放/摆正，'
                '不是逐一实测；碰撞仍用盒子代理，不是网格精确碰撞；详见 '
                '.workbuddy/tmp/log_real_assets_fix_2026-12-25.md' % obj['name'])
        elif obj['shape'] == 'soft':
            # 软体：形变由 MuJoCo 的 flex 体单元求解，不是刚性近似。
            # 尺寸 = (count-1)*spacing，所以由 half_extent 反算 spacing；flexcomp 只能
            # 挂在 worldbody 下（顶点要绑定世界），因此这里直接返回元素，不包 <body>。
            count = int(obj.get('count', 4))
            spacing = _vec([2 * v / (count - 1) for v in obj['half_extent']], '%.5f')
            return ['    <flexcomp name="%s" type="box" dim="3" count="%d %d %d" spacing="%s"%s '
                    'mass="%.6g" pos="%s"%s rgba="%s">'
                    % (_escape(obj['name']), count, count, count, spacing,
                       (' radius="%.5f"' % obj['radius']) if obj.get('radius') else '',
                       obj['mass'],
                       _vec(obj["pos"], "%.4f"), _yaw_attr(obj), rgba),
                    '      <contact condim="4" friction="%s" contype="2" conaffinity="7" '
                    'selfcollide="none"%s/>'
                    % (friction,
                       (' solref="%.4f %.2f"' % tuple(obj['solref'])) if obj.get('solref') else ''),
                    '      <elasticity young="%.6g" poisson="%.3f" damping="%.4f"/>'
                    % (obj['young'], obj.get('poisson', 0.3), obj.get('damping', 0.02)),
                    '    </flexcomp>']
        else:
            raise ValueError('未知物体形状 %s' % obj['shape'])
        # compiler 的 inertiafromgeom 是 false（机器人以 URDF 惯量为准），
        # 所以刚体必须自己带惯性块，否则 MuJoCo 认为它没有质量。
        body.insert(1, '      <inertial pos="0 0 0" mass="%.6g" diaginertia="%s"/>'
                    % (obj['mass'], _vec(inertia, '%.6g')))
        body.append('    </body>')
        return body

    def _world_lines(self):
        scene = self.scene
        out = ['  <worldbody>',
               '    <geom name="floor" type="plane" pos="0 0 %s" size="0 0 0.05" material="matplane" '
               'friction="0.9 0.02 0.001" contype="2" conaffinity="7"/>' % scene['floor_z'],
               '    <light name="key" pos="0.55 -0.45 1.15" dir="-0.35 0.3 -0.9" diffuse="0.8 0.8 0.8" '
               'specular="0.12 0.12 0.12" castshadow="true"/>',
               '    <light name="fill" pos="-0.7 0.5 0.85" dir="0.5 -0.35 -0.8" diffuse="0.35 0.35 0.35" '
               'castshadow="false"/>']
        table = scene['table']
        # 桌面与支撑台都是静态几何：contx=2/affinity=7，与机器人分组（1/2）只判接触不互斥。
        out.append('    <geom name="table" type="box" pos="%s" size="%s" rgba="%s" friction="0.9 0.02 0.001" '
                   'contype="2" conaffinity="7"/>'
                   % (_vec(table['pos'], '%.4f'), _vec(table['half_size'], '%.4f'), _vec(table['rgba'], '%.4f')))
        for platform in scene.get('platforms', []):
            out.append('    <geom name="%s" type="box" pos="%s" size="%s" rgba="%s" '
                       'friction="0.9 0.02 0.001" contype="2" conaffinity="7"/>'
                       % (_escape(platform['name']), _vec(platform['pos'], '%.4f'),
                          _vec(platform['half_size'], '%.4f'), _vec(platform['rgba'], '%.4f')))
        for obj in scene.get('objects', []):
            out += self._object_lines(obj)
        base = scene['robot']
        out.append('    <camera name="overview" pos="%s" xyaxes="%s" fovy="%.2f"/>'
                   % (_vec(base['overview_pos'], '%.4f'), _vec(base['overview_xyaxes'], '%.4f'),
                      base['overview_fovy']))
        for fixture in self.scene.get('fixture_cameras', []):
            out.append(self._fixture_camera_line(fixture))
        out.append('    <body name="%s" pos="%s" quat="%s">'
                   % (_escape(self.robot['root']), _vec(base['pos'], '%.4f'), _vec(_yaw_quat(base['yaw_deg']))))
        # base_link 是底盘本体，必须在世界中有 x/y/yaw 自由度；自由关节的零位即
        # scene.json 的 robot.pos/yaw。禁止为了“好抓取”把它删掉退化成固定基座。
        out.append('      <freejoint name="base_freejoint"/>')
        out += self._body_lines(self.robot['root'], 6)
        out.append('    </body>')
        out.append('  </worldbody>')
        return out

    # ---- 执行器 ----
    def _fixture_camera_line(self, fixture):
        """外部工位相机与世界坐标相机都用同一套标定内参，口径与机器自带相机一致。"""
        camera = self.scene['camera']
        path = camera['calibration'] if os.path.isabs(camera['calibration']) \
            else os.path.normpath(os.path.join(HERE, camera['calibration']))
        intrinsic = load_calibration(path)
        sx, sy = camera['pixel_size_m']
        principal = ((intrinsic['width'] / 2 - intrinsic['cx']) * sx / intrinsic['width'],
                     (intrinsic['height'] / 2 - intrinsic['cy']) * sy / intrinsic['height'])
        focal = (intrinsic['fx'] * sx / intrinsic['width'], intrinsic['fy'] * sy / intrinsic['height'])
        return ('    <camera name="%s" pos="%s" quat="%s" sensorsize="%.9g %.9g" '
                'resolution="%d %d" focal="%.9g %.9g" principal="%.9g %.9g"/>'
                % (_escape(fixture['name']), _vec(fixture['pos_m'], '%.4f'), _vec(fixture['quat']),
                   sx, sy, intrinsic['width'], intrinsic['height'], focal[0], focal[1],
                   principal[0], principal[1]))

    def _actuator_lines(self):
        out = ['  <actuator>']
        for joint_name, spec in self.scene['servo']['joints'].items():
            if spec.get('stall_torque_nm') is None:
                self.assumed.append('舵机 %s 的堵转力矩未实测，按 datasheet 外形型号给出' % joint_name)
            out.append('    <position name="servo_%s" joint="%s" kp="%s" kv="%s" '
                       'forcerange="-%.4f %.4f" forcelimited="true"/>'
                       % (_escape(joint_name), _escape(joint_name), spec['kp'], spec['kv'],
                          spec['stall_torque_nm'], spec['stall_torque_nm']))
        out.append('  </actuator>')
        return out

    def _equality_lines(self):
        """抓握约束（scene.collision.grasp_weld，可选）：每个可抓刚性物体一个 weld，默认不激活。

        为什么需要它：位置伺服没有夹持力反馈。真机上「夹住」是由舵机堵转电流触发的
        离散事件；孪生里没有电流，指望摩擦从接触求解里自己涌现出来，结果是把物体
        沿楔形口扫出去。这里显式建模这个离散事件——闭合到位后把物体相对夹爪的位姿
        锁住，release 时解除。**这是模型化抓握，不是接触摩擦仿真的结果**，报告里必须
        原样写明；不写 grasp_weld 时不会生成任何 equality，行为与之前完全一致。
        """
        spec = self.scene.get('collision', {}).get('grasp_weld')
        if not spec:
            return []
        attrs = ''
        if 'solref' in spec:
            attrs += ' solref="%s"' % _vec(spec['solref'], '%.4f')
        if 'solimp' in spec:
            attrs += ' solimp="%s"' % _vec(spec['solimp'], '%.4f')
        if 'torquescale' in spec:
            attrs += ' torquescale="%.4f"' % float(spec['torquescale'])
        out = ['  <equality>']
        for obj in self.scene.get('objects', []):
            if obj.get('static') or obj['shape'] == 'soft':
                continue          # 软体是 flex，没有 body，weld 不适用
            out.append('    <weld name="grasp_%s" body1="%s" body2="%s" active="false"%s/>'
                       % (_escape(obj['name']), _escape(spec['body1']), _escape(obj['name']), attrs))
        out.append('  </equality>')
        return out

    def build(self):
        physics = self.scene['physics']
        # 软体（flex）的弹性在 implicit/implicitfast 下不再隐式积分，MuJoCo 会直接拒绝加载；
        # 场景里一旦有软体，积分器必须由 scene 显式给出（默认场景仍是 implicitfast）。
        integrator = physics.get('integrator', 'implicitfast')
        # 相机近裁剪面（scene.physics.znear，可选）：MuJoCo 的 <visual><map znear=.../> 是相对
        # model.stat.extent（整个场景包围盒尺度）的比例，不是绝对米数。默认不写时沿用 MuJoCo
        # 自己的隐式默认值 0.01——对只有一张桌子的小场景（extent~1.3m）换算成约 1.3cm，够用；
        # 但本仓库 2026-12-26 新增的多房间大场景（extent~25m，含整间公寓）换算出来会变成约
        # 25cm 的近裁剪面，比近场抓取观测的工作距离（约 15~25cm）还远，会把近处物体整个裁掉、
        # 渲染不出来（已用 .workbuddy/tmp/diag_znear_check.py 数值核实：apartment 的
        # effective_znear_m 精确等于当时观测到的"最近深度"读数，证实正是这个裁剪面在起作用，
        # 不是相机朝向或遮挡问题）。只在 scene 显式给出 znear 时才覆盖，不改变任何既有场景的
        # 渲染行为。
        znear_line = ''
        if physics.get('znear') is not None:
            znear_line = ' znear="%s"' % physics['znear']
        lines = ['<mujoco model="esp_robot_twin">',
                 '  <compiler angle="radian" meshdir="%s" autolimits="false" inertiafromgeom="false"/>'
                 % _escape(self.meshdir),
                 '  <option timestep="%s" integrator="%s" cone="elliptic" impratio="10"/>'
                 % (physics['timestep'], integrator),
                 '  <visual><global offwidth="1280" offheight="960"/><quality shadowsize="2048"/>'
                 '<headlight ambient="0.3 0.3 0.3" diffuse="0.55 0.55 0.55" specular="0.1 0.1 0.1"/>'
                 '<map%s/></visual>' % znear_line]
        lines += self._assets()
        lines += self._world_lines()
        lines += self._equality_lines()
        lines += self._actuator_lines()
        lines.append('</mujoco>')
        return '\n'.join(lines)



def _yaw_quat(yaw_deg):
    half = np.radians(yaw_deg) / 2
    return (float(np.cos(half)), 0.0, 0.0, float(np.sin(half)))


if __name__ == '__main__':
    builder = SceneBuilder()
    xml = builder.build()
    out = os.path.join(HERE, '.build', 'twin.xml')
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, 'w', encoding='utf-8') as handle:
        handle.write(xml)
    print('written %s (%d bytes)' % (out, len(xml)))
    for note in builder.notes:
        print('NOTE', note)
    for item in builder.assumed:
        print('ASSUMED', item)
