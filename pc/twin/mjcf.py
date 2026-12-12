"""URDF → MuJoCo MJCF。

只做一件事：把同一份几何原样搬进物理引擎。CAD 里没有的量（舵机刚度与堵转力矩、
桌面高度、物体质量与摩擦）不在这里硬编码，全部来自 scene.json 并标注来源；
相机内参直接读 pc/calibration 下的标定文件，不复制粘贴。
"""
from __future__ import annotations

import json
import os

import numpy as np

import urdf_model

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_SCENE = os.path.join(HERE, 'scene.json')
DEFAULT_URDF = 'D:/OneDrive/Design/3D/机械臂/ros2/arm_description/urdf/机械臂.xacro'
DEFAULT_MESHES = 'D:/OneDrive/Design/3D/机械臂/ros2/arm_description/meshes'
DEFAULT_CALIB = os.path.normpath(os.path.join(HERE, '..', 'calibration', 'astra_pro_plus_060F.json'))


def _escape(name):
    return (name.replace('&', '&amp;').replace('<', '&lt;').replace('>', '&gt;')
            .replace('"', '&quot;'))


def _vec(values, fmt='%.6f'):
    return ' '.join(fmt % v for v in values)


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
    with open(path, 'r', encoding='utf-8') as handle:
        calib = json.load(handle)
    depth = calib['depth']
    return dict(width=depth['width'], height=depth['height'], fx=depth['fx'], fy=depth['fy'],
                cx=depth['cx'], cy=depth['cy'], calibration_id=calib['calibration_id'])


class SceneBuilder:
    def __init__(self, scene_path=DEFAULT_SCENE, urdf_path=DEFAULT_URDF, meshes_dir=DEFAULT_MESHES,
                 mount=None):
        with open(scene_path, 'r', encoding='utf-8') as handle:
            self.scene = json.load(handle)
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
            for entry in link['collisions']:
                out.append('%s<geom type="mesh" mesh="%s"%s group="3" %s rgba="%s"/>'
                           % (pad, _escape(entry['mesh_name']), self._pose(entry), groups, color))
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
        inertial = link['inertial']
        values, note = _valid_inertia(inertial['inertia'], inertial['rpy'], link_name)
        if note:
            self.notes.append(note)
        ixx, iyy, izz, ixy, ixz, iyz = values
        out = ['%s<inertial pos="%s" mass="%.12g" fullinertia="%s"/>'
               % (pad, _vec(inertial['xyz']), inertial['mass'],
                  _vec([ixx, iyy, izz, ixy, ixz, iyz], '%.12g'))]
        jaw = link_name in self.scene.get('collision', {}).get('jaw_links', [])
        out += self._geom_lines(link, indent, allow_collision=True, jaw=jaw)
        if link_name == self._mount()['link']:
            out.append(self._camera_line(indent))
        for joint_name in self.robot['children'].get(link_name, []):
            out += self._child_lines(joint_name, self.robot['joints'][joint_name], indent + 2)
        return out

    def _mount(self):
        camera = self.scene['camera']
        return camera['mounts'][camera['active']]

    def _camera_line(self, indent):
        cam = dict(self.scene['camera'])
        cam.update(self._mount())
        path = cam['calibration'] if os.path.isabs(cam['calibration']) \
            else os.path.normpath(os.path.join(HERE, cam['calibration']))
        intrinsic = load_calibration(path)
        sx, sy = cam['pixel_size_m']
        principal = ((intrinsic['width'] / 2 - intrinsic['cx']) * sx / intrinsic['width'],
                     (intrinsic['height'] / 2 - intrinsic['cy']) * sy / intrinsic['height'])
        focal = (intrinsic['fx'] * sx / intrinsic['width'], intrinsic['fy'] * sy / intrinsic['height'])
        return ('%s<camera name="%s" pos="%s" quat="%s" sensorsize="%.9g %.9g" resolution="%d %d" '
                'focal="%.9g %.9g" principal="%.9g %.9g"/>'
                % (' ' * indent, _escape(cam['name']), _vec(cam['pos_m']),
                   _vec(cam['quat']), sx, sy, intrinsic['width'], intrinsic['height'],
                   focal[0], focal[1], principal[0], principal[1]))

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
            out.append('%s  <joint name="%s" type="hinge" axis="%s" %s/>'
                       % (pad, _escape(joint_name), _vec(axis), limit))
        out += self._body_lines(joint['child'], indent + 2)
        out.append('%s</body>' % pad)
        return out

    # ---- 世界 ----
    def _object_lines(self, obj):
        head = '    <body name="%s" pos="%s"' % (_escape(obj['name']), _vec(obj['pos'], '%.4f'))
        # 任务 T 的靶标必须留在世界原位，不能像可抓物体那样有自由关节并被重力带走。
        body = [head + ('><freejoint/>' if not obj.get('static', False) else '>')]
        rgba = _vec(obj['rgba'], '%.4f')
        friction = _vec(obj['friction'], '%.4f')
        groups = 'group="0" contype="2" conaffinity="7"'
        if obj['shape'] == 'box':
            a, b, c = obj['half_extent']
            inertia = [obj['mass'] / 3 * (b * b + c * c), obj['mass'] / 3 * (a * a + c * c),
                       obj['mass'] / 3 * (a * a + b * b)]
            body.append('      <geom type="box" size="%s" rgba="%s" friction="%s" %s/>'
                        % (_vec(obj['half_extent'], '%.4f'), rgba, friction, groups))
        elif obj['shape'] == 'cylinder':
            r, h = obj['half_extent']
            inertia = [obj['mass'] / 12 * (3 * r * r + 4 * h * h)] * 2 + [obj['mass'] * r * r / 2]
            body.append('      <geom type="cylinder" size="%.4f %.4f" rgba="%s" friction="%s" %s/>'
                        % (r, h, rgba, friction, groups))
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
               '    <geom name="floor" type="plane" pos="0 0 %s" size="4 4 0.02" rgba="0.55 0.55 0.55 1" '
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

    def build(self):
        lines = ['<mujoco model="esp_robot_twin">',
                 '  <compiler angle="radian" meshdir="%s" autolimits="false" inertiafromgeom="false"/>'
                 % _escape(self.meshdir),
                 '  <option timestep="%s" integrator="implicitfast" cone="elliptic" impratio="10"/>'
                 % self.scene['physics']['timestep'],
                 '  <visual><global offwidth="1280" offheight="960"/><quality shadowsize="2048"/>'
                 '<headlight ambient="0.3 0.3 0.3" diffuse="0.55 0.55 0.55" specular="0.1 0.1 0.1"/></visual>']
        lines += self._assets()
        lines += self._world_lines()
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
