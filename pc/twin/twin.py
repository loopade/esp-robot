"""孪生主体：URDF 几何 + 固件语义 + MuJoCo 物理 + Astra 相机。

分工要说清楚，否则「孪生」就是空话：
  * 关节角度由 plant.py（固件逻辑）给出，是**指令侧**；
  * MuJoCo 用位置伺服跟这条指令，是**执行侧**——接触、重力、舵机力矩都在这一层；
  * 相机用真实网格 + 真实内参渲染，RGB-D 直接可被感知代码消费。
两者之差（伺服滞后）是可以测的，验收脚本会给出上限，不做「渲染跟随遥测」的自欺。
"""
from __future__ import annotations

import json
import os
import threading
import time

import cv2
import mujoco
import numpy as np

import chassis as chassis_mod
import mjcf
import plant as plant_mod

HERE = os.path.dirname(os.path.abspath(__file__))
ASTRA = 'astra'
OVERVIEW = 'overview'


class Twin:
    def __init__(self, scene_path=mjcf.DEFAULT_SCENE, physics=True, mount=None, drop_objects=False):
        self.builder = mjcf.SceneBuilder(scene_path, mount=mount, drop_objects=drop_objects)
        self.xml = self.builder.build()
        self.model = mujoco.MjModel.from_xml_string(self.xml)
        self.data = mujoco.MjData(self.model)
        self.scene = self.builder.scene
        self.calib = mjcf.load_calibration(
            self.scene['camera']['calibration'] if os.path.isabs(self.scene['camera']['calibration'])
            else os.path.normpath(os.path.join(HERE, self.scene['camera']['calibration'])))
        # 从动轴传动关系以 URDF <mimic> 为唯一来源（Fusion Motion Link 导出）。
        self.mimic = {name: joint['mimic']
                      for name, joint in self.builder.robot['joints'].items()
                      if joint.get('mimic')}
        self.plant = plant_mod.ArmPlant(mimic=self.mimic)
        self.chassis = chassis_mod.ChassisPlant(self.scene.get('chassis'))
        self.physics = physics
        self.lock = threading.RLock()
        self._renderers = {}
        self._option = mujoco.MjvOption()
        self._option.geomgroup[3] = 0          # 碰撞体不参与渲染，只看视觉网格
        self.joint_names = list(self.plant.joint_positions().keys())
        self.qpos_adr = {name: int(self.model.jnt_qposadr[
            mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)]) for name in self.joint_names}
        self.ctrl_adr = {name: int(mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, 'servo_' + name))
                         for name in self.plant.joint_positions()}
        self.base_body = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, self.builder.robot['root'])
        self.base_jid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, 'base_freejoint')
        if self.base_body < 0 or self.base_jid < 0:
            raise ValueError('整机模型缺少 base_link freejoint，底盘被退化成固定基座')
        self.base_qa = int(self.model.jnt_qposadr[self.base_jid])
        self.base_da = int(self.model.jnt_dofadr[self.base_jid])
        self.astra_camera = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_CAMERA, ASTRA)
        self.reset()

    # ---- 状态同步 ----
    def reset(self):
        with self.lock:
            mujoco.mj_resetData(self.model, self.data)
            self.plant = plant_mod.ArmPlant(mimic=self.mimic)
            self.chassis = chassis_mod.ChassisPlant(self.scene.get('chassis'))
            self._write_arm()
            mujoco.mj_forward(self.model, self.data)

    def _write_arm(self):
        """运动学同步：把固件给出的角度直接写进 qpos（并清零速度）。

        只用于 reset() 建立初始状态，以及 physics=False 的纯运动学查询。
        **不能在物理推进中逐帧调用**：那样每一帧臂都是「瞬移到目标位」的无限刚性体，
        引擎只在一帧内结算穿透，接触无法把物体带走。实测夹持后抬升 20 mm，物体只动
        −0.9 mm（被表面刮过）；改为 _write_ctrl 后同一场景物体跟随 21.9 mm。
        """
        for name, value in self.plant.joint_positions().items():
            angle = np.radians(value)          # plant 用度（与固件一致），MuJoCo 用弧度
            self.data.qpos[self.qpos_adr[name]] = angle
            self.data.qvel[self.model.jnt_dofadr[
                mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)]] = 0.0
            if self.ctrl_adr[name] >= 0:
                self.data.ctrl[self.ctrl_adr[name]] = angle

    def _write_ctrl(self):
        """力驱动同步：只写位置伺服的目标角，关节角交给引擎积分。

        这样接触反力会反馈到关节（伺服刚度有限，会被物体顶住），物体才能被真的带走。
        位置伺服存在静差：夹持过盈时实测 jaw_act −77.7° 对指令 −82°，差 4.3°，
        正是指垫被压缩的那部分 —— 这个差就是「没有夹持力闭环」的量化表现。
        """
        for name, value in self.plant.joint_positions().items():
            if self.ctrl_adr[name] >= 0:
                self.data.ctrl[self.ctrl_adr[name]] = np.radians(value)

    def base_pose(self):
        """车身世界位姿：位置取车身原点，朝向取 +X 车头在地图平面的角度。"""
        with self.lock:
            position = self.data.xpos[self.base_body].copy()
            rotation = self.data.xmat[self.base_body].reshape(3, 3)
            yaw = float(np.arctan2(rotation[1, 0], rotation[0, 0]))
            return position, yaw

    def _write_chassis(self):
        """把底盘固件算出的平面运动写进 freejoint 的速度自由度。

        履带底盘是平面移动基座：控制器只命令 (x, y, yaw) 三个自由度；
        垂直自由度与俯仰/侧倾由重力 + 地面接触决定，控制器不写它们。
        旧版把 qvel[base+2]（垂直）每个子步覆写成 0，重力每步注入的 −g·dt
        被积分成持续下沉（scene_mobility 静止 2.5 s 下沉 49.6 mm）。
        保持 wx=wy=0 是履带车在平地上不俯仰/侧倾的平面约束，不是锁死底盘。
        """
        forward, yaw_rate = self.chassis.body_twist()
        _, yaw = self.base_pose()
        self.data.qvel[self.base_da:self.base_da + 2] = [
            np.cos(yaw) * forward, np.sin(yaw) * forward]
        self.data.qvel[self.base_da + 3:self.base_da + 5] = [0.0, 0.0]
        self.data.qvel[self.base_da + 5] = yaw_rate
        # qvel[base_da + 2]（垂直）刻意不写：交给重力与地面接触求解。

    def advance(self, seconds):
        """推进 physics 秒。

        physics=True：只写伺服目标（ctrl），关节角与接触由引擎积分 —— 臂是力驱动的，
        会被物体顶住、也能带动物体。
        physics=False：运动学直出，直接写 qpos 后 forward，不做接触求解。
        """
        with self.lock:
            if not self.physics:
                self._write_arm()
                mujoco.mj_forward(self.model, self.data)
                return
            self._write_ctrl()
            steps = max(1, int(round(seconds / self.model.opt.timestep)))
            for _ in range(steps):
                self._write_chassis()
                mujoco.mj_step(self.model, self.data)

    # ---- 相机 ----
    def _renderer(self, width, height):
        key = (width, height)
        if key not in self._renderers:
            renderer = mujoco.Renderer(self.model, height, width)
            # 首帧的渲染器创建与着色器编译是仿真器初始化开销，不属于相机采集延迟；
            # 建好后空渲染一帧预热，避免它落进 capture() 的采集计时窗口。
            renderer.update_scene(self.data)
            renderer.render()
            self._renderers[key] = renderer
        return self._renderers[key]

    def capture(self, camera=ASTRA, include_depth=True):
        """返回指定相机的 RGB 或 RGB-D。K 用标定文件里的真实值，T 由引擎正解给出。

        include_depth=False 时不渲染整帧深度（近场纯 RGB 契约：深度在源头关闭，
        不是取回后再丢弃）。T_base_from_optical 用同一锁内的车身位姿换算到
        base_link，和相机位姿同一时刻，供观测工具发布车身系三维点。
        """
        cam_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_CAMERA, camera)
        if cam_id < 0:
            raise ValueError('没有相机 %s' % camera)
        with self.lock:
            width, height = self.calib['width'], self.calib['height']
            renderer = self._renderer(width, height)
            # 采集时刻用本机单调钟（与 PC 侧过期判定同一时基），在渲染瞬间取；
            # 不用墙钟、不用帧计数器，也不用接收时间。渲染器初始化在计时之前。
            captured_at = time.monotonic()
            renderer.update_scene(self.data, camera=cam_id, scene_option=self._option)
            rgb = renderer.render().copy()
            depth = None
            if include_depth:
                renderer.enable_depth_rendering()
                try:
                    renderer.update_scene(self.data, camera=cam_id, scene_option=self._option)
                    depth = renderer.render().copy().astype(np.float32)
                finally:
                    renderer.disable_depth_rendering()
            cam_rot = self.data.cam_xmat[cam_id].reshape(3, 3).copy()
            cam_pos = self.data.cam_xpos[cam_id].copy()
            base_pos = self.data.xpos[self.base_body].copy()
            base_rot = self.data.xmat[self.base_body].reshape(3, 3).copy()
        # MuJoCo 相机：x 右、y 上、z 朝后；OpenCV 光学系：x 右、y 下、z 朝前。
        optical = np.stack([cam_rot[:, 0], -cam_rot[:, 1], -cam_rot[:, 2]], axis=1)
        transform = np.eye(4)
        transform[:3, :3] = optical
        transform[:3, 3] = cam_pos
        world_from_base = np.eye(4)
        world_from_base[:3, :3] = base_rot
        world_from_base[:3, 3] = base_pos
        base_from_optical = np.linalg.inv(world_from_base) @ transform
        return dict(rgb=rgb, depth_m=depth, intrinsic_K=self.intrinsic(),
                    T_world_from_optical=transform, T_base_from_optical=base_from_optical,
                    captured_at=captured_at, capture_clock='host_monotonic',
                    camera=camera, calibration_id=self.calib['calibration_id'])

    def intrinsic(self):
        return np.array([[self.calib['fx'], 0, self.calib['cx']],
                         [0, self.calib['fy'], self.calib['cy']],
                         [0, 0, 1]], dtype=np.float64)

    def camera_pose_world(self, camera=ASTRA):
        cam_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_CAMERA, camera)
        with self.lock:
            rot = self.data.cam_xmat[cam_id].reshape(3, 3).copy()
            pos = self.data.cam_xpos[cam_id].copy()
        return pos, rot

    def overview(self, width=640, height=480, camera=OVERVIEW):
        with self.lock:
            renderer = self._renderer(width, height)
            renderer.update_scene(self.data, camera=camera, scene_option=self._option)
            return renderer.render().copy()

    def object_poses(self):
        """物体位置：刚体取 body 原点，软体取全部顶点的质心（软体没有 body）。"""
        with self.lock:
            out = {}
            for entry in self.scene.get('objects', []):
                name = entry['name']
                bid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, name)
                if bid >= 0:
                    out[name] = self.data.xpos[bid].copy()
                    continue
                fid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_FLEX, name)
                if fid < 0:
                    continue
                start = int(self.model.flex_vertadr[fid])
                count = int(self.model.flex_vertnum[fid])
                out[name] = self.data.flexvert_xpos[start:start + count].mean(axis=0).copy()
            return out

    def tracking_error_deg(self):
        """执行侧与指令侧的差：位置伺服不是理想刚体，这个数要能说出来。"""
        with self.lock:
            error = 0.0
            for name in ('joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6'):
                actual = np.degrees(self.data.qpos[self.qpos_adr[name]])
                error = max(error, abs(actual - self.plant.joint_positions()[name]))
            return error

    # ---- 抓握约束 ----
    def grasp_welds(self):
        """scene.collision.grasp_weld 生成的 weld，名字形如 grasp_<物体名>。"""
        out = {}
        for k in range(self.model.neq):
            name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_EQUALITY, k) or ''
            if name.startswith('grasp_'):
                out[name[len('grasp_'):]] = k
        return out

    def lock_grasp(self, name):
        """把物体相对夹爪的当前位姿锁进 weld 并激活。

        真机的「夹住」由舵机堵转电流触发；孪生没有电流，用约束显式表达这个离散事件。
        必须在闭合到位之后调用：relpose 取的是**调用瞬间**的相对位姿，不会把物体瞬移。
        """
        with self.lock:
            weld = self.grasp_welds()
            if name not in weld:
                raise ValueError('场景里没有 %s 的抓握约束（scene.collision.grasp_weld 未配置）' % name)
            k = weld[name]
            b1 = int(self.model.eq_obj1id[k])
            b2 = int(self.model.eq_obj2id[k])
            pos1, rot1, quat1 = self.data.xpos[b1], self.data.xmat[b1].reshape(3, 3), self.data.xquat[b1]
            rel_pos = rot1.T @ (self.data.xpos[b2] - pos1)
            rel_quat = np.zeros(4)
            mujoco.mju_mulQuat(rel_quat, np.concatenate(([quat1[0]], -quat1[1:])), self.data.xquat[b2])
            self.model.eq_data[k, 3:6] = rel_pos
            self.model.eq_data[k, 6:10] = rel_quat
            self.data.eq_active[k] = 1
            return dict(object=name, rel_pos_mm=[round(float(v) * 1000, 2) for v in rel_pos],
                        distance_to_jaw_mm=round(float(np.linalg.norm(rel_pos)) * 1000, 2))

    def unlock_grasp(self, name):
        with self.lock:
            weld = self.grasp_welds()
            if name in weld:
                self.data.eq_active[weld[name]] = 0

    def grasp_locked(self, name):
        weld = self.grasp_welds()
        return bool(name in weld and self.data.eq_active[weld[name]])

    def close(self):
        for renderer in self._renderers.values():
            renderer.close()
        self._renderers.clear()


class TwinRuntime:
    """把 「收包 → 固件周期 → 物理推进 → 遥测」串成一个 30 Hz 循环。

    控制周期与固件一致（33 ms），遥测 100 ms。时间用 time.monotonic()，
    不用 time.time()，避免系统对时打断 400 ms 超时判定。
    """

    def __init__(self, twin, udp_socket=None, chassis_socket=None, chassis_enabled=True):
        self.twin = twin
        self.socket = udp_socket
        self.chassis_socket = chassis_socket
        self.chassis_enabled = chassis_enabled
        self.running = False
        self.peer = None
        self.peer_at = 0.0
        self.last_telemetry_ms = 0.0
        self.last_chassis_ms = None
        self.cycle_ms = 33.0
        self.stats = dict(cycles=0, goals=0, rejected=0, max_cycle_ms=0.0, tracking_error_deg=0.0,
                          chassis_packets=0, chassis_ignored=0)

    def step_once(self, now_ms):
        """复刻固件 control_loop 的一个周期。"""
        twin = self.twin
        state = twin.plant
        goal_received = False
        chassis_packets = self.drain_chassis()
        if not self.chassis_enabled:
            self.stats['chassis_ignored'] += len(chassis_packets)
            chassis_packets = []
        self.stats['chassis_packets'] += len(chassis_packets)
        if self.last_chassis_ms is None:
            self.last_chassis_ms = now_ms
        period = twin.chassis.spec['control_period_s'] * 1000.0
        used = False
        while self.last_chassis_ms + period <= now_ms:
            self.last_chassis_ms += period
            twin.chassis.tick(self.last_chassis_ms, chassis_packets if not used else [])
            used = True
        with twin.lock:
            for command in self.drain_commands():
                goal_received = self._apply(command) or goal_received
            state.tick(now_ms, goal_received)
            twin.advance(self.cycle_ms / 1000.0)
            error = twin.tracking_error_deg()
        telemetry = state.telemetry()
        self.stats['cycles'] += 1
        self.stats['tracking_error_deg'] = max(self.stats['tracking_error_deg'], error)
        return telemetry

    def drain_commands(self):
        if self.socket is None:
            return []
        import wire
        out = []
        while True:
            try:
                payload, peer = self.socket.recvfrom(2048)
            except BlockingIOError:
                return out
            except (ConnectionResetError, ConnectionAbortedError):
                # Windows 特有：之前发给已关闭对端的遥测引来的 ICMP unreachable，
                # 会在下一次 recvfrom 上抛 10054。真机固件没有这种情况，
                # 但服务端不能被一个瞬态错误打断控制循环。
                return out
            command = wire.decode(payload)
            if command is not None:
                self.peer = peer
                self.peer_at = time.monotonic()
                out.append(command)
        return out

    def drain_chassis(self):
        """收 4210 的 AUT1 原始字节；解析规则与 chassis/src/main.rs 同源。"""
        if self.chassis_socket is None:
            return []
        out = []
        while True:
            try:
                payload, _peer = self.chassis_socket.recvfrom(64)
            except BlockingIOError:
                return out
            except (ConnectionResetError, ConnectionAbortedError):
                return out
            out.append(payload)
        return out

    def peer_fresh(self, max_age_s=10.0):
        """对端过期就别再单播了：往已关闭的端口发 UDP 会持续引来 ICMP 干扰。"""
        return self.peer is not None and (time.monotonic() - self.peer_at) < max_age_s

    def _apply(self, command):
        state = self.twin.plant
        if command.kind == 'enable':
            return state.enable()
        if command.kind == 'release':
            state.release()
            return False
        if command.kind == 'stop':
            state.hold()
            return False
        if command.kind == 'limits':
            state.set_limits(command.min_deg, command.max_deg)
            return False
        if command.kind == 'startup_pose':
            state.startup_deg = [v * 180.0 / np.pi for v in command.positions_rad]
            state.calibrated = True
            return False
        if command.kind == 'goal':
            accepted = state.apply_goal([v * 180.0 / np.pi for v in command.positions_rad],
                                        command.speed_scale)
            self.stats['goals'] += int(accepted)
            self.stats['rejected'] += int(not accepted)
            return accepted
        return False
