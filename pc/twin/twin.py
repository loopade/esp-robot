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
    def __init__(self, scene_path=mjcf.DEFAULT_SCENE, physics=True, mount=None):
        self.builder = mjcf.SceneBuilder(scene_path, mount=mount)
        self.xml = self.builder.build()
        self.model = mujoco.MjModel.from_xml_string(self.xml)
        self.data = mujoco.MjData(self.model)
        self.scene = self.builder.scene
        self.calib = mjcf.load_calibration(
            self.scene['camera']['calibration'] if os.path.isabs(self.scene['camera']['calibration'])
            else os.path.normpath(os.path.join(HERE, self.scene['camera']['calibration'])))
        self.plant = plant_mod.ArmPlant()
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
            self.plant = plant_mod.ArmPlant()
            self.chassis = chassis_mod.ChassisPlant(self.scene.get('chassis'))
            self._write_arm()
            mujoco.mj_forward(self.model, self.data)

    def _write_arm(self):
        """把固件给出的角度写进引擎：qpos 供渲染/接触初值，ctrl 供位置伺服。"""
        for name, value in self.plant.joint_positions().items():
            angle = np.radians(value)          # plant 用度（与固件一致），MuJoCo 用弧度
            self.data.qpos[self.qpos_adr[name]] = angle
            self.data.qvel[self.model.jnt_dofadr[
                mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)]] = 0.0
            if self.ctrl_adr[name] >= 0:
                self.data.ctrl[self.ctrl_adr[name]] = angle

    def base_pose(self):
        """车身世界位姿：位置取车身原点，朝向取 +X 车头在地图平面的角度。"""
        with self.lock:
            position = self.data.xpos[self.base_body].copy()
            rotation = self.data.xmat[self.base_body].reshape(3, 3)
            yaw = float(np.arctan2(rotation[1, 0], rotation[0, 0]))
            return position, yaw

    def _write_chassis(self):
        """把底盘固件算出的轮速写进 freejoint 的速度自由度，再由物理引擎积分。"""
        forward, yaw_rate = self.chassis.body_twist()
        _, yaw = self.base_pose()
        linear = np.array([np.cos(yaw) * forward, np.sin(yaw) * forward, 0.0])
        self.data.qvel[self.base_da:self.base_da + 3] = linear
        self.data.qvel[self.base_da + 3:self.base_da + 6] = [0.0, 0.0, yaw_rate]

    def advance(self, seconds):
        """推进 physics 秒。关节目标取自 plant 当前值，接触与重力在引擎里解。"""
        with self.lock:
            self._write_arm()
            if not self.physics:
                mujoco.mj_forward(self.model, self.data)
                return
            steps = max(1, int(round(seconds / self.model.opt.timestep)))
            for _ in range(steps):
                self._write_chassis()
                mujoco.mj_step(self.model, self.data)

    # ---- 相机 ----
    def _renderer(self, width, height):
        key = (width, height)
        if key not in self._renderers:
            self._renderers[key] = mujoco.Renderer(self.model, height, width)
        return self._renderers[key]

    def capture(self, camera=ASTRA):
        """返回指定相机的 RGB-D。K 用标定文件里的真实值，T 由引擎正解给出。"""
        cam_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_CAMERA, camera)
        if cam_id < 0:
            raise ValueError('没有相机 %s' % camera)
        with self.lock:
            width, height = self.calib['width'], self.calib['height']
            renderer = self._renderer(width, height)
            renderer.update_scene(self.data, camera=cam_id, scene_option=self._option)
            rgb = renderer.render().copy()
            renderer.enable_depth_rendering()
            renderer.update_scene(self.data, camera=cam_id, scene_option=self._option)
            depth = renderer.render().copy()
            renderer.disable_depth_rendering()
            cam_rot = self.data.cam_xmat[cam_id].reshape(3, 3).copy()
            cam_pos = self.data.cam_xpos[cam_id].copy()
        # MuJoCo 相机：x 右、y 上、z 朝后；OpenCV 光学系：x 右、y 下、z 朝前。
        optical = np.stack([cam_rot[:, 0], -cam_rot[:, 1], -cam_rot[:, 2]], axis=1)
        transform = np.eye(4)
        transform[:3, :3] = optical
        transform[:3, 3] = cam_pos
        return dict(rgb=rgb, depth_m=depth.astype(np.float32), intrinsic_K=self.intrinsic(),
                    T_world_from_optical=transform, camera=camera,
                    calibration_id=self.calib['calibration_id'])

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

    def overview(self, width=640, height=480):
        with self.lock:
            renderer = self._renderer(width, height)
            renderer.update_scene(self.data, camera=OVERVIEW, scene_option=self._option)
            return renderer.render().copy()

    def object_poses(self):
        with self.lock:
            out = {}
            for name in self.scene.get('objects', []):
                bid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, name['name'])
                out[name['name']] = self.data.xpos[bid].copy()
            return out

    def tracking_error_deg(self):
        """执行侧与指令侧的差：位置伺服不是理想刚体，这个数要能说出来。"""
        with self.lock:
            error = 0.0
            for name in ('joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6'):
                actual = np.degrees(self.data.qpos[self.qpos_adr[name]])
                error = max(error, abs(actual - self.plant.joint_positions()[name]))
            return error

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
