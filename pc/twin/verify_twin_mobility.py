"""任务 T 独立验收：整机移动、车载观测与反证。

判据来自 GOOSE_ARCHITECTURE.md 第 5.2 节与任务 T 行：
  * 底盘用 AUT1 正常指令行驶/转向/停车，禁止直接改车身位姿或搬动目标；
  * 用车载 Astra 画核对世界静止靶标，独立参考由相机位姿+内参投影给出；
  * 屏蔽底盘执行后，同一段位移检查必须失败（AGENTS.md 第 10 条）。
不启动外部俯视相机；仿真真值只进本脚本的独立评测，不喂给被验证对象。
"""
from __future__ import annotations

import json
import math
import os
import socket
import sys
import time

import mujoco
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import chassis as chassis_mod        # noqa: E402
import wire                          # noqa: E402
from twin import Twin, TwinRuntime   # noqa: E402

SCENE = os.path.join(HERE, 'scene_mobility.json')
REPORT = os.path.join(HERE, '.build', 'verify_twin_mobility_report.json')
TARGET = 'landmark_red'
CYCLE_MS = 33.0


def check(name, ok, detail):
    label = 'PASS' if ok else 'FAIL'
    print('%-4s %-4s %s' % (label, name, detail), flush=True)
    return dict(name=name, ok=bool(ok), detail=detail)


def udp_socket():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(('127.0.0.1', 0))
    sock.setblocking(False)
    return sock, sock.getsockname()[1]


class Rig:
    def __init__(self, chassis_enabled=True):
        self.twin = Twin(scene_path=SCENE)
        self.arm_sock, self.arm_port = udp_socket()
        self.chassis_sock, self.chassis_port = udp_socket()
        self.sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.runtime = TwinRuntime(self.twin, self.arm_sock, self.chassis_sock, chassis_enabled)
        self.next_ms = 1000.0
        self.sequence = 1

    def run(self, seconds, left=0, right=0, armed=False, arm_goal=None):
        cycles = max(1, int(round(seconds * 1000.0 / CYCLE_MS)))
        if arm_goal is not None:
            self.sender.sendto(wire.encode_simple('enable'), ('127.0.0.1', self.arm_port))
            self.sender.sendto(wire.encode_goal(arm_goal), ('127.0.0.1', self.arm_port))
        for _ in range(cycles):
            packet = chassis_mod.encode_packet(self.sequence, left, right, armed)
            self.sequence = (self.sequence + 1) & 0xffff
            self.sender.sendto(packet, ('127.0.0.1', self.chassis_port))
            self.runtime.step_once(self.next_ms)
            self.next_ms += CYCLE_MS

    def pose(self):
        position, yaw = self.twin.base_pose()
        return np.asarray(position), float(yaw)

    def target(self):
        return np.asarray(self.twin.object_poses()[TARGET])

    def close(self):
        self.twin.close()
        for sock in (self.arm_sock, self.chassis_sock, self.sender):
            sock.close()


def target_pixel(capture, target):
    """靶标在车载画面中的观测质心与独立投影，二者都用同一帧的 K/T。"""
    K, T = capture['intrinsic_K'], capture['T_world_from_optical']
    optical = np.linalg.inv(T) @ np.append(np.asarray(target, dtype=float), 1.0)
    uvw = K @ optical[:3]
    projected = np.asarray([uvw[0] / uvw[2], uvw[1] / uvw[2]])
    rgb = capture['rgb']
    mask = ((rgb[:, :, 0] > 180) & (rgb[:, :, 1] < 100) & (rgb[:, :, 2] < 100))
    ys, xs = np.nonzero(mask)
    centroid = np.asarray([xs.mean(), ys.mean()]) if len(xs) else np.array([np.nan, np.nan])
    return projected, centroid, len(xs)


def angle_between(a, b):
    a, b = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
    cosine = float(np.clip(np.dot(a, b) / (np.linalg.norm(a) * np.linalg.norm(b)), -1, 1))
    return math.degrees(math.acos(cosine))


def main():
    results, trajectory, observation = [], [], {}
    rig = Rig()
    print('scene: %s' % SCENE)
    print('model: %d link / %d joint / %d body / %d qpos'
          % (len(rig.twin.builder.robot['links']), len(rig.twin.builder.robot['joints']),
             rig.twin.model.nbody, rig.twin.model.nq))
    # 2026-12-20 重新导出后新增 camera_optical_frame 纯坐标系 link（无质量、fixed joint）。
    # 它是光学系 TF 帧，不参与动力学；link/joint 计数由 24/23 变为 25/24。
    results.append(check('T0', len(rig.twin.builder.robot['links']) == 25
                         and len(rig.twin.builder.robot['joints']) == 24
                         and rig.twin.base_jid >= 0,
                         'Fusion 资产 25 link/24 joint（含 1 个无质量光学系 link），base_link 有 freejoint'))
    if not results[-1]['ok']:
        rig.close()
        return 1

    rig.run(0.5)                      # 先让车身落到地面，之后的所有位移都从静止基准算起

    # 静止对照（根假设检验）：底盘零指令时，车身与光心的三维位姿、静止靶标像素都必须不动。
    # 旧的 T1–T8 全是「运动」或「投影 vs 观测」的自洽指标，相机整体下沉时它们照样通过；
    # 这一项在根假设错误（底盘悬空 / 控制器覆写垂直速度）时必然失败（AGENTS.md 第 10 条）。
    static_start_pos, _ = rig.pose()
    static_start_capture = rig.twin.capture('astra')
    _, static_start_centroid, _ = target_pixel(static_start_capture, rig.target())
    rig.run(2.5)                      # 全零指令，持续 2.5 s
    static_end_pos, _ = rig.pose()
    static_end_capture = rig.twin.capture('astra')
    _, static_end_centroid, _ = target_pixel(static_end_capture, rig.target())
    body_shift = float(np.linalg.norm(np.asarray(static_end_pos) - np.asarray(static_start_pos)))
    cam_shift = float(np.linalg.norm(
        static_end_capture['T_world_from_optical'][:3, 3]
        - static_start_capture['T_world_from_optical'][:3, 3]))
    pixel_shift = float(np.linalg.norm(static_end_centroid - static_start_centroid))
    results.append(check('T0s', body_shift < 1e-3 and cam_shift < 1e-3 and pixel_shift < 1.0,
                         '零指令 2.5 s：车身位移 %.6f m、光心位移 %.6f m、静止靶标像素 %.2f px'
                         '（阈值 <1e-3 m / <1e-3 m / <1 px）' % (body_shift, cam_shift, pixel_shift)))

    start_pos, start_yaw = rig.pose()
    start_capture = rig.twin.capture('astra')
    start_proj, start_centroid, start_pixels = target_pixel(start_capture, rig.target())
    gripper = mujoco.mj_name2id(rig.twin.model, mujoco.mjtObj.mjOBJ_BODY, '夹爪_1')
    start_gripper = rig.twin.data.xpos[gripper].copy()
    start_camera_direction = start_capture['T_world_from_optical'][:3, 2].copy()
    start_target = rig.target()

    # 行驶：正常 AUT1，左右同号；只断言方向，不把未标定的绝对速度当真值。
    rig.run(2.5, left=1000, right=1000, armed=True)
    drive_pos, drive_yaw = rig.pose()
    forward = float(drive_pos[0] - start_pos[0])
    lateral = float(drive_pos[1] - start_pos[1])
    yaw_change = abs(math.degrees(drive_yaw - start_yaw))
    trajectory.append(dict(phase='drive', position=drive_pos.tolist(), yaw_deg=math.degrees(drive_yaw)))
    results.append(check('T1', forward > 0.08 and abs(lateral) < 0.02 and yaw_change < 3.0,
                         '直行 Δx=%.4f m、横移=%.4f m、朝向变化=%.2f°（阈值 >0.08/<0.02/<3）'
                         % (forward, lateral, yaw_change)))

    # 停车：发 disarm 包，等 slew 归零；再观察一段确认不再位移。
    rig.run(0.6, left=1000, right=1000, armed=False)
    parked_pos, parked_yaw = rig.pose()
    rig.run(0.6)
    still_pos, _ = rig.pose()
    coast = float(np.linalg.norm(still_pos[:2] - parked_pos[:2]))
    telemetry = rig.twin.chassis.telemetry()
    results.append(check('T2', coast < 0.005 and telemetry['state'] in ('disarmed', 'failsafe'),
                         '停车后 0.6 s 位移 %.5f m，底盘状态 %s' % (coast, telemetry['state'])))

    # 转向：左右反号；原地差速应主要改变朝向，不应产生等量的平移。
    turn_start_pos, turn_start_yaw = rig.pose()
    rig.run(0.8, left=-500, right=500, armed=True)
    rig.run(0.4, left=0, right=0, armed=False)
    turn_pos, turn_yaw = rig.pose()
    turn_deg = abs(math.degrees(turn_yaw - turn_start_yaw))
    turn_shift = float(np.linalg.norm(turn_pos[:2] - turn_start_pos[:2]))
    trajectory.append(dict(phase='turn', position=turn_pos.tolist(), yaw_deg=math.degrees(turn_yaw)))
    results.append(check('T3', turn_deg > 8.0 and turn_shift < 0.03,
                         '转向 Δyaw=%.2f°、平移=%.4f m（阈值 >8°/<0.03）' % (turn_deg, turn_shift)))

    # 车载画面：独立参考是同一帧的相机位姿 + 标定内参，上报不参与检测。
    parked_capture = rig.twin.capture('astra')
    parked_proj, parked_centroid, parked_pixels = target_pixel(parked_capture, rig.target())
    projected_shift = parked_proj - start_proj
    observed_shift = parked_centroid - start_centroid
    delta_projected = float(np.linalg.norm(observed_shift - projected_shift))
    pixel_change = float(np.linalg.norm(observed_shift))
    good_samples = start_pixels > 50 and parked_pixels > 50 and all(np.isfinite(start_centroid)) \
        and all(np.isfinite(parked_centroid))
    results.append(check('T4', good_samples and delta_projected < 12.0 and pixel_change > 15.0,
                         '靶标像素变化 %.1f px，与独立投影差 %.1f px；前/后有效红像素 %d/%d'
                         % (pixel_change, delta_projected, start_pixels, parked_pixels)))
    observation = dict(start_projection=start_proj.tolist(), start_centroid=start_centroid.tolist(),
                       parked_projection=parked_proj.tolist(), parked_centroid=parked_centroid.tolist(),
                       projected_shift=projected_shift.tolist(), observed_shift=observed_shift.tolist())

    # 随动：机械臂世界位姿随底盘走。
    end_gripper = rig.twin.data.xpos[gripper].copy()
    gripper_shift = np.linalg.norm((end_gripper - start_gripper)[:2] - (parked_pos - start_pos)[:2])
    results.append(check('T5', gripper_shift < 0.02,
                         '夹爪随车平移与车身位移差 %.4f m（阈值 0.02）' % gripper_shift))
    # 本场景把相机挂在 base_link（等价于 J6 锁 0°），所以它的世界朝向只随底盘 yaw 变。
    # 旧版此项下发 joint_6=15° 并把前一步转向残留的 26.63° 记成云台效果——那是假验证。
    # 真机相机确实挂在 joint_6 上（见 pc/twin/README.md），但本场景的 mount 不跟 J6，
    # 且 URDF(-28…0) 与固件(0…+28) 符号冲突、仿真已锁 0，不能拿它声明车载相机的俯仰能力。
    # 故此项只核对「相机朝向变化等于底盘 yaw 变化」。
    end_camera_direction = rig.twin.capture('astra')['T_world_from_optical'][:3, 2]
    tilt = angle_between(start_camera_direction, end_camera_direction)
    expected = turn_deg  # 相机水平朝向与车身 yaw 同步
    results.append(check('T6', abs(tilt - expected) < 3.0 and turn_deg > 8.0,
                         '车载相机朝向变化 %.2f° ≈ 底盘转向 %.2f°（差 <3°；本场景相机挂 base_link）'
                         % (tilt, expected)))

    target_drift = float(np.linalg.norm(rig.target() - start_target))
    results.append(check('T7', target_drift < 1e-6,
                         '世界靶标位置漂移 %.9f m，目标未被移动' % target_drift))

    # 反证：同样的底盘指令，接到屏蔽执行的孪生上，位移检查必须失败。
    negative = Rig(chassis_enabled=False)
    negative.run(0.5)
    neg_start, _ = negative.pose()
    negative.run(2.5, left=1000, right=1000, armed=True)
    neg_end, _ = negative.pose()
    neg_forward = float(neg_end[0] - neg_start[0])
    ignored = negative.runtime.stats['chassis_ignored']
    negative.close()
    results.append(check('T8', neg_forward < 0.01 and ignored > 0,
                         '屏蔽底盘执行后 Δx=%.5f m（位移检查失败）、忽略 %d 包' % (neg_forward, ignored)))

    rig.close()
    report = dict(scene=SCENE, checks=results, trajectory=trajectory, observation=observation,
                  chassis_spec=rig.twin.chassis.spec,
                  notes=rig.twin.builder.notes + rig.twin.builder.assumed,
                  generated_at=time.strftime('%Y-%m-%d %H:%M:%S'))
    os.makedirs(os.path.dirname(REPORT), exist_ok=True)
    with open(REPORT, 'w', encoding='utf-8') as handle:
        json.dump(report, handle, ensure_ascii=False, indent=2)
    failed = [item['name'] for item in results if not item['ok']]
    print('\n%d/%d 通过；报告 %s' % (len(results) - len(failed), len(results), REPORT))
    if failed:
        print('失败项：', ', '.join(failed))
    return 0 if not failed else 1


if __name__ == '__main__':
    sys.exit(main())
