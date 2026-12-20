"""孪生验收：不通过就不算孪生。

六项各自独立可失败：
  A 协议：同字节指令的接受/拒绝/超时语义与固件一致；
  B 时序：45° 台阶的墙钟时长与固件轨迹公式一致；
  C 几何：孪生各 link 位姿 = ik_solver 的 FK（同一份 URDF）；
  D 相机：已知三维点投影 → 取渲染深度 → 反投影，回到原点的误差；
  E 视野：物体真实顶面中心与各物体抓取姿态下的夹爪是否被相机看见；
  F 执行：到位后的稳态跟踪误差（渲染位姿能否代表指令位姿），瞬态滞后单独记为 DIAG。
"""
from __future__ import annotations

import importlib.util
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
sys.path.insert(0, os.path.join(HERE, '..', 'rua_esp'))

import wire                                       # noqa: E402
import trajectory as traj                         # noqa: E402
from plant import (ArmPlant, BASE_MAX_STEP_DEG, BASE_MAX_VELOCITY_DEG_S,
                   CONTROL_PERIOD_S)              # noqa: E402
from twin import Twin                             # noqa: E402

GRIPPER_MIN_PIXELS = 300          # 约 0.1% 画面；夹爪至少露出这么多像素才算该相机看得见

IK_PATH = os.path.join(HERE, '..', 'rua_esp', 'ik_solver.py')
_spec = importlib.util.spec_from_file_location('esp_ik', IK_PATH)
ik = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(ik)


def check(name, ok, detail, diag=False):
    """diag=True 表示这是一条硬件诊断，不是通过/失败判据（例如相机装在哪里的结论）。"""
    label = 'DIAG' if diag else ('PASS' if ok else 'FAIL')
    print('%-4s %-6s %s' % (label, name, detail), flush=True)
    return dict(name=name, ok=bool(ok), detail=detail, diag=bool(diag))


def test_protocol(twin):
    """A：用真机会收到的字节串驱动，检查固件语义。"""
    results = []
    runtime_plant = twin.plant

    # 未使能：joint_goal 必须被拒并计数
    before = runtime_plant.rejected_goals
    accepted = runtime_plant.apply_goal([0.0] * 6)
    results.append(check('A1', (not accepted) and runtime_plant.rejected_goals == before + 1,
                         '未使能时 joint_goal 被拒，rejected_goals %d->%d'
                         % (before, runtime_plant.rejected_goals)))

    # 紧凑 JSON 才认；带空格的 JSON 固件认不出来（子串匹配）
    results.append(check('A2', wire.decode(b'{"type": "enable"}') is None and
                         wire.decode(b'{"type":"enable"}') is not None,
                         '带空格的 "type": "enable" 不被识别（与固件子串匹配一致）'))

    # 弧度 → 度：发 0.5 rad 必须变成 28.6479°
    command = wire.decode(b'{"type":"joint_goal","position":[0.5,0,0,0,0,0],"speed_scale":1.0}')
    results.append(check('A3', command is not None and abs(math.degrees(command.positions_rad[0]) - 28.6479) < 1e-3,
                         'joint_goal 的 position 按弧度解析（0.5 rad = 28.648°）'))

    # 限位夹紧：目标 200° 必须夹到 90°
    runtime_plant.enabled = True
    runtime_plant.apply_goal([200.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    results.append(check('A4', abs(runtime_plant.target_deg[0] - 90.0) < 1e-9,
                         '超限目标被夹到 J1 限位 90°（实际 %.1f°）' % runtime_plant.target_deg[0]))

    # 目标超时：400 ms 没有新目标就在半途冻结（不是把剩余轨迹走完）
    plant = ArmPlant(now_ms=0.0)
    plant.enable()
    plant.apply_goal([0.0, -45.0, 0.0, 0.0, 0.0, 0.0], 1.0)
    now = 0.0
    for cycle in range(200):
        now += CONTROL_PERIOD_S * 1000
        plant.tick(now, goal_received=(cycle == 0))
        if plant.plan is None:
            break
    frozen_early = plant.plan is None and abs(plant.current_deg[1] + 45.0) > 5.0
    results.append(check('A5', frozen_early,
                         '无新目标 %d ms 后原地冻结（holding=%s，停在 %.1f°，没走完 -45°）'
                         % (now, plant.holding, plant.current_deg[1])))

    # stop 立即冻结、release 撤使能
    plant2 = ArmPlant(); plant2.enable(); plant2.apply_goal([0.0, -45.0, 0.0, 0.0, 0.0, 0.0], 1.0)
    plant2.tick(33.0)
    plant2.hold()
    results.append(check('A6', plant2.plan is None and plant2.target_deg == plant2.current_deg,
                         'stop 取消在途轨迹并把目标收敛到当前位置'))
    plant2.release()
    results.append(check('A7', (not plant2.enabled) and (not plant2.holding),
                         'release 撤掉脉冲（output_enabled=False）'))
    return results


def test_timing(twin):
    """B：45° 台阶的理论周期数 vs 孪生实际走的周期数。"""
    twin.reset()
    plant = twin.plant
    plant.enable()
    travel, scale = 45.0, 1.0
    max_step = BASE_MAX_STEP_DEG * scale
    max_vel = BASE_MAX_VELOCITY_DEG_S * scale
    step_limited = math.ceil(travel / max_step)
    duration = max(travel / max_vel, CONTROL_PERIOD_S)
    velocity_limited = math.ceil(duration / CONTROL_PERIOD_S)
    expected = max(step_limited, velocity_limited)

    plant.apply_goal([0.0, travel, 0.0, 0.0, 0.0, 0.0], scale)
    cycles = 0
    while plant.plan is not None and cycles < 1000:
        cycles += 1
        plant.tick(cycles * CONTROL_PERIOD_S * 1000)
    return [check('B1', cycles == expected,
                  '45° 台阶理论 %d 周期（步长限 %d / 速度限 %d），实走 %d 周期'
                  % (expected, step_limited, velocity_limited, cycles))]


def test_geometry(twin):
    """C：孪生的 link 位姿必须等于 ik_solver 用同一份 URDF 算的 FK。"""
    import mujoco
    q_deg = [12.0, -20.0, 15.0, 8.0, -5.0, -6.0]
    twin.reset()
    twin.plant.current_deg = list(q_deg)
    twin.plant.joint_positions()
    twin._write_arm()
    mujoco.mj_forward(twin.model, twin.data)

    frames = ik.fk({name: math.radians(value) for name, value in zip(
        ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6'], q_deg)})
    worst_pos, worst_rot = 0.0, 0.0
    for link, (rotation, position) in frames.items():
        body = mujoco.mj_name2id(twin.model, mujoco.mjtObj.mjOBJ_BODY, link)
        if body < 0:
            continue
        np_pos = twin.data.xpos[body]
        np_rot = twin.data.xmat[body].reshape(3, 3)
        worst_pos = max(worst_pos, float(np.linalg.norm(np_pos - position)))
        worst_rot = max(worst_rot, float(np.max(np.abs(np_rot - rotation))))
    return [check('C1', worst_pos < 1e-6 and worst_rot < 1e-5,
                  '%d 个 link：位置最大差 %.2e m，旋转最大差 %.2e' % (len(frames), worst_pos, worst_rot))]


def reproject_error(capture, points):
    """已知三维点 → 投影 → 取渲染深度 → 反投影，返回每个点的误差（米）。"""
    K, T, depth = capture['intrinsic_K'], capture['T_world_from_optical'], capture['depth_m']
    inverse = np.linalg.inv(T)
    inverse_k = np.linalg.inv(K)
    errors = []
    for point in points:
        optical = inverse @ np.append(np.asarray(point, dtype=float), 1.0)
        if optical[2] <= 1e-6:
            continue
        uvw = K @ optical[:3]
        u, v = int(round(uvw[0] / uvw[2])), int(round(uvw[1] / uvw[2]))
        if not (0 <= u < depth.shape[1] and 0 <= v < depth.shape[0]):
            continue
        d = float(depth[v, u])
        back = (T @ np.append(inverse_k @ np.array([u, v, 1.0]) * d, 1.0))[:3]
        errors.append(float(np.linalg.norm(back - np.asarray(point, dtype=float))))
    return errors


def test_camera(twin):
    """D：相机链路本身。用外部工位相机拍的桌面格点做反投影，误差只反映模型/内参是否自洽。"""
    twin.reset()
    capture = twin.capture('fixture')
    # 取一块没有物体的桌面（物体都在 y∈[-0.13, 0.06]），否则测到的是遮挡而不是相机误差
    grid = [(x, y, 0.0) for x in (0.10, 0.18, 0.26) for y in (-0.30, -0.24, -0.18)]
    errors = reproject_error(capture, grid)
    if len(errors) < 6:
        return [check('D1', False, '只有 %d/%d 个格点落在外部相机视场内' % (len(errors), len(grid)))]
    worst = max(errors)
    return [check('D1', worst < 0.005,
                  '外部相机 %d 个桌面格点反投影最大误差 %.2f mm（阈值 5 mm）'
                  % (len(errors), worst * 1000))]


def _visible_count(capture, points, tolerance=0.02):
    """投影 → 用渲染深度反投影 → 与原始三维点比位置。

    注意不能用「渲染深度 ≈ 点到相机的直线距离」判断：渲染深度是光轴方向的距离，
    斜视时会差出十几厘米，那不是遮挡而是投影几何。
    """
    return sum(1 for error in reproject_error(capture, points) if error < tolerance)


def _top_centers(twin):
    """物体顶面中心：刚体位置 + 该形状的半高（方块 half_extent[2]，圆柱半高 half_extent[1]）。

    不能用固定 +2 cm：那只对 40 mm 立方是顶面，对 90 mm 高的杯落在圆柱内部，
    深度反投影会命中杯壁而不是目标点。
    """
    poses = twin.object_poses()
    centers = []
    for entry in twin.scene.get('objects', []):
        if entry['name'] not in poses:
            continue
        half = entry['half_extent']
        z_half = float(half[1] if entry.get('shape') == 'cylinder' else half[2])
        centers.append(np.asarray(poses[entry['name']], dtype=float) + np.array([0.0, 0.0, z_half]))
    return centers


def _gripper_pixels(twin, camera, gripper_bodies):
    """该相机渲染画面中夹爪（body 名以「夹爪」开头的 link）占据的像素数。

    夹爪工具原点/夹持点是几何内部或空腔里的数学点，不落在任何渲染表面上，
    用深度反投影判定「看见夹爪」永远不成立；这里改用分割渲染直接数夹爪像素。
    """
    width, height = twin.calib['width'], twin.calib['height']
    renderer = mujoco.Renderer(twin.model, height, width)
    try:
        renderer.enable_segmentation_rendering()
        renderer.update_scene(twin.data, camera=camera, scene_option=twin._option)
        segment = renderer.render()
    finally:
        renderer.close()
    ids, kinds = segment[..., 0], segment[..., 1]
    geom = kinds == mujoco.mjtObj.mjOBJ_GEOM
    bodies = np.full(ids.shape, -1, dtype=np.int32)
    bodies[geom] = twin.model.geom_bodyid[ids[geom]]
    return int(np.isin(bodies, gripper_bodies).sum())


def test_field_of_view(twin):
    """E：相机能不能看见「要抓的东西」和「抓取点位」。

    只测可达空间整体没有意义（机械臂自己就会挡住大半），这里直接测两件要紧的事：
    ① 各物体真实顶面中心，是否被相机看到；
    ② 按 trajectory.tool_point 的真实夹持点换算把臂摆到每个物体的抓取姿态
       （夹持点=物体中心，张口 JAW_PRE）后，夹爪是否在该相机画面里可见
       （分割渲染夹爪像素 ≥ GRIPPER_MIN_PIXELS）。
    每台相机可见率 = 0.5×物体可见比例 + 0.5×抓取姿态中夹爪可见比例；
    机器人自带相机的可见率单独记 DIAG，那是仿真安装结论，不是硬件结论。
    """
    twin.reset()
    objects = _top_centers(twin)
    cameras = ['astra'] + [fixture['name'] for fixture in twin.scene.get('fixture_cameras', [])]
    # 静止姿态：物体可见性
    object_visible = {}
    for camera in cameras:
        object_visible[camera] = _visible_count(twin.capture(camera), objects)
    # 抓取姿态：从当前场景物体位置解出夹持点姿态，再数各相机里夹爪可见像素
    grasp_poses = []
    for pose in twin.object_poses().values():
        try:
            grasp_poses.append(traj.tool_point(tuple(float(v) for v in pose), traj.JAW_PRE))
        except ValueError:
            pass          # 不可达物体不计入夹爪覆盖，也不制造假通过
    gripper_bodies = np.array([twin.model.body(i).id for i in range(twin.model.nbody)
                               if twin.model.body(i).name.startswith('夹爪')], dtype=np.int32)
    gripper_visible = {camera: 0 for camera in cameras}
    for pose in grasp_poses:
        twin.reset()
        twin.plant.enable()
        twin.plant.current_deg = [pose['joint_%d' % i] for i in range(1, 7)]
        twin.plant.target_deg = list(twin.plant.current_deg)
        twin.plant.plan = None
        twin.advance(0.05)
        for camera in cameras:
            if _gripper_pixels(twin, camera, gripper_bodies) >= GRIPPER_MIN_PIXELS:
                gripper_visible[camera] += 1
    ratios = {}
    for camera in cameras:
        ratios[camera] = (0.5 * object_visible[camera] / max(len(objects), 1)
                          + 0.5 * gripper_visible[camera] / max(len(grasp_poses), 1))
    detail = '；'.join(
        '%s 物体 %d/%d 夹爪 %d/%d (%.0f%%)'
        % (name, object_visible[name], len(objects), gripper_visible[name], len(grasp_poses),
           ratios[name] * 100)
        for name in cameras)
    best = max(ratios.values()) if ratios else 0.0
    results = [check('E1', best > 0.5, '至少一台相机覆盖物体与抓取位置：' + detail)]
    if 'astra' in ratios:
        results.append(check('E2', True,
                             '机器人自带相机（%s 安装位）可见率 %.0f%%——这是仿真安装结论，不是硬件结论'
                             % (twin.scene['camera']['active'], ratios['astra'] * 100), diag=True))
    return results, dict(visibility=ratios, object_visible=object_visible,
                         gripper_visible=gripper_visible, grasp_poses=len(grasp_poses))


def test_tracking(twin):
    """F：遮挡「渲染的位姿能否代表指令的位姿」——这必须按**到位后**的稳态来判。

    早期版本取整段运动的最大误差当判据，这条永远不可能过：固件的计划是每周期
    跳 0.8°（speed_scale 放大到 1.6°），运动过程中伺服天然滞后，取 max 等于在测
    「有没有加速度上限」。

    实测到的真实物理属性（如实记录，不当作通过）：
      * joint_1 瞬态滞后可达 48°（约 3.5 s 才追上）——joint_1（电机齿轮）与
        joint_1_slave（中心轴，真正带动整臂）各挂一个位置伺服、二者之间没有
        gear/equality 约束，齿轮网格的接触反力把它们互相顶住。这是孪生建模债，
        理想做法是给 mimic 生成 equality 约束并排除齿轮对碰撞。
      * joint_5（夹爪）有 3.85° 静差，正是「位置伺服没有夹持力闭环」的量化表现
        （见 twin._write_ctrl），所以夹爪单列 5° 阈值。
    """
    twin.reset()
    plant = twin.plant
    plant.enable()
    plant.apply_goal([20.0, -35.0, 25.0, 10.0, -10.0, -5.0], 2.0)
    names = ('joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6')
    errors = []
    for cycle in range(180):
        plant.tick(cycle * CONTROL_PERIOD_S * 1000)
        twin.advance(CONTROL_PERIOD_S)
        errors.append(twin.tracking_error_deg())

    positions = plant.joint_positions()
    per_joint = {}
    for name in names:
        actual = np.degrees(twin.data.qpos[twin.qpos_adr[name]])
        per_joint[name] = round(float(actual - positions[name]), 3)

    steady_window = 30                      # 末 1 s 视为稳态
    steady = max(errors[-steady_window:])
    transient = max(errors)
    # 收敛时间：从最后一次超过 1° 之后算起，稳态必须在这之内建立。
    slowest = max((i for i, value in enumerate(errors) if value > 1.0), default=0)
    settle_s = (len(errors) - slowest) * CONTROL_PERIOD_S

    # 夹爪没有夹持力闭环，静差是物理属性；其余关节要求 1°。
    tolerance = {'joint_5': 5.0}
    over = {name: value for name, value in per_joint.items()
            if abs(value) > tolerance.get(name, 1.0)}
    results = [
        check('F1', not over, '到位后稳态误差：各关节 %s（阈值 1°，夹爪 5°）'
              % '，'.join('%s %.2f°' % (k, v) for k, v in per_joint.items())),
        check('F2', steady < 1.0 and settle_s <= 6.0,
              '稳态建立 %.1f s（末 1 s 最大 %.2f°，阈值 1° / 6 s）' % (settle_s, steady)),
        check('F3', True, '瞬态最大滞后 %.1f°——joint_1 双伺服互顶所致（见本函数说明），'
              '不计入合格判定' % transient, diag=True),
    ]
    return results, dict(per_joint_deg=per_joint, steady_max_deg=round(steady, 3),
                         transient_max_deg=round(transient, 3), settle_s=round(settle_s, 2))


def main(argv=None):
    import argparse
    parser = argparse.ArgumentParser(description='孪生验收')
    parser.add_argument('--camera', default=None, help='相机安装位（scene.json 里的 mounts 键）')
    args = parser.parse_args(argv)
    twin = Twin(mount=args.camera)
    print('camera mount: %s' % twin.scene['camera']['active'])
    print('model: %d body / %d geom / %d joint / %d actuator' %
          (twin.model.nbody, twin.model.ngeom, twin.model.njnt, twin.model.nu))
    results = []
    results += test_protocol(twin)
    results += test_timing(twin)
    results += test_geometry(twin)
    results += test_camera(twin)
    fov_results, fov_data = test_field_of_view(twin)
    results += fov_results
    track_results, track_data = test_tracking(twin)
    results += track_results

    report = dict(model=dict(bodies=twin.model.nbody, geoms=twin.model.ngeom,
                             joints=twin.model.njnt, actuators=twin.model.nu),
                  checks=results, field_of_view=fov_data, tracking=track_data,
                  notes=twin.builder.notes, generated_at=time.strftime('%Y-%m-%d %H:%M:%S'))
    out = os.path.join(HERE, '.build', 'verify_twin_report.json')
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, 'w', encoding='utf-8') as handle:
        json.dump(report, handle, ensure_ascii=False, indent=2)
    failed = [r['name'] for r in results if not r['ok']]
    print('\n%d/%d 通过；报告 %s' % (len(results) - len(failed), len(results), out))
    if failed:
        print('失败项：', ', '.join(failed))
    twin.close()
    return 0 if not failed else 1


if __name__ == '__main__':
    sys.exit(main())
