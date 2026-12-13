"""固定策略：经框架工具层执行一条抓取。

链路：``Robot().call('move_joints')`` → 工具层 joint 序列 → EnvironmentService(18760)
→ ``backend.step_native`` → ``ArmLink`` UDP → 孪生（或真机）→ 固件协议。

为什么每个 waypoint 单独一次工具调用：工具每次返回 1 张 RGB 图，框架 monitor 按
工具调用逐帧推送——一次塞 18 个点只出 1 帧，「右边实时视频」就退化成一张快照。

为什么不用框架自带的 grasp 工具：那只有开度语义，本夹爪 fixed 无开度反馈，
抓取只能按关节角序列下发。

纪律：不结单（不调 finish）。关节到位不等于把东西抓起来了，环境侧没有物体真值，
声称成功就是编造。是否抓起来由人看 monitor 画面判定。
"""
from __future__ import annotations

import json
import math
import os
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent                      # pc/rua_esp
sys.path.insert(0, str(ROOT))

import trajectory as tj                 # noqa: E402
from uni_robot_agent.execution.code_as_policy import Robot  # noqa: E402

# 标定值（出处：2026-12-13 抓取实验，见 trajectory.py 顶部）。
GRASP_Z_MM = float(os.environ.get('GRASP_Z_MM', '130'))
SHIFT_X_MM = float(os.environ.get('SHIFT_X_MM', '0'))
LIFT_STEPS = int(os.environ.get('LIFT_STEPS', '4'))
JAW_PRE = float(os.environ.get('JAW_OPEN_DEG', str(tj.JAW_PRE)))
JAW_HOLD = float(os.environ.get('JAW_HOLD_DEG', str(tj.JAW_HOLD)))


def build_waypoints():
    """返回 18 个 6 弧度目标：中转 → 预位 → 接近 → 闭合 → 抬升。"""
    traj = tj.build(grasp_z_mm=GRASP_Z_MM, shift_x_mm=SHIFT_X_MM,
                    lift_steps=LIFT_STEPS, jaw_pre=JAW_PRE)
    waypoints = [traj.deg_target(tj.TRANSIT)]                     # ① 竖直中转
    waypoints.append(traj.deg_target(tj.tool_point(traj.approach[0], JAW_PRE)))  # ② 预位
    for point in traj.approach[1:]:                               # ③ 直线接近
        waypoints.append(traj.deg_target(tj.tool_point(point, JAW_PRE)))
    for angle in tj.close_series(JAW_PRE, JAW_HOLD):              # ④ 分步闭合
        # 闭合只动 J5，其余关节保持在接近末位的角度。
        target = list(waypoints[-1])
        target[4] = math.radians(angle)
        waypoints.append(target)
    for point in traj.lift[1:]:                                   # ⑤ 弧线抬升
        waypoints.append(traj.deg_target(tj.tool_point(point, JAW_HOLD)))
    return waypoints


def main():
    waypoints = build_waypoints()
    pause = float(os.environ.get('STEP_PAUSE_S', '1.2'))
    summary = {'tool_calls': 0, 'total_waypoints': len(waypoints), 'note': '未结单'}
    try:
        with Robot() as robot:
            for index, target in enumerate(waypoints):
                result = robot.call('move_joints', waypoints=[target])
                summary['tool_calls'] += 1
                feedback = result.data.get('feedback', {}) if isinstance(result.data, dict) else {}
                if not feedback.get('all_arrived', False):
                    summary['stopped_at'] = index
                    summary['reason'] = 'waypoint 未到位'
                    break
                # 留间隔让观看者看清推进；monitor 的帧就是靠这里逐帧落图的。
                time.sleep(pause)
            print('[grasp] ' + json.dumps(summary, ensure_ascii=False, default=str), flush=True)
    finally:
        (ROOT / 'runs' / 'policy_summary.json').parent.mkdir(parents=True, exist_ok=True)
        (ROOT / 'runs' / 'policy_summary.json').write_text(
            json.dumps(summary, ensure_ascii=False, indent=2, default=str), encoding='utf-8')


if __name__ == '__main__':
    main()
