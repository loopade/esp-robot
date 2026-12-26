"""核心产出：真正连续的端到端策略——触发判断→移动→停靠重新观测→抓取规划→执行。

和此前几轮工作的根本区别（用户 12-25 晚指出的问题）：下面 5 步全部在**同一个 episode**
里依次通过真实框架工具调用完成（``Robot().call(...)``），不是分开跑几个独立验证脚本再
事后拼起来。全程不允许绕开框架直接操作仿真对象/发原始 UDP 包——底盘和抓取都已经有
框架工具（``drive_chassis``/``move_joints``），没有理由绕开。

链路：
  1. ``look('rgbd')`` + ``locate(text=...)``：象征性触发判断（证明这一步真的经过框架
     工具调用，不是预先写死的分支）。从主卧起点大概率看不到客厅里的目标，这是诚实的
     "没看到"，不是脚本缺陷。
  2. ``drive_chassis`` × 2（单次最长 30s，目标总距离需要约 46s，拆成两次调用）：开环
     从主卧直行驶向客厅停车参考点，不假装知道到哪了。
  3. 停车后 ``look('rgbd')`` + ``locate(text=...)`` **重新观测**（不是复用移动前的旧
     观测）：确认目标存在、拿到车身系三维坐标。
  4. ``reachability.plan_from_observation()``：用观测到的点规划抓取路径。策略侧没有
     仿真真值可用，``collision_check=None``——诚实地只能拿到 ``path_unverified``（IK
     有解但没有碰撞模型验证路径），不冒充 ``reachable``。
  5. 把规划结果转成关节角序列，逐点 ``move_joints``（和 ``policies/grasp.py``/
     ``verify_gp.py`` 的 ``_waypoints_from_plan`` 同一套转换逻辑：竖直中转 → 接近路径
     → 分步闭合 → 抬升路径）。

纪律：
  * 不结单（不调 finish）；关节到位不代表抓到了，必须由调用方事后用独立证据
    （物体最终位置/高度）核实，这里只如实记录"走到了第几步、每步工具返回了什么"。
  * 任何一步失败就停止推进，诚实记录停在哪一步、为什么，不臆造后续步骤的结果。
  * 不对本项目唯一已标定的「近场表面点→几何中心」修正（``reachability.
    ASSUMED_NEAR_FACE_DEPTH_CORRECTION_M``）做任何调用——那是针对另一套相机/场景
    （``scene_grounding.json`` 的车载 goose 相机）诊断出的假设修正，本场景用的是
    ``scene_apartment.json`` 的 cad 导航相机挂载，照搬未经验证的修正量本身就是新的
    "没检查就想当然"，所以这里 ``depth_correction_m`` 保持默认 0.0。
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent                      # pc/rua_esp
sys.path.insert(0, str(ROOT))

import reachability as rc               # noqa: E402
import trajectory as tj                 # noqa: E402
from uni_robot_agent.execution.code_as_policy import Robot  # noqa: E402

TARGET_TEXT = '红色方块'
DUTY = 1000
LEG_DURATION_S = 23.0      # 单次 drive_chassis 上限 30s；两次共 ~46s，按新物理实测
NUM_LEGS = 2                # 速度(~0.0706 m/s)反推，覆盖主卧(0,0)到客厅停车点(~x=3.3)


def _waypoints_from_plan(plan):
    """把 reachability 规划结果转成 move_joints 用的弧度序列。

    和 verify_gp.py 的 _waypoints_from_plan 同一套逻辑：先竖直中转（grasp.py 同款种子
    姿态），再接近路径，再分步闭合夹爪，再抬升路径。
    """
    waypoints = []
    probe = tj.build(grasp_z_mm=130.0, check=False)   # 只用来取 TRANSIT，不依赖具体抓取高度
    waypoints.append(probe.deg_target(tj.TRANSIT))
    for wp in plan['approach_path']:
        waypoints.append([math.radians(float(wp['joints_deg'][name])) for name in tj.ORDER])
    for angle in tj.close_series(tj.JAW_PRE, tj.JAW_HOLD):
        target = list(waypoints[-1])
        target[4] = math.radians(angle)
        waypoints.append(target)
    for wp in plan['lift_path']:
        waypoints.append([math.radians(float(wp['joints_deg'][name])) for name in tj.ORDER])
    return waypoints


def _data_of(result):
    return result.data if isinstance(result.data, dict) else {}


def main():
    summary = {'note': '未结单', 'steps': [], 'stopped_at': None}

    def log_step(step, **fields):
        entry = {'step': step}
        entry.update(fields)
        summary['steps'].append(entry)
        print('[continuous_demo] step=%s %s' % (step, json.dumps(fields, ensure_ascii=False, default=str)),
              flush=True)

    try:
        with Robot() as robot:
            # ---- 1. 象征性触发判断：真实框架工具调用，不是写死分支 ----
            robot.call('look', mode='rgbd')
            trigger = _data_of(robot.call('locate', text=TARGET_TEXT))
            t_obs = trigger.get('observation') or {}
            log_step('1_trigger_locate', status=t_obs.get('status'),
                     reject_reason=t_obs.get('reject_reason'),
                     note='从主卧起点触发检查，大概率看不到客厅里的目标，是诚实结果')

            # ---- 2. 底盘开环驶向客厅停车参考点（分两段，单段 <=30s 上限）----
            for leg in range(1, NUM_LEGS + 1):
                drive = _data_of(robot.call('drive_chassis', duty_left=DUTY, duty_right=DUTY,
                                            duration_s=LEG_DURATION_S))
                log_step('2_drive_leg_%d' % leg, feedback=drive.get('feedback'))

            # ---- 3. 停车后重新观测（不是复用移动前的旧观测）----
            robot.call('look', mode='rgbd')
            located = _data_of(robot.call('locate', text=TARGET_TEXT))
            record = located.get('observation') or {}
            log_step('3_relocate_after_park', status=record.get('status'),
                     reject_reason=record.get('reject_reason'),
                     point_3d=record.get('point_3d'),
                     base_frame_withheld_reason=record.get('base_frame_withheld_reason'))
            if record.get('status') != 'located_3d':
                summary['stopped_at'] = '3_relocate_after_park'
                summary['note'] = '停车后未能重新定位到目标（诚实记录，不往下编造抓取步骤）'
                return

            # ---- 4. 用观测点规划抓取：没有仿真真值，collision_check=None ----
            plan = rc.plan_from_observation(record, collision_check=None)
            log_step('4_plan_from_observation', status=plan.get('status'), reason=plan.get('reason'))
            if plan.get('status') not in ('reachable', 'path_unverified'):
                summary['stopped_at'] = '4_plan_from_observation'
                summary['note'] = '抓取规划未通过（%s），诚实停止，不执行关节动作' % plan.get('status')
                return

            # ---- 5. 按规划逐点下发 move_joints ----
            waypoints = _waypoints_from_plan(plan)
            summary['total_waypoints'] = len(waypoints)
            all_arrived = True
            for index, target in enumerate(waypoints):
                move = _data_of(robot.call('move_joints', waypoints=[target]))
                feedback = move.get('feedback') or {}
                if not feedback.get('all_arrived', False):
                    summary['stopped_at'] = '5_move_joints_waypoint_%d' % index
                    summary['note'] = 'waypoint %d 未到位，停止后续动作' % index
                    all_arrived = False
                    break
            if all_arrived:
                summary['note'] = ('全部 %d 个 waypoint 已下发并到位；关节到位不代表抓取成功，'
                                   '需用独立证据（物体最终位置/高度）核实，不在此结单或声称成功'
                                   % len(waypoints))
    finally:
        (ROOT / 'runs').mkdir(parents=True, exist_ok=True)
        (ROOT / 'runs' / 'continuous_demo_summary.json').write_text(
            json.dumps(summary, ensure_ascii=False, indent=2, default=str), encoding='utf-8')
        print('[continuous_demo] FINAL ' + json.dumps(summary, ensure_ascii=False, default=str), flush=True)


if __name__ == '__main__':
    main()
