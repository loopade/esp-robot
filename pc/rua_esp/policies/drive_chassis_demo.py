"""最小策略：经框架工具层真实调用一次 drive_chassis，产出可被 monitor 回放的真实 episode。

链路：``Robot().call('drive_chassis', duty_left=..., duty_right=..., duration_s=...)``
→ ChassisTools.drive_chassis() → EnvironmentService → EspBackend.step_native()
→ _step_chassis() → ChassisLink.drive() → UDP AUT1 包 → 孪生 chassis.py。

和 ask_vlm_demo.py 完全同一条路径：走 ``uni_robot_agent`` 的标准 run() SDK 入口
（run_rua.py --policy，--interaction-mode code_as_policy），由 Robot() 这个
Code-as-Policy 包装发起调用，产出标准 episode 目录，可以被
``uni-robot-agent monitor --run-dir`` 回放。

纪律：
  * 不结单（不调 finish）。
  * 这是开环驱动，没有里程计反馈：回执里只记录"发了多少包、持续了多久"，
    不editorialize"到达了哪里"——那句话必须由独立观测（调用方自己再用 look/locate，
    或像本脚本这样用孪生 /state 的 base_pose 做事后核对）来确认，不是本工具/本策略的
    职责范围。
  * 若底盘未启用（EspBackend 没传 chassis_host），工具必须诚实拒绝，不能静默成功。
    这个脚本本身不关心底盘是否启用——它只负责"调用一次、如实记录工具返回了什么"，
    启用与否由外部编排（serve.py 的 --chassis-host）决定，两种结果都要如实记录。
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent                      # pc/rua_esp
sys.path.insert(0, str(ROOT))

from uni_robot_agent.execution.code_as_policy import Robot  # noqa: E402

DUTY_LEFT = 1000
DUTY_RIGHT = 1000
DURATION_S = 6.0


def main():
    summary = {'tool_calls': 0, 'note': '未结单', 'rejected': False}
    try:
        with Robot() as robot:
            try:
                result = robot.call('drive_chassis', duty_left=DUTY_LEFT, duty_right=DUTY_RIGHT,
                                    duration_s=DURATION_S)
            except Exception as error:
                # 底盘未启用时工具必须拒绝；如实记录拒绝原因，不当作脚本错误吞掉。
                summary['tool_calls'] += 1
                summary['rejected'] = True
                summary['rejection_reason'] = str(error)
                print('[drive_chassis_demo] REJECTED ' + json.dumps(summary, ensure_ascii=False, default=str),
                      flush=True)
                return
            summary['tool_calls'] += 1
            data = result.data if isinstance(result.data, dict) else {}
            summary['duty_left'] = DUTY_LEFT
            summary['duty_right'] = DUTY_RIGHT
            summary['duration_s'] = DURATION_S
            summary['feedback'] = data.get('feedback')
            summary['state'] = data.get('state')
            print('[drive_chassis_demo] ' + json.dumps(summary, ensure_ascii=False, default=str), flush=True)
    finally:
        (ROOT / 'runs').mkdir(parents=True, exist_ok=True)
        (ROOT / 'runs' / 'drive_chassis_policy_summary.json').write_text(
            json.dumps(summary, ensure_ascii=False, indent=2, default=str), encoding='utf-8')


if __name__ == '__main__':
    main()
