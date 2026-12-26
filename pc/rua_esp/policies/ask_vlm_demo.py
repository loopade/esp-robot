"""最小策略：经框架工具层真实调用一次 ask_vlm，产出可被 monitor 回放的真实 episode。

链路：``Robot().call('ask_vlm', question=...)`` → AskVLMTools.ask_vlm()
→ observation_tools._SnapshotFrameSource（和 look()/locate() 同一条取帧路径）
→ episode.env.capture() → EnvironmentService → EspBackend → TwinCamera HTTP
→ pc/twin/server.py。

和 verify_vlm_tools_framework.py 的区别：那是测试脚本手工搭 EnvironmentService/
EspBackend 对象直接调一次函数；这里是走 ``uni_robot_agent`` 的标准 run() SDK 入口
（run_rua.py --policy 这条路，和 grasp_demo.py 跑 grasp.py 完全同一套机制），由
Robot() 这个 Code-as-Policy 包装发起调用，产出标准 episode 目录（manifest/
trajectory），可以被 ``uni-robot-agent monitor --run-dir`` 回放——这才是"策略在
真实episode里自主决定调用某个工具"的证据，不是测试脚本直接调函数。

纪律：和 grasp.py 一样不结单（不调 finish）；ask_vlm 本身是"探索性判断工具"
（vlm_tools.py 的 ToolSpec 描述已经写明"capability-layer exploration tool, not
a validated measurement"），这里只验证"框架链路里能被真实调用一次并拿到合法结果"，
不代表这个判断结果的准确性已经过正式验收。
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent                      # pc/rua_esp
sys.path.insert(0, str(ROOT))

from uni_robot_agent.execution.code_as_policy import Robot  # noqa: E402

QUESTION = '画面里主要物体是什么颜色？'


def main():
    summary = {'tool_calls': 0, 'note': '未结单'}
    try:
        with Robot() as robot:
            result = robot.call('ask_vlm', question=QUESTION)
            summary['tool_calls'] += 1
            data = result.data if isinstance(result.data, dict) else {}
            summary['question'] = QUESTION
            summary['answer'] = data.get('answer')
            summary['confidence'] = data.get('confidence')
            summary['evidence'] = data.get('evidence')
            summary['frame_source'] = data.get('frame_source')
            summary['latency_sec'] = data.get('latency_sec')
            print('[ask_vlm_demo] ' + json.dumps(summary, ensure_ascii=False, default=str), flush=True)
    finally:
        (ROOT / 'runs').mkdir(parents=True, exist_ok=True)
        (ROOT / 'runs' / 'ask_vlm_policy_summary.json').write_text(
            json.dumps(summary, ensure_ascii=False, indent=2, default=str), encoding='utf-8')


if __name__ == '__main__':
    main()
