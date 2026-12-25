"""探索性集成：把 vlm_judge.py 接入 RUA 框架工具接口（``ask_vlm``）。

状态：**写出但未在真实 episode/twin 环境里跑通**——这是"持续工作"阶段的探索，
不是已验证能力。原因：构建一个真实 ``ask_vlm`` 调用现场，需要启动
``pc/twin/server.py`` 并建立一个完整的 RUA episode（环境服务 + gripper
session），而当晚 M4 抓取管线任务和多房间探索任务都在用同一套 twin/episode
基础设施；为了严格物理隔离（不碰其他任务正在用的端口/进程/world 状态），
本次没有自己再起一个 episode 去跑这个工具，只是按照 ``observation_tools.py``
的写法把接口写清楚，留给后续在不冲突的时间窗口里接上真实环境验证。

设计：不重新实现摄像头抓帧逻辑——直接复用 ``observation_tools._SnapshotFrameSource``
拿到当前环境快照的 RGB（和 ``look()`` 同一条路径），再把 RGB 数组交给
``vlm_judge.ask()``。``vlm_judge.py``/``gesture.py`` 本身在 §1/§2 已经用独立脚本
（verify_vlm_judge.py / verify_gesture.py）在真实本地 VLM 服务上跑通并留有报告，
这里只是"脚手架"没有在 episode 里跑通，不代表 vlm_judge 本身没验证过。

不修改 observation_tools.py / __init__.py 等已有文件；是否要把 ASK_VLM_MODULE
注册进 get_integration_spec() 的 tool_profiles，留给项目主人决定（见
.workbuddy/tmp/log_vlm_gesture_2026-12-24.md）。
"""
from __future__ import annotations

import sys
from pathlib import Path

_RUA_ESP_DIR = Path(__file__).resolve().parents[2]
if str(_RUA_ESP_DIR) not in sys.path:
    sys.path.insert(0, str(_RUA_ESP_DIR))

import vlm_judge  # noqa: E402  (pc/rua_esp/vlm_judge.py，通用 VLM 判断层)

from uni_robot_agent.execution.scheduler import ToolExecutionPolicy
from uni_robot_agent.services.environment.contracts import CaptureRequest, RequestRejected
from uni_robot_agent.tools.toolkit import ToolOutput, ToolProvider, ToolSpec, bind_tools, schema

from .observation_tools import _SnapshotFrameSource

NAMES = ('ask_vlm',)


def tool_policies():
    # 和 observation 的 look/locate 同一资源类：只读、不互斥、可并行。
    return {name: ToolExecutionPolicy(resource_key='perception', concurrency='parallel')
            for name in NAMES}


def tool_specs():
    return [
        ToolSpec(
            'ask_vlm',
            'Ask an open-ended visual question about the current robot camera view using a '
            'local vision-language model (Qwen2.5-VL via llama-server, see pc/rua_esp/vlm_judge.py). '
            'Unlike locate(text=...), this does NOT use a deterministic colour/category word list — '
            'it hands the live RGB frame plus your free-form question straight to the VLM and returns '
            'its open-ended judgement. Use it for questions grounding.py cannot answer (gripper open vs '
            'closed, approximate counts, liquid level, anything outside the red/blue-block word list). '
            'Returns answer/confidence/evidence (best-effort parse) and raw_text (always present). '
            'Capability-layer exploration tool, not a validated measurement: no numeric-accuracy '
            'guarantee, only directional plausibility. Rejects clearly if the local VLM endpoint is '
            'unreachable — never fabricates a result.',
            schema({'question': {'type': 'string', 'minLength': 1}}, ('question',))),
    ]


class AskVLMTools(ToolProvider):
    provider_id = 'ask_vlm'

    def __init__(self, episode):
        self.episode = episode
        self._source = _SnapshotFrameSource(episode)

    def get_tools(self):
        return bind_tools(tool_specs(), provider_id=self.provider_id,
                          handlers={'ask_vlm': self.ask_vlm}, invoke=self.episode.invoke)

    def ask_vlm(self, question):
        self.episode.require_active()
        try:
            frame = self._source.capture(include_depth=False)
        except RequestRejected:
            raise
        except (ValueError, RuntimeError, PermissionError) as error:
            raise RequestRejected(str(error))
        try:
            result = vlm_judge.ask(frame.rgb, question)
        except vlm_judge.VLMJudgeError as error:
            raise RequestRejected('本地 VLM 不可用，拒绝返回结果: %s' % error)
        return ToolOutput(extra={
            'answer': result['answer'], 'confidence': result['confidence'],
            'evidence': result['evidence'], 'raw_text': result['raw_text'],
            'latency_sec': result['latency_sec'], 'frame_source': frame.source_kind,
        })


# 供项目主人日后接线用（未注册进 get_integration_spec，见文件头说明）：
#   from uni_robot_agent.integrations.composition import ToolModule
#   ASK_VLM_MODULE = ToolModule('ask_vlm', lambda session: AskVLMTools(session.episode),
#                               tool_policies())
