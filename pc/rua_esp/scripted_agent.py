"""``--agent scripted``：把「LLM 决策」换成一份固定策略脚本，其余链路不动。

为什么需要这个后端，要说清楚，免得被当成「假 agent」：

uni-robot-agent 自带的 agent 后端（codex / claude_code / opencode / gemini_cli /
antigravity）都是**外部 CLI 程序的包装**，必须有模型网关凭据才能起。本机没有
可用凭据，所以这里只替换最外层的「谁来写脚本」——

  * 原来：LLM CLI 读提示词，写出一段 Python，通过 MCP 调工具；
  * 现在：一个**固定的 Python 策略文件**，通过同一个 MCP 调同一批工具。

被替换的只有「策略生成」这一环。框架其余部分全部是真跑的：session 装配、
工具装配与 schema、CodePolicyBridge（MCP）、单资源队列、replanning 执行模式、
回执、快照、artifact、episode 生命周期。策略脚本本身用的是框架公开给 agent 的
``uni_robot_agent.execution.code_as_policy.Robot`` 客户端，和 Claude Code 用的一模一样。

有了模型凭据之后，去掉 ``--agent scripted``（换成 ``--agent claude_code`` 等），
提示词、工具、环境、回执一个字都不用改。
"""
from __future__ import annotations

import json
import os
import subprocess
import sys
import time
from pathlib import Path

from uni_robot_agent.agents.contracts import AgentCapabilities, AgentResult
from uni_robot_agent.agents.registry import register_agent
from uni_robot_agent.events import AgentRunStarted

NAME = 'scripted'


@register_agent(NAME)
class ScriptedAgent:
    """Run one fixed policy file as the decision maker; the framework does the rest."""

    # 框架拿 model_protocol 推导出 ``passthrough.<protocol>`` 作为 provider profile，
    # 而这个后端从不发起模型请求。取 responses 只是为了让配置解析通过，不代表用了它。
    model_protocol = 'responses'
    capabilities = AgentCapabilities(tool_event_source='execution')

    def __init__(self, *, model='scripted', policy=None, policy_timeout_s=1800, **kwargs):
        if policy is None:
            raise ValueError('--policy 必填：agent scripted 需要一份策略脚本')
        self.model = model
        self.policy = Path(policy).expanduser().resolve(strict=True)
        self.timeout_s = float(policy_timeout_s)
        self.process = None
        self.stop_reason = None
        self.started = None
        self.stdout = ''
        self.stderr = ''
        self.cwd = None

    # ---- CLI 契约 ----
    @classmethod
    def add_cli_arguments(cls, parser):
        parser.add_argument('--policy', help='固定策略脚本（.py）；由 --agent scripted 执行')
        parser.add_argument('--policy-timeout-s', dest='policy_timeout_s', type=float, default=1800.0,
                            help='策略脚本墙钟上限')

    @classmethod
    def validate_config(cls, args, explicit):
        if not getattr(args, 'policy', None):
            raise ValueError('--agent scripted 需要 --policy <脚本路径>')

    @classmethod
    def config_options(cls, args):
        return {'policy': getattr(args, 'policy', None),
                'policy_timeout_s': getattr(args, 'policy_timeout_s', 1800.0)}

    @classmethod
    def resolve_defaults(cls, args):
        """模型网关与凭据对这个后端无意义：策略是固定脚本，不发任何模型请求。"""

    # ---- 生命周期 ----
    def model_runtime(self, profile, event_bus=None):
        raise ValueError('agent scripted 不发模型请求；不要为它配置模型端点')

    def finalize_without_provider(self, result, session_dir):
        """没有模型网关是设计如此，不是失败。如实记一笔，不伪造训练记录。"""
        if session_dir is None:
            return
        Path(session_dir, 'scripted_agent.json').write_text(json.dumps({
            'backend': NAME, 'policy': str(self.policy), 'model': self.model,
            'normalized_record': None,
            'note': 'policy is a fixed script; no model request was issued, so there is no '
                    'training exchange to normalize',
        }, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')

    def cancel(self, reason):
        self.stop_reason = self.stop_reason or reason
        if self.process is not None and self.process.poll() is None:
            try:
                self.process.terminate()
            except OSError:
                pass

    def close(self):
        if self.process is not None and self.process.poll() is None:
            try:
                self.process.kill()
            except OSError:
                pass
        self.process = None

    def run(self, *, prompt, task, toolkit, executor, max_turns=0, event_bus=None,
            session_dir=None, model_endpoint=None, code_policy=None):
        if code_policy is None:
            raise ValueError('agent scripted 需要 --interaction-mode code_as_policy')
        self.started = time.monotonic()
        self.cwd = code_policy.cwd
        if event_bus is not None:
            event_bus.emit(AgentRunStarted(instruction=task, model=self.model,
                                           agent_backend=NAME,
                                           tool_event_source=self.capabilities.tool_event_source))
        env = {**os.environ, **code_policy.env}
        env.setdefault('PYTHONUNBUFFERED', '1')
        # 策略脚本自己是独立进程，框架的 MCP 桥和队列在宿主进程里，崩溃互不影响。
        self.process = subprocess.Popen(
            [sys.executable, str(self.policy)],
            cwd=self.cwd, env=env, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
            encoding='utf-8', errors='replace')
        try:
            self.stdout, self.stderr = self.process.communicate(timeout=self.timeout_s)
        except subprocess.TimeoutExpired:
            self.stop_reason = 'wall_time_limit'
            self.process.kill()
            self.stdout, self.stderr = self.process.communicate()

        finish = code_policy.finish_request()
        summary = self._summary()
        error = None
        if self.stop_reason:
            error = '策略脚本超时被终止'
        elif self.process.returncode != 0:
            error = '策略脚本退出码 %s；stderr 末行：%s' % (
                self.process.returncode, (self.stderr.strip().splitlines() or [''])[-1])
        return AgentResult(
            success=bool(finish) and error is None,
            message=(summary.get('note') or '') or (self.stdout.strip().splitlines() or [''])[-1],
            error=error,
            stop_reason=self.stop_reason,
            turns_used=summary.get('turns', 0),
            tool_calls=summary.get('tool_calls', 0),
            steps_used=summary.get('tool_calls', 0),
            elapsed_s=time.monotonic() - self.started,
            main_thread_id=NAME,
            trace_format=NAME,
        )

    def _summary(self):
        """策略脚本可选地落一份 policy_summary.json；没有就如实报 0。"""
        path = Path(self.cwd) / 'policy_summary.json'
        if not path.exists():
            return {}
        try:
            return json.loads(path.read_text(encoding='utf-8'))
        except (OSError, ValueError):
            return {}
