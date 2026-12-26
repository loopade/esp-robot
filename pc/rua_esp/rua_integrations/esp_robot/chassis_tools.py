"""底盘驱动工具（本项目 integration 扩展，不改框架）。

为什么需要：底盘此前从未接入框架——`EspBackend` 只建了手臂的 `ArmLink`，
`park_by_text`/`verify_twin_mobility.py` 等既有逻辑全部直接发 AUT1 UDP 包，
绕开了工具调用层。这意味着哪怕手臂、相机都已经做到"换真机只换地址，AI 侧
代码不变"，底盘这一段实际上没有满足同样的标准。本工具把底盘接上同一套
NativeCommand/step_chassis 契约（backend.py 的 step_chassis），让策略能通过
``Robot().call('drive_chassis', ...)`` 驱动底盘，和 move_joints 走同一条
"框架工具 -> EnvironmentService -> backend -> 固件协议(UDP) -> 孪生/真机"
路径，换后端时这个工具本身不用改一行。

契约边界（刻意保留，不冒充能力）：这是开环驱动，没有里程计/定位反馈，
执行结果不包含"到达了哪里"的判断——这一点和真实底盘现状一致（真机也没有
建立里程计），不是这个工具偷懒。策略必须在驱动后自己调用 look/locate
重新观测确认位置，这是项目既有的"停车重新观测"纪律，不是新规则。
"""
from __future__ import annotations

from uni_robot_agent.execution.scheduler import ToolExecutionPolicy
from uni_robot_agent.services.environment.contracts import NativeCommand, RequestRejected
from uni_robot_agent.tools.gripper.motion import ClientPrimitiveBackend
from uni_robot_agent.tools.presentation import state_for_model
from uni_robot_agent.tools.toolkit import (
    ActionOutcome, ToolOutput, ToolProvider, ToolSpec, bind_tools, schema,
)

NAMES = ('drive_chassis',)


def tool_policies():
    return {name: ToolExecutionPolicy(resource_key='episode', return_mode='background',
                                      concurrency='exclusive', mutates_world=True)
            for name in NAMES}


def tool_specs():
    return [ToolSpec(
        'drive_chassis',
        'Drive the tracked chassis open-loop for a fixed duration, then stop. '
        'duty_left/duty_right are per-mille track duty (-1000..1000, positive = forward for that '
        'track; firmware applies a 300ms failsafe if commands stop arriving). duration_s is how long '
        'to keep sending the command before explicitly stopping. There is NO odometry/position '
        'feedback: this tool never reports where the chassis ended up — call look()/locate() '
        'afterwards to re-observe and confirm position before planning the next move, exactly like '
        'the project\'s existing dock-then-reobserve discipline. Rejects if the chassis link is not '
        'configured for this backend (never fabricates a drive result).',
        schema({'duty_left': {'type': 'number', 'minimum': -1000, 'maximum': 1000},
                'duty_right': {'type': 'number', 'minimum': -1000, 'maximum': 1000},
                'duration_s': {'type': 'number', 'minimum': 0, 'maximum': 30}},
               ('duty_left', 'duty_right', 'duration_s')))]


class ChassisTools(ToolProvider):
    provider_id = 'chassis'

    def __init__(self, episode):
        self.episode = episode

    def get_tools(self):
        return bind_tools(tool_specs(), provider_id=self.provider_id,
                          handlers={'drive_chassis': self.drive_chassis}, invoke=self.episode.invoke)

    def drive_chassis(self, duty_left, duty_right, duration_s):
        self.episode.require_active()
        start = self.episode.state.model_copy(deep=True)
        backend = ClientPrimitiveBackend(self.episode.env, start,
                                         on_reply=self.episode.accept_primitive)
        # 3 个值 = 底盘占空比+时长；6 个值 = 手臂关节弧度。EspBackend.step_native 内部按长度分流。
        receipt = backend.step_native(
            NativeCommand(values=[float(duty_left), float(duty_right), float(duration_s)]))
        if not receipt.accepted:
            raise RequestRejected(receipt.diagnostics.get('reason', '底盘指令被拒绝'))
        reply = backend.last_reply
        if reply is None:
            raise RequestRejected('底盘指令没有执行')
        self.episode.publish(reply)
        return ToolOutput(
            extra={'state': state_for_model(reply.state_after.model_dump(mode='json')),
                   'feedback': {'action': 'drive_chassis', 'diagnostics': receipt.diagnostics,
                                'note': '开环驱动，未知是否到达目标位置，需用 look/locate 重新观测'}},
            action=ActionOutcome(complete=True, executed='some',
                                 stopped=True, operator_required=False))
