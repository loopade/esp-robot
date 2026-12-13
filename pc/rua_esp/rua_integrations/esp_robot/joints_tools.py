"""关节序列工具（本项目 integration 扩展，不改框架）。

为什么需要：本臂的 move 工具只有位姿语义（朝向由位置唯一决定，不能独立指定），
grasp 工具只有开度语义（夹爪没有开度反馈）。抓取轨迹在解析 IK 里算成关节角，
必须有一个工具能把一串关节目标按序下发——这就是本工具。

一步 = 一个 6 弧度关节目标（NativeCommand），走 backend.step_native，与固件协议、
到位判据、回执完全共用。一个工具调用 = 一串这样的步，中途任一步没到位就停下、
如实回报，交给框架的 replanning 处理。
"""
from __future__ import annotations

from uni_robot_agent.execution.scheduler import ToolExecutionPolicy
from uni_robot_agent.services.environment.contracts import NativeCommand, RequestRejected
from uni_robot_agent.tools.gripper.motion import ClientPrimitiveBackend
from uni_robot_agent.tools.presentation import state_for_model
from uni_robot_agent.tools.scene.perception import snapshot_images, snapshot_metadata
from uni_robot_agent.tools.toolkit import (
    ActionOutcome, ToolOutput, ToolProvider, ToolSpec, bind_tools, schema,
)

NAMES = ('move_joints',)


def tool_policies():
    return {name: ToolExecutionPolicy(resource_key='episode', return_mode='background',
                                      concurrency='exclusive', mutates_world=True)
            for name in NAMES}


def tool_specs():
    return [ToolSpec(
        'move_joints',
        'Move the arm through a sequence of absolute joint-angle targets, in radians, '
        'in the order given (joint_1..joint_6 = base yaw, shoulder, elbow, roll, gripper, camera). '
        'Each target is executed as one firmware joint_goal and the arm must arrive before the next. '
        'The sequence stops at the first waypoint that does not arrive and reports which step failed. '
        'Joint arrival is not object contact; verify the object effect from the returned images. '
        'Returns state, per-step feedback and the final RGB image from the first scene camera.',
        schema({'waypoints': {'type': 'array', 'minItems': 1, 'maxItems': 64,
                              'items': {'type': 'array', 'minItems': 6, 'maxItems': 6,
                                        'items': {'type': 'number'}}}}, ('waypoints',)))]


class JointTools(ToolProvider):
    provider_id = 'joints'

    def __init__(self, episode):
        self.episode = episode

    def get_tools(self):
        return bind_tools(tool_specs(), provider_id=self.provider_id,
                          handlers={'move_joints': self.move_joints}, invoke=self.episode.invoke)

    def move_joints(self, waypoints):
        self.episode.require_active()
        start = self.episode.state.model_copy(deep=True)
        backend = ClientPrimitiveBackend(self.episode.env, start,
                                         on_reply=self.episode.accept_primitive)
        steps, stopped_at, all_arrived = [], None, True
        for index, values in enumerate(waypoints):
            receipt = backend.step_native(NativeCommand(values=[float(v) for v in values]))
            arrived = bool(receipt.diagnostics.get('arrived', receipt.accepted))
            steps.append({'step': index, 'accepted': receipt.accepted, 'arrived': arrived,
                          'elapsed_s': receipt.diagnostics.get('elapsed_s'),
                          'execution_outcome': receipt.execution_outcome,
                          'stop_confirmed': receipt.stop_confirmed})
            if not receipt.accepted or not arrived:
                all_arrived = False
                stopped_at = index
                break
        reply = backend.last_reply
        if reply is None:
            raise RequestRejected('关节序列没有执行任何一步')

        self.episode.publish(reply)
        images, image_metadata = [], {}
        snapshot = reply.snapshot
        try:
            if snapshot is not None and self.episode.description.environment.cameras:
                images = snapshot_images(self.episode.env, snapshot, None,
                                         mirror=self.episode.artifact_mirror)
                image_metadata = snapshot_metadata(snapshot, [i.name for i in images],
                                                   mirror=self.episode.artifact_mirror)
        except Exception:  # 图像传输失败不影响已确认的物理动作
            pass
        executed = 'some' if steps else 'none'
        return ToolOutput(
            extra={'state': state_for_model(reply.state_after.model_dump(mode='json')),
                   'feedback': {'action': 'move_joints', 'steps_executed': len(steps),
                                'waypoints': len(waypoints), 'all_arrived': all_arrived,
                                'stopped_at_step': stopped_at, 'steps': steps},
                   'snapshot_id': reply.snapshot['snapshot_id'] if reply.snapshot else None,
                   **image_metadata},
            images=images,
            action=ActionOutcome(complete=all_arrived, executed=executed,
                                 stopped=True, operator_required=False))
