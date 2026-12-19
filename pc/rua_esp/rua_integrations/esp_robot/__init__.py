"""ESP32 桌面臂（本项目）的 integration 注册。

这是 uni-robot-agent 的**扩展点**，不是对框架的修改：
``load_integration("esp_robot")`` 只会去 ``integrations.esp_robot`` 找
``get_integration_spec``，框架没有 entry-point 扫描机制，所以适配模块只能放在
这个命名空间里（仓库自带的 15 个 integration 也都是这么放的）。

组成与 arx_one 一致（它同样是「真实臂 + 夹爪 + 姿态/关节指令」）：
  * 工具集 = skills + scene + gripper + episode，profile 名 ``direct``；
  * 执行模式 ``replanning``：一次物理动作失败会停下队列，等新的观测再重规划；
  * 不允许自动重试：物理动作不可回放。

差异只在环境侧——本项目的环境服务是 ``pc/twin/server.py``（孪生）或同协议的真机，
由 ``--env-url`` 指向，与本文件无关。
"""
from dataclasses import replace

from uni_robot_agent.integrations.composition import ToolModule
from .joints_tools import JointTools, tool_policies as joints_policies
from .observation_tools import ObservationTools, tool_policies as observation_policies

# 关节序列工具：本臂位姿不可独立指定、夹爪无开度反馈，抓取轨迹只能走关节角。
JOINTS_MODULE = ToolModule('joints', lambda session: JointTools(session.episode), joints_policies())
# 只读观测工具：look(mode) / 点选式 locate(point|box)，语义见 GOOSE_ARCHITECTURE.md 第 6、8.1 节。
OBSERVATION_MODULE = ToolModule('observation',
                                lambda session: ObservationTools(session.episode),
                                observation_policies())


def validate_cli(args):
    from uni_robot_agent.integrations.gripper import validate_gripper_cli
    if args.action_profile != "direct" or args.action_model_url:
        raise ValueError("ESP arm supports Direct control; no actor binding is registered")
    validate_gripper_cli(args)


def get_integration_spec():
    from uni_robot_agent.integrations.episode_tools import EPISODE_MODULE, SKILLS_MODULE
    from uni_robot_agent.integrations.gripper import (
        GRIPPER_MODULE, build_gripper_spec, create_session,
    )

    spec = build_gripper_spec(name="esp_robot", create_session=create_session,
                              validate_cli=validate_cli,
                              tool_profiles={"direct": (SKILLS_MODULE, OBSERVATION_MODULE,
                                                        GRIPPER_MODULE, JOINTS_MODULE,
                                                        EPISODE_MODULE)})
    return replace(spec, execution_mode="replanning", allow_automatic_retry=False,
                   debug_modules=())
