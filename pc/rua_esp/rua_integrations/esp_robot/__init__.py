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

# 2026-12-25：VLM 判断层（ask_vlm）正式接入 tool_profiles。之前版本的
# vlm_tools.py 写出了 AskVLMTools 但从未注册、也从未在真实 episode 里跑通
# （文件内注释自称"脚手架"），决定权留给了项目主人。本次用户明确要求把这个
# 能力接入框架工具调用链路，并已用 verify_vlm_tools_framework.py 跑通真实
# EnvironmentService -> EspBackend -> TwinCamera HTTP 链路一次（PASS，见
# .workbuddy/tmp/vlm_tools_framework/ 的报告与 .workbuddy/tmp/
# log_real_assets_fix_2026-12-25.md），因此这里正式注册，不再是"写了但没接"。
from .vlm_tools import AskVLMTools, tool_policies as vlm_policies

# 2026-12-26：底盘驱动（drive_chassis）正式接入 tool_profiles。此前底盘从未
# 接入框架——EspBackend 只建了手臂的 ArmLink，park_by_text 等既有逻辑全部直接
# 发 AUT1 UDP 包，绕开了工具调用层，这是用户 12-25 晚指出的架构级缺口。
# chassis_tools.py 已经把底盘接上 backend.py 的 step_native/_step_chassis
# 分流契约，这里注册后策略才能真正通过 Robot().call('drive_chassis', ...)
# 驱动底盘，和 move_joints/ask_vlm 走同一条框架路径。
from .chassis_tools import ChassisTools, tool_policies as chassis_policies

# 关节序列工具：本臂位姿不可独立指定、夹爪无开度反馈，抓取轨迹只能走关节角。
JOINTS_MODULE = ToolModule('joints', lambda session: JointTools(session.episode), joints_policies())
# 只读观测工具：look(mode) / 点选式 locate(point|box)，语义见 GOOSE_ARCHITECTURE.md 第 6、8.1 节。
OBSERVATION_MODULE = ToolModule('observation',
                                lambda session: ObservationTools(session.episode),
                                observation_policies())
# VLM 开放式判断工具：ask_vlm，语义见 vlm_tools.py；和 observation 同一资源类
# （perception，只读、可并行），不会和 look/locate 抢占资源队列。
VLM_MODULE = ToolModule('ask_vlm', lambda session: AskVLMTools(session.episode), vlm_policies())
# 底盘驱动工具：drive_chassis，语义见 chassis_tools.py；开环、mutates_world，
# 和 joints 一样独占 episode 资源（不能和手臂动作并发执行）。
CHASSIS_MODULE = ToolModule('chassis', lambda session: ChassisTools(session.episode), chassis_policies())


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
                                                        VLM_MODULE, CHASSIS_MODULE, GRIPPER_MODULE,
                                                        JOINTS_MODULE, EPISODE_MODULE)})
    return replace(spec, execution_mode="replanning", allow_automatic_retry=False,
                   debug_modules=())
