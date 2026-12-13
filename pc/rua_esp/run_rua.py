"""用框架自带的 CLI 跑一次 episode，只多注册一个 ``scripted`` agent 后端。

    python run_rua.py run --integration esp_robot --agent scripted --model scripted \\
        --policy policy_probe.py --env-url http://127.0.0.1:18760 \\
        --run-id esp-twin-1 --output-dir <空目录> --no-sam3 --no-save-exchanges \\
        --interaction-mode code_as_policy

argv 原样交给 ``uni_robot_agent.cli.main``：参数解析、配置解析、session 装配、
工具装配、执行模式、收尾全由框架负责，这里不重复实现任何一件。
"""
import os
import sys

import scripted_agent  # noqa: F401 - 导入即注册 --agent scripted

from uni_robot_agent.cli import main

if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
