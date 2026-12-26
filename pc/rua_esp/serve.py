"""启动框架标准环境服务，承载 esp_adapter（孪生或真机）。

    python serve.py --port 18760 --task "抓起那个块"

环境服务只做协议与回执，实际执行走 ArmLink -> UDP 8888（孪生或真机），
相机走孪生的 /capture 或真机 Astra，同一份 TwinCamera 代码。
一般由 grasp_demo.py 编排启动，不需要手工起。
"""
from __future__ import annotations

import argparse
import os
import sys
import time
import pathlib

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from backend import EspBackend  # noqa: E402
from uni_robot_agent.integrations.simulation import serve_episode  # noqa: E402

DEFAULT_TASK = '抓起那个块'


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--port', type=int, default=18760)
    p.add_argument('--run-id', default='esp-twin')
    p.add_argument('--task', default=DEFAULT_TASK)
    p.add_argument('--arm-host', default='127.0.0.1', help='孪生 127.0.0.1；真机填它的 IP')
    p.add_argument('--camera-url', default='http://127.0.0.1:8899')
    p.add_argument('--no-depth', action='store_true',
                   help='近场模式：向孪生/相机请求 RGB 时关闭整帧深度')
    p.add_argument('--chassis-host', default=None,
                   help='底盘可选。不传则 EspBackend.chassis=None（默认关闭，行为与无此参数前逐字节一致）；'
                        '传了就建立 ChassisLink：孪生填 127.0.0.1，真机填履带车 IP')
    p.add_argument('--chassis-port', type=int, default=4210)
    p.add_argument('--output-dir', default=os.path.join(HERE, 'runs', 'serve'))
    args = p.parse_args()

    root = pathlib.Path(args.output_dir)
    root.mkdir(parents=True, exist_ok=True)
    # serve_episode 要求目录事先不存在（防覆盖旧 run），所以每次用唯一子目录。
    output = root / args.run_id / ('%d' % int(time.time() * 1000))
    output.parent.mkdir(parents=True, exist_ok=True)

    class A:
        native_root = None
        task = args.task
        run_id = args.run_id
        output_dir = output
        seed = 0
        depth = True
        host = '127.0.0.1'
        port = args.port

    print('env service: http://%s:%d  run=%s  arm=%s'
          % (A.host, A.port, A.run_id, args.arm_host), flush=True)
    print('output      : %s' % output, flush=True)

    serve_episode(lambda: EspBackend(arm_host=args.arm_host, camera_url=args.camera_url,
                                     task=args.task, episode_id=args.run_id,
                                     depth_enabled=not args.no_depth,
                                     chassis_host=args.chassis_host, chassis_port=args.chassis_port),
                  A, integration='esp_robot')
    # serve() 在独立线程里跑，主线程必须存活。
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
