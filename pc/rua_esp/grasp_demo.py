"""对话触发抓取的唯一入口：一条命令完成「孪生 → 环境服务 → 复位 → 抓取 → 回放」。

    python grasp_demo.py                      # 孪生 + 抓取（默认场景 scene_goose.json）
    python grasp_demo.py --scene scene.json
    python grasp_demo.py --arm-host 192.168.1.20 --no-twin   # 换真机，不启孪生

为什么需要这一层：框架的环境服务**一进程一 episode**，跑完必须重启；实时
monitor 随 episode 生灭（8891），回放要指向最新 run（8890）；孪生的场景由
启动参数定，换场景必须重启孪生。这些编排不该由对话侧每次手敲。

抓取本身走完整框架链路（策略 → move_joints 工具 → EnvironmentService → UDP
→ 孪生/真机），本文件只编排进程，不碰执行逻辑。

端口约定：
  8899  孪生（RGB-D /capture、/snapshot.jpg、状态面板）
  18760 框架环境服务
  8891  实时控制台（仅 episode 期间存在，逐工具图像时间线）
  8890  常驻回放（指向最新 run，随时可看）
"""
from __future__ import annotations

import argparse
import json
import os
import socket
import subprocess
import sys
import time
import urllib.request
from pathlib import Path

HERE = Path(__file__).resolve().parent
TWIN_DIR = HERE.parent / 'twin'
PY = sys.executable

TWIN_PORT = 8899
ENV_PORT = 18760
LIVE_PORT = 8891
REPLAY_PORT = 8890
RUN_ID = 'esp-grasp'


def port_open(port):
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.settimeout(0.3)
        return s.connect_ex(('127.0.0.1', port)) == 0


def listen_pids(port):
    """Windows: 谁在听这个端口。没有 psutil 依赖，直接翻 netstat。"""
    try:
        out = subprocess.check_output(['netstat', '-ano'], text=True,
                                      encoding='utf-8', errors='ignore')
    except Exception:
        return set()
    pids = set()
    for line in out.splitlines():
        if (':%d ' % port) in line and 'LISTENING' in line:
            pid = line.strip().split()[-1]
            if pid.isdigit() and int(pid) != os.getpid():
                pids.add(int(pid))
    return pids


def stop_port(port):
    for pid in listen_pids(port):
        subprocess.run(['taskkill', '/PID', str(pid), '/F'],
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    return wait_port(port, up=False)


def wait_port(port, up=True, timeout=30):
    end = time.time() + timeout
    while time.time() < end:
        if port_open(port) == up:
            return True
        time.sleep(0.3)
    return False


def http(url, timeout=5):
    return urllib.request.urlopen(url, timeout=timeout).read()


def start_twin(scene):
    if not stop_port(TWIN_PORT):
        print('  ! 旧孪生 %.0f 没停下来，仍继续尝试启动' % TWIN_PORT, flush=True)
    log = open(HERE / 'runs' / 'twin.log', 'w', encoding='utf-8')
    subprocess.Popen([PY, 'server.py', '--scene', scene, '--view-port', str(TWIN_PORT)],
                     cwd=TWIN_DIR, stdout=log, stderr=subprocess.STDOUT)
    if not wait_port(TWIN_PORT, up=True, timeout=40):
        raise RuntimeError('孪生 %.0f 起不来，看 pc/rua_esp/runs/twin.log' % TWIN_PORT)


def start_env(arm_host, camera_url):
    stop_port(ENV_PORT)
    log = open(HERE / 'runs' / 'serve.log', 'w', encoding='utf-8')
    subprocess.Popen([PY, str(HERE / 'serve.py'), '--port', str(ENV_PORT),
                      '--run-id', RUN_ID, '--task', '抓起那个块',
                      '--arm-host', arm_host, '--camera-url', camera_url],
                     cwd=HERE, stdout=log, stderr=subprocess.STDOUT)
    if not wait_port(ENV_PORT, up=True, timeout=40):
        raise RuntimeError('环境服务 %.0f 起不来，看 pc/rua_esp/runs/serve.log' % ENV_PORT)


def run_episode():
    # serve_episode 要求输出目录事先不存在，所以每次用干净的时间戳子目录。
    out = HERE / 'runs' / 'episodes' / ('run_%d' % int(time.time()))
    out.mkdir(parents=True, exist_ok=False)
    cmd = [PY, str(HERE / 'run_rua.py'), 'run',
           '--integration', 'esp_robot', '--agent', 'scripted', '--model', 'scripted',
           '--policy', str(HERE / 'policies' / 'grasp.py'),
           '--env-url', 'http://127.0.0.1:%d' % ENV_PORT,
           '--run-id', RUN_ID, '--output-dir', str(out),
           '--no-sam3', '--no-save-exchanges',
           '--interaction-mode', 'code_as_policy', '--episode-timeout-s', '0',
           '--monitor', '--monitor-host', '127.0.0.1', '--monitor-port', str(LIVE_PORT)]
    env = dict(os.environ, STEP_PAUSE_S=os.environ.get('STEP_PAUSE_S', '1.2'))
    proc = subprocess.run(cmd, cwd=HERE, env=env, capture_output=True, text=True,
                          encoding='utf-8', errors='replace', timeout=600)
    tail = (proc.stdout or '')[-800:]
    if tail:
        print(tail, flush=True)
    if proc.returncode != 0:
        print((proc.stderr or '')[-800:], file=sys.stderr)
    runs = sorted(path for path in out.glob('*/') if path.is_dir())
    if not runs:
        raise RuntimeError('episode 没有产出 run 目录')
    return runs[-1], proc.returncode


def refresh_replay(run_dir):
    stop_port(REPLAY_PORT)
    log = open(HERE / 'runs' / 'replay.log', 'w', encoding='utf-8')
    subprocess.Popen([PY, '-m', 'uni_robot_agent', 'monitor',
                      '--run-dir', str(run_dir),
                      '--host', '127.0.0.1', '--port', str(REPLAY_PORT)],
                     cwd=HERE, stdout=log, stderr=subprocess.STDOUT)
    if not wait_port(REPLAY_PORT, up=True, timeout=40):
        raise RuntimeError('回放服务 %.0f 起不来，看 pc/rua_esp/runs/replay.log' % REPLAY_PORT)


def scene_state():
    try:
        state = json.loads(http('http://127.0.0.1:%d/state' % TWIN_PORT))
        block = state.get('objects', {}).get('block')
        z = '—' if block is None else '%.1f mm' % (block[2] * 1000)
        return '物体 z=%s  J5=%.1f°' % (z, state['current_deg'][4])
    except Exception as error:
        return '状态读取失败: %s' % error


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--scene', default='scene_goose.json', help='pc/twin 下的场景文件名')
    parser.add_argument('--arm-host', default='127.0.0.1', help='孪生留空；真机填它的 IP')
    parser.add_argument('--camera-url', default='http://127.0.0.1:%d' % TWIN_PORT)
    parser.add_argument('--no-twin', action='store_true', help='外部已有孪生/真相机，不重启')
    args = parser.parse_args()

    (HERE / 'runs').mkdir(exist_ok=True)
    if args.no_twin:
        print('[1/4] 跳过孪生（--no-twin）', flush=True)
    else:
        print('[1/4] 启动孪生 %.0f，场景 %s ...' % (TWIN_PORT, args.scene), flush=True)
        start_twin(args.scene)

    print('[2/4] 启动环境服务 %.0f（臂 %s）...' % (ENV_PORT, args.arm_host), flush=True)
    start_env(args.arm_host, args.camera_url)

    print('[3/4] 复位场景并执行抓取（实时 http://127.0.0.1:%d ）...' % LIVE_PORT, flush=True)
    if not args.no_twin:
        http('http://127.0.0.1:%d/reset' % TWIN_PORT)   # 每次从同一初始状态开始
    run_dir, code = run_episode()

    print('[4/4] 刷新常驻回放 %.0f ...' % REPLAY_PORT, flush=True)
    refresh_replay(run_dir)

    print('run      : %s' % run_dir, flush=True)
    print('场景状态 : %s' % scene_state(), flush=True)
    print('实时画面 : http://127.0.0.1:%d （仅 episode 期间）' % LIVE_PORT, flush=True)
    print('回放画面 : http://127.0.0.1:%d （随时可看）' % REPLAY_PORT, flush=True)
    if code != 0:
        print('episode 退出码 %d（策略按纪律不结单，见上）' % code, flush=True)


if __name__ == '__main__':
    main()
