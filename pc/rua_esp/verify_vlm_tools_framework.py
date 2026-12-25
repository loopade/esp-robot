"""VLM 判断层（ask_vlm）的框架 direct 工具链真实验收（2026-12-25 新增）。

背景（如实记录治理缺口）：pc/rua_esp/rua_integrations/esp_robot/vlm_tools.py 的
AskVLMTools 此前只写出了代码，从未在真实 episode 里跑通过（文件头注释自己承认），
也没有注册进 esp_robot/__init__.py 的 tool_profiles。这次用户明确要求：VLM 判断
能力必须真正接入 RUA 框架的工具调用链路，不能只跑 py_compile。

做法：完全照抄 verify_observation_framework.py 已验证可行的真实链路——
EnvironmentService -> EspBackend -> TwinCamera HTTP -> pc/twin/server.py，
唯一区别是把被测工具从 ObservationTools 换成 AskVLMTools。这保证了同一个
backend 抽象（EspBackend.capture() 从 TwinCamera HTTP 取帧，和真机换成
RealFrameSource/真实Astra backend 时走的是同一套 episode.env.capture() 调用
约定）既服务 look/locate，也服务 ask_vlm——AI 侧工具签名和后端完全解耦，
不是另起一套直接读 Twin 对象的脚本。

已知边界（如实记录，不回避）：
* ask_vlm 问的是"当前环境相机帧"，在仿真后端下这一帧来自 MuJoCo 渲染的机械爪/
  场景几何体画面，不是人手照片。HaGRID 真实手势照片的验证（见 verify_gesture_real.py）
  因为需要把离线真实照片喂给 VLM，而不是环境当前这一帧，所以**必然绕开**这个
  episode/camera 抽象——这是该抽象本身的职责边界（它只服务"当前环境观测"，不是
  "任意图片推理"），不是图省事的走捷径。换真机后，ask_vlm 工具签名和调用方式不变，
  变的只是 EspBackend 内部 TwinCamera 换成真实 Astra 相机源；但"喂历史照片给VLM"
  这件事无论在仿真还是真机下都不会经过 episode.env.capture()，这一点在任何后端下
  都一样，不是本次新增的缺口。
* 本脚本证明的是"ask_vlm 工具能在真实 episode 工具绑定链路里被调用一次并返回合法
  VLM 判断结果"，不是"策略模型会在正式任务里选择调用它"——那需要接入
  get_integration_spec() 的 tool_profiles 并跑一次完整 CLI episode，属于后续工作，
  本次已将 AskVLMTools 注册进 tool_profiles（见 __init__.py 的改动），但未跑完整
  CLI episode（需要真实 policy/agent，超出本次时间预算）。
"""
from __future__ import annotations

import json
import socket
import subprocess
import sys
import time
import urllib.request
from pathlib import Path
from types import SimpleNamespace

HERE = Path(__file__).resolve().parent
TWIN_DIR = HERE.parent / 'twin'
sys.path.insert(0, str(HERE))

try:
    import uni_robot_agent  # noqa: F401
except ImportError as error:
    print('MISSING_DEPENDENCY: 需要已安装的 uni-robot-agent 才能跑框架链路：%s' % error)
    raise SystemExit(2)

import vlm_judge  # noqa: E402
from backend import CAM, EspBackend  # noqa: E402
from rua_integrations.esp_robot.vlm_tools import AskVLMTools  # noqa: E402
from uni_robot_agent.artifacts.store import ArtifactStore  # noqa: E402
from uni_robot_agent.services.environment.contracts import (  # noqa: E402
    EpisodeInfo, RequestIdentity,
)
from uni_robot_agent.services.environment.owner import OwnedAdapter  # noqa: E402
from uni_robot_agent.services.environment.service import EnvironmentService  # noqa: E402
from uni_robot_agent.tools.toolkit import ToolOutput  # noqa: E402


def _http_json(port, path, timeout=1.0):
    with urllib.request.urlopen('http://127.0.0.1:%d%s' % (port, path), timeout=timeout) as reply:
        return json.loads(reply.read().decode('utf-8'))


def _free_tcp_port():
    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    try:
        sock.bind(('127.0.0.1', 0))
        return int(sock.getsockname()[1])
    finally:
        sock.close()


def _free_udp_port():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.bind(('127.0.0.1', 0))
        return int(sock.getsockname()[1])
    finally:
        sock.close()


def _start_twin(view_port, arm_port, log_path, scene):
    log = open(log_path, 'w', encoding='utf-8')
    proc = subprocess.Popen(
        [sys.executable, 'server.py', '--scene', scene,
         '--view-port', str(view_port), '--port', str(arm_port)],
        cwd=str(TWIN_DIR), stdout=log, stderr=subprocess.STDOUT)
    try:
        end = time.time() + 45
        last = None
        while time.time() < end:
            if proc.poll() is not None:
                break
            try:
                last = _http_json(view_port, '/state')
                return proc, log
            except Exception:
                pass
            time.sleep(0.3)
        raise RuntimeError('孪生未就绪（view=%d arm=%d）：%s' % (view_port, arm_port, last))
    except BaseException:
        _stop(proc)
        log.close()
        raise


def _stop(proc):
    if proc is None or proc.poll() is not None:
        return
    try:
        proc.terminate()
        proc.wait(timeout=5)
    except Exception:
        try:
            proc.kill()
            proc.wait(timeout=5)
        except Exception:
            pass


class _BoundEnv:
    def __init__(self, service, episode_id):
        self.service = service
        self.episode_id = episode_id
        self.seq = 0

    def capture(self, request):
        self.seq += 1
        identity = RequestIdentity(episode_id=self.episode_id,
                                   request_id='vlm-%04d' % self.seq, sequence=self.seq)
        return self.service.capture(identity, request)

    def snapshot(self, snapshot_id):
        return self.service.snapshot(snapshot_id)


def _invoke(handler, **arguments):
    try:
        return handler(**arguments)
    except Exception as error:  # noqa: BLE001 - 和 observation_tools 统一的拒绝语义
        return ToolOutput(success=False, error=str(error), extra={'no_execution': True})


def run():
    root = (HERE.parent.parent / '.workbuddy' / 'tmp' / 'vlm_tools_framework').resolve()
    root.mkdir(parents=True, exist_ok=True)
    import tempfile
    work = Path(tempfile.mkdtemp(prefix='vlmfw-', dir=str(root))).resolve()

    if not vlm_judge.is_server_up():
        print('核心假设不成立：本地 VLM 端点不可达 (%s)，请先启动 llama-server。'
              % vlm_judge.DEFAULT_ENDPOINT)
        return 1

    view_port = _free_tcp_port()
    arm_port = _free_udp_port()
    proc = log = None
    service = owned = store = None
    try:
        proc, log = _start_twin(view_port, arm_port, str(work / 'twin.log'), 'scene_mobility.json')
        twin_url = 'http://127.0.0.1:%d' % view_port

        backend = EspBackend(arm_host='127.0.0.1', arm_port=arm_port, camera_url=twin_url,
                             camera=CAM, episode_id='vlm-framework',
                             task='VLM 判断层框架接入验收', depth_enabled=False)
        # ask_vlm 固定 include_depth=False（近场纯 RGB，和 look('rgb') 同一套契约）：
        # 环境服务必须以 depth_enabled=False（对应 --no-depth）启动，否则源头拒绝。
        store = ArtifactStore()
        owned = OwnedAdapter(lambda: backend)
        info = EpisodeInfo(episode_id='vlm-framework', task='VLM 判断层框架接入验收',
                           environment=owned.description,
                           capabilities=['pose', 'published_observations'],
                           integration='esp_robot')
        service = EnvironmentService(owned, info, store)
        service.initialize()
        bound = _BoundEnv(service, 'vlm-framework')
        episode = SimpleNamespace(
            description=info, env=bound,
            require_active=lambda: None,
            invoke=_invoke,
            artifact_mirror=SimpleNamespace(store=store, mirror_ref=lambda ref: ref),
            episode_id='vlm-framework')

        tools_provider = AskVLMTools(episode)
        tools = {tool.name: tool.handler for tool in tools_provider.get_tools()}

        before_capture_count = backend.capture_count
        result = tools['ask_vlm'](question='图中最主要的物体是什么颜色？用一个词回答。')

        if result.success is False:
            print('ask_vlm error:', result.error)
        ok = (result.success is not False and result.extra.get('raw_text')
              and backend.capture_count == before_capture_count + 1
              and result.extra.get('frame_source') == 'twin')
        print('[%s] ask_vlm_via_real_episode_chain  answer=%r confidence=%r frame_source=%s '
              'latency_sec=%s capture_count=%d->%d'
              % ('PASS' if ok else 'FAIL', result.extra.get('answer'),
                 result.extra.get('confidence'), result.extra.get('frame_source'),
                 result.extra.get('latency_sec'), before_capture_count, backend.capture_count))
        print('raw_text: %r' % result.extra.get('raw_text'))

        report = {
            'schema': 'esp_vlm_tools_framework_v1',
            'status_label': ('ask_vlm 工具经由真实 EnvironmentService -> EspBackend -> '
                             'TwinCamera HTTP -> pc/twin/server.py 链路调用一次；'
                             '后端换真机时，AskVLMTools 代码与调用方式不变，仅 EspBackend '
                             '内部相机源需换成真实 Astra（camera.py 已为此预留同结构返回值）'),
            'pass': bool(ok),
            'answer': result.extra.get('answer'), 'confidence': result.extra.get('confidence'),
            'evidence': result.extra.get('evidence'), 'raw_text': result.extra.get('raw_text'),
            'frame_source': result.extra.get('frame_source'),
            'latency_sec': result.extra.get('latency_sec'),
            'capture_count_before': before_capture_count, 'capture_count_after': backend.capture_count,
            'known_boundary': (
                '本脚本验证的是环境“当前这一帧”经由框架链路被真实问询，不是把离线照片'
                '（如 HaGRID 真实手势图）喂给这条链路——喂历史/外部图片给 VLM 不经过 '
                'episode.env.capture()，这是 observation 抽象本身的职责边界，在仿真和真机'
                '下都一样，不因本次任务而新增。'),
        }
        with open(work / 'vlm_tools_framework_report.json', 'w', encoding='utf-8') as f:
            json.dump(report, f, ensure_ascii=False, indent=2)
        print('report:', work / 'vlm_tools_framework_report.json')
        return 0 if ok else 1
    finally:
        if service is not None:
            try:
                service.close()
            except Exception:
                pass
        if owned is not None:
            try:
                owned.close()
            except Exception:
                pass
        if store is not None:
            try:
                store.close()
            except Exception:
                pass
        _stop(proc)
        if log is not None:
            try:
                log.close()
            except Exception:
                pass


if __name__ == '__main__':
    sys.exit(run())
