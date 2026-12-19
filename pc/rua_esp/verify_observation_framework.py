"""只读观测的框架 direct 工具链路验收（需要已安装 uni-robot-agent 0.2.x）。

    python pc/rua_esp/verify_observation_framework.py

走真实的框架绑定与环境服务：ObservationTools(bind_tools) → EnvironmentService
→ EspBackend → TwinCamera HTTP → pc/twin/server.py，另起一个空闲端口的孪生。
不依赖仓库里的任何临时副本；缺 uni-robot-agent 时明确报缺项（退出码 2）。

验证（pc/rua_esp/README.md「只读观测复验」第 5 条）：
  * 默认服务（depth_enabled=True，相机 has_depth=True）：look(rgbd) 成功并从孪生
    取回真实采集时刻（单调钟，非计数器/到达时间）；locate 得车身三维点；
    look(rgb) 无法在源头关深度 → 采集前明确拒绝，不发起相机请求、不产生新快照；
  * --no-depth 服务（depth_enabled=False，相机 has_depth=False）：look(rgbd) 在采集前
    拒绝；look(rgb) 成功且相机请求 include_depth=False、快照 depth_m=None（请求端与
    快照端一致）；locate 只回二维 near_field_rgb_only，active_observations 不含三维点；
  * 中文属性指物（text）经同一框架链路：默认服务下返回候选与车身点、登记实时层并
    给出跟踪摘要；--no-depth 服务下只回二维候选与原因（任务 G + P）。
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

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
TWIN_DIR = HERE.parent / 'twin'
sys.path.insert(0, str(HERE))

try:
    import uni_robot_agent  # noqa: F401
except ImportError as error:  # 缺项要显式报告，不能假通过
    print('MISSING_DEPENDENCY: 需要已安装的 uni-robot-agent 才能跑框架链路：%s' % error)
    raise SystemExit(2)

from backend import CAM, EspBackend  # noqa: E402
from rua_integrations.esp_robot.observation_tools import ObservationTools  # noqa: E402
from uni_robot_agent.artifacts.store import ArtifactStore  # noqa: E402
from uni_robot_agent.services.environment.contracts import (  # noqa: E402
    EpisodeInfo, RequestIdentity, RequestRejected,
)
from uni_robot_agent.services.environment.owner import OwnedAdapter  # noqa: E402
from uni_robot_agent.services.environment.service import EnvironmentService  # noqa: E402
from uni_robot_agent.tools.toolkit import ToolOutput  # noqa: E402


class Report:
    def __init__(self):
        self.cases = []

    def check(self, name, passed, detail=None):
        self.cases.append({'name': name, 'pass': bool(passed), 'detail': detail or {}})
        print('[%s] %s  %s' % ('PASS' if passed else 'FAIL', name,
                               json.dumps(detail or {}, ensure_ascii=False)[:220]))
        return bool(passed)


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


def _start_twin(view_port, arm_port, log_path):
    log = open(log_path, 'w', encoding='utf-8')
    proc = subprocess.Popen(
        [sys.executable, 'server.py', '--scene', 'scene_mobility.json',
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
                if 'landmark_red' in (last.get('objects') or {}):
                    return proc, log
            except Exception:
                pass
            time.sleep(0.3)
        raise RuntimeError('孪生未就绪（view=%d arm=%d）：%s'
                           % (view_port, arm_port, (last or {}).get('objects')))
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
    """把框架 EnvironmentService 暴露成工具层 episode.env 的接口（真实快照链路）。"""

    def __init__(self, service, episode_id):
        self.service = service
        self.episode_id = episode_id
        self.seq = 0

    def capture(self, request):
        self.seq += 1
        identity = RequestIdentity(episode_id=self.episode_id,
                                   request_id='obs-%04d' % self.seq, sequence=self.seq)
        return self.service.capture(identity, request)

    def snapshot(self, snapshot_id):
        return self.service.snapshot(snapshot_id)


def _invoke(handler, **arguments):
    """与框架 Episode.invoke 相同的拒绝语义：RequestRejected 转成失败回执。"""
    try:
        return handler(**arguments)
    except RequestRejected as error:
        return ToolOutput(success=False, error=str(error), extra={'no_execution': True})
    except ValueError as error:
        return ToolOutput(success=False, error=str(error), extra={'no_execution': True})


def _bind_tools(service, info, store, episode_id):
    bound = _BoundEnv(service, episode_id)
    episode = SimpleNamespace(
        description=info, env=bound, invoke=_invoke,
        require_active=lambda: None,
        artifact_mirror=SimpleNamespace(store=store, mirror_ref=lambda ref: ref),
        episode_id=episode_id)
    tools = {tool.name: tool.handler for tool in ObservationTools(episode).get_tools()}
    return tools, bound, episode


def _rejected(call, *args, **kwargs):
    """调用 bound 工具，返回采集前拒绝的错误文本；成功或非拒绝失败返回 None。"""
    result = call(*args, **kwargs)
    if result.success or not (result.extra or {}).get('no_execution'):
        return None
    return result.error


def run(out_dir=None):
    root = Path(out_dir or (ROOT / '.workbuddy' / 'tmp' / 'observation_fp')).resolve()
    root.mkdir(parents=True, exist_ok=True)
    work = Path(__import__('tempfile').mkdtemp(prefix='framework-', dir=str(root))).resolve()
    report = Report()
    view_port = _free_tcp_port()
    arm_port = _free_udp_port()
    proc = log = None
    services = []
    try:
        proc, log = _start_twin(view_port, arm_port, str(work / 'twin.log'))
        twin_url = 'http://127.0.0.1:%d' % view_port

        # ---- 1. 默认服务：相机带深度 ----
        backend = EspBackend(arm_host='127.0.0.1', arm_port=arm_port, camera_url=twin_url,
                             camera=CAM, episode_id='framework-default',
                             task='只读观测框架链路', depth_enabled=True)
        store = ArtifactStore()
        owned = OwnedAdapter(lambda: backend)
        info = EpisodeInfo(episode_id='framework-default', task='只读观测框架链路',
                           environment=owned.description,
                           capabilities=['pose', 'published_observations'],
                           integration='esp_robot')
        service = EnvironmentService(owned, info, store)
        services.append((service, owned, store))
        service.initialize()
        tools, bound, _ = _bind_tools(service, info, store, 'framework-default')

        look_rgbd = tools['look'](mode='rgbd')
        frame = look_rgbd.extra['frame']
        t_now = time.monotonic()
        latency = frame['time']['capture_latency_s']
        report.check('default_look_rgbd_real_capture_time',
                     frame['depth_enabled'] is True and frame['depth'] is not None
                     and frame['depth']['rendered'] is True
                     and frame['source']['kind'] == 'twin'
                     and frame['source']['capture_clock'] == 'host_monotonic'
                     and frame['time']['captured_at'] is not None
                     and abs(t_now - frame['time']['captured_at']) < 5.0
                     and latency is not None and 0.0 <= latency < 1.0,
                     {'time': frame['time'], 'source': frame['source'],
                      'depth': frame['depth']})

        loc_rgbd = tools['locate'](point=[316, 252], target_id='landmark_red')
        rec = loc_rgbd.extra['observation']
        report.check('default_locate_rgbd_publishes_base_point',
                     rec['status'] == 'located_3d' and rec['point_3d'] is not None
                     and rec['point_3d']['frame'] == 'base_link'
                     and rec['evidence_frames'] == [frame['frame_id']]
                     and rec['pixel_region'] is not None
                     and rec['time']['age_s'] is not None and rec['time']['age_s'] < 1.0,
                     {'point': rec['point_3d'], 'time': rec['time']})

        loc_text = tools['locate'](text='红色方块')
        rec_text = loc_text.extra['observation']
        cand_text = (rec_text.get('candidates') or [{}])[0]
        drift = float(np.linalg.norm(
            np.asarray(rec_text['point_3d']['xyz'])
            - np.asarray(rec['point_3d']['xyz']))) if rec_text.get('point_3d') else None
        report.check('default_locate_text_grounding_via_framework',
                     rec_text['status'] == 'located_3d'
                     and len(rec_text.get('candidates') or []) == 1
                     and rec_text['selection']['parsed']['colour'] == 'red'
                     and cand_text['source']['method'] == 'colour_region_connected_component'
                     and cand_text['source']['grounding'] == 'deterministic_chinese_attributes'
                     and rec_text['evidence_frames'] == [frame['frame_id']]
                     and rec_text.get('clarification') is None
                     and isinstance(loc_text.extra.get('tracking'), dict)
                     and loc_text.extra['tracking']['status'] == 'tracked'
                     and drift is not None and drift < 0.03,
                     {'target_id': rec_text.get('target_id'),
                      'candidate': cand_text.get('candidate_id'),
                      'point': (rec_text.get('point_3d') or {}).get('xyz'),
                      'drift_m': drift,
                      'tracking': (loc_text.extra.get('tracking') or {}).get('status')})

        before = (backend.capture_count, bound.seq,
                  service.latest_snapshot()['snapshot_id'])
        rgb_error = _rejected(tools['look'], mode='rgb')
        after = (backend.capture_count, bound.seq,
                 service.latest_snapshot()['snapshot_id'])
        report.check('default_look_rgb_rejected_before_capture',
                     rgb_error is not None and '--no-depth' in rgb_error
                     and before == after,
                     {'error': rgb_error, 'captures_before': before[0],
                      'captures_after': after[0]})

        service.close()
        owned.close()
        store.close()
        services.clear()

        # ---- 2. --no-depth 服务：相机不带深度 ----
        backend_nf = EspBackend(arm_host='127.0.0.1', arm_port=arm_port, camera_url=twin_url,
                                camera=CAM, episode_id='framework-nodepth',
                                task='只读观测框架链路', depth_enabled=False)
        store_nf = ArtifactStore()
        owned_nf = OwnedAdapter(lambda: backend_nf)
        info_nf = EpisodeInfo(episode_id='framework-nodepth', task='只读观测框架链路',
                              environment=owned_nf.description,
                              capabilities=['pose', 'published_observations'],
                              integration='esp_robot')
        service_nf = EnvironmentService(owned_nf, info_nf, store_nf)
        services.append((service_nf, owned_nf, store_nf))
        service_nf.initialize()
        tools_nf, bound_nf, _ = _bind_tools(service_nf, info_nf, store_nf, 'framework-nodepth')

        camera_requests = []
        original_capture = backend_nf.camera_source.capture

        def recording_capture(include_depth=True):
            camera_requests.append(bool(include_depth))
            return original_capture(include_depth=include_depth)

        backend_nf.camera_source.capture = recording_capture

        before_nf = (backend_nf.capture_count, bound_nf.seq,
                     service_nf.latest_snapshot()['snapshot_id'])
        rgbd_error = _rejected(tools_nf['look'], mode='rgbd')
        after_nf = (backend_nf.capture_count, bound_nf.seq,
                    service_nf.latest_snapshot()['snapshot_id'])
        report.check('nodepth_look_rgbd_rejected_before_capture',
                     rgbd_error is not None and before_nf == after_nf
                     and camera_requests == [],
                     {'error': rgbd_error, 'camera_requests': camera_requests})

        look_rgb = tools_nf['look'](mode='rgb')
        frame_rgb = look_rgb.extra['frame']
        snap_rgb = service_nf.latest_snapshot()
        snap_cam = snap_rgb['cameras'][CAM]
        report.check('nodepth_look_rgb_source_depth_off_both_ends',
                     camera_requests == [False]
                     and frame_rgb['depth_enabled'] is False
                     and frame_rgb['depth'] is None
                     and frame_rgb['depth_status'] == 'near_field_rgb_only'
                     and snap_cam.get('depth_m') is None
                     and snap_cam['calibration'].get('capture_clock') == 'host_monotonic'
                     and np.isfinite(snap_rgb['captured_at']),
                     {'camera_requests': camera_requests,
                      'depth_status': frame_rgb['depth_status'],
                      'snapshot_depth_m': snap_cam.get('depth_m')})

        loc_rgb = tools_nf['locate'](point=[316, 252], target_id='landmark_red')
        rec_rgb = loc_rgb.extra['observation']
        active = loc_rgb.extra['active_observations']
        report.check('nodepth_locate_returns_2d_only_no_active_3d',
                     rec_rgb['status'] == '2d_only'
                     and rec_rgb['reject_reason'] == 'near_field_rgb_only'
                     and rec_rgb['point_3d'] is None and rec_rgb['depth'] is None
                     and rec_rgb['pixel_region'] is not None
                     and not any(item.get('point_3d') for item in active),
                     {'status': rec_rgb['status'],
                      'reject_reason': rec_rgb['reject_reason'],
                      'active': active})

        loc_text_nf = tools_nf['locate'](text='红色方块')
        rec_text_nf = loc_text_nf.extra['observation']
        cand_nf = (rec_text_nf.get('candidates') or [{}])[0]
        report.check('nodepth_locate_text_2d_only_with_reason',
                     rec_text_nf['status'] == '2d_only'
                     and rec_text_nf['reject_reason'] == 'near_field_rgb_only'
                     and rec_text_nf['point_3d'] is None
                     and rec_text_nf['depth'] is None
                     and rec_text_nf['pixel_region'] is not None
                     and len(rec_text_nf.get('candidates') or []) == 1
                     and cand_nf.get('status') == '2d_only'
                     and cand_nf.get('reject_reason') == 'near_field_rgb_only'
                     and rec_text_nf['selection']['parsed']['colour'] == 'red'
                     and rec_text_nf.get('clarification') is None,
                     {'status': rec_text_nf['status'],
                      'reason': rec_text_nf['reject_reason'],
                      'candidate_status': cand_nf.get('status'),
                      'pixel_region': rec_text_nf.get('pixel_region')})
    finally:
        for service, owned, store in services:
            try:
                service.close()
            except Exception:
                pass
            try:
                owned.close()
            except Exception:
                pass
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

    failed = [item['name'] for item in report.cases if not item['pass']]
    summary = {'passed': len(report.cases) - len(failed),
               'total': len(report.cases), 'failed': failed}
    path = work / 'framework_report.json'
    path.write_text(json.dumps({'summary': summary, 'cases': report.cases},
                               ensure_ascii=False, indent=2), encoding='utf-8')
    print('SUMMARY %d/%d pass, failed=%s' % (
        summary['passed'], summary['total'], failed or 'none'))
    print('report: %s' % path)
    return not failed


if __name__ == '__main__':
    raise SystemExit(0 if run() else 1)
