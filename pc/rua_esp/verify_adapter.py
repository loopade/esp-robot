"""验证本适配层被 uni-robot-agent 真实框架接受。

    python verify_adapter.py          # 需要孪生在跑（8899）

不自己实现调度与回执：backend 直调之外，还走 EnvironmentService 的协议入口
（OwnedAdapter → step / capture），确认框架真的接受这个后端。

每条都带判定性：若根假设不成立就会 FAIL，不是自洽性指标。
  * 越界关节必须被**拒收**（若静默截断就 FAIL）；
  * `finish` 的 `task_success` 必须是 `None`（若敢报 True/False 就 FAIL——
    环境侧没有物体真值，任何结论都是编造）；
  * native 关节指令必须被接受且计入 `native_steps`（这是 move_joints 的通道）。
"""
from __future__ import annotations

import importlib.util
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from backend import ARM, CAM, EspBackend  # noqa: E402
from uni_robot_agent.artifacts.store import ArtifactStore  # noqa: E402
from uni_robot_agent.services.environment.contracts import (  # noqa: E402
    EpisodeInfo, JointCommand, JointTarget, NativeCommand, PoseCommand,
    RequestIdentity, StepRequest,
)
from uni_robot_agent.services.environment.owner import OwnedAdapter  # noqa: E402
from uni_robot_agent.services.environment.service import EnvironmentService  # noqa: E402

_spec = importlib.util.spec_from_file_location('ik_check', os.path.join(HERE, 'ik_solver.py'))
ik = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(ik)


def ident(n, episode='esp-sim'):
    return RequestIdentity(episode_id=episode, request_id='req-%04d' % n, sequence=n)


def run():
    results = []

    # 1. backend 直调：描述、状态、关节步进、拒收、native 通道、观测、结单。
    b = EspBackend()
    desc = b.description.model_dump()
    s0 = b.read_state()
    results.append(dict(case='description', pass_=bool(desc['arms']) and desc['arms'][0]['name'] == ARM,
                        arms=len(desc['arms']), cameras=len(desc['cameras'])))
    results.append(dict(case='zero_state', pass_=s0.state_version == 0 and not s0.ended,
                        pose=[round(v, 4) for v in s0.arms[ARM].control_pose.position]))

    rep = b.step_pose(PoseCommand(arms={ARM: JointTarget(
        joints=[0.5, 0.3, -0.2, 0.0, 0.0, 0.0], gripper=0.5)}))
    results.append(dict(case='step_joints', pass_=rep.accepted and rep.state.native_steps == 1,
                        accepted=rep.accepted, state_version=rep.state.state_version,
                        diagnostics=rep.diagnostics))

    # 越界目标必须被拒（不静默截断），且回执带可读原因。
    bad = b.step_pose(PoseCommand(arms={ARM: JointTarget(
        joints=[99.0, 0.0, 0.0, 0.0, 0.0, 0.0], gripper=0.5)}))
    results.append(dict(case='reject_out_of_limit',
                        pass_=(not bad.accepted) and bool(bad.diagnostics.get('reason')),
                        reason=bad.diagnostics.get('reason')))

    # native 通道 = move_joints 工具走的那条，必须与 joints 共用同一套限位与回执。
    before = b.native_steps
    native = b.step_native(NativeCommand(values=[0.5, 0.3, -0.2, 0.0, 0.0, 0.0]))
    bad_native = b.step_native(NativeCommand(values=[0.0, 99.0, 0.0, 0.0, 0.0, 0.0]))
    results.append(dict(case='native_joints',
                        pass_=(native.accepted and b.native_steps == before + 1
                               and bool(native.diagnostics.get('arrived'))
                               and not bad_native.accepted),
                        arrived=native.diagnostics.get('arrived'),
                        bad_rejected=not bad_native.accepted,
                        reason=bad_native.diagnostics.get('reason')))

    cap = b.capture()
    results.append(dict(case='capture', pass_=CAM in cap.cameras and cap.cameras[CAM].depth_m is not None,
                        cameras=list(cap.cameras), state_version=cap.state_version))

    fin = b.finish('done', 'success')
    # 语义：环境侧没有真值，就不给结论。报 True/False 都是编造，这里必须是 None。
    results.append(dict(case='finish_no_verdict',
                        pass_=fin.get('task_success', 'missing') is None and b.ended,
                        task_success=fin.get('task_success'), verifier=fin.get('verifier')))

    # 2. 框架真实链路：OwnedAdapter → EnvironmentService → step / capture。
    owned = OwnedAdapter(lambda: EspBackend(episode_id='esp-framework', task='验证适配层'))
    try:
        info = EpisodeInfo(episode_id='esp-framework', task='验证适配层',
                           environment=owned.description,
                           capabilities=['pose', 'published_observations'],
                           integration='esp_robot')
        store = ArtifactStore()
        svc = EnvironmentService(owned, info, store)
        svc.initialize()
        jc = JointCommand(arms={ARM: JointTarget(
            joints=[0.5, 0.3, -0.2, 0.0, 0.0, 0.0], gripper=0.5)})
        reply = svc.step(ident(1, 'esp-framework'), StepRequest(
            command=jc, expected_state_version=svc.info().next_sequence - 1))
        results.append(dict(case='framework_step', pass_=bool(reply),
                            execution_status=reply.get('execution_status'),
                            keys=sorted(reply.keys())[:8]))
        snap = svc.capture(ident(2, 'esp-framework'), __import__(
            'uni_robot_agent.services.environment.contracts',
            fromlist=['CaptureRequest']).CaptureRequest(cameras=[CAM]))
        results.append(dict(case='framework_capture', pass_=bool(snap),
                            keys=sorted(snap.keys())[:8]))
        svc.close()
        store.close()
    finally:
        owned.close()

    ok = all(r['pass_'] for r in results)
    out = os.path.join(HERE, 'runs', 'verify_adapter_report.json')
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, 'w', encoding='utf-8') as handle:
        json.dump(results, handle, ensure_ascii=False, indent=2)
    for r in results:
        print('%s: %s' % (r['case'], 'PASS' if r['pass_'] else 'FAIL'))
        print('  ' + json.dumps(r, ensure_ascii=False)[:200])
    print('ALL', 'PASS' if ok else 'FAIL')
    return ok


if __name__ == '__main__':
    raise SystemExit(0 if run() else 1)
