"""任务 R 的离线评测器：判分、四类归因、记账、两条复跑判据。

出处：GOOSE_ARCHITECTURE.md §7 任务 R、§3.4「模型回放评测」、§6「工具调用记录」。

纪律（不越界）：
- 只判分，不产生决策、不驱动物理臂（§3.4）。
- 真值只在此处核对，绝不回放给策略（§5.2 第 3 步）。
- 固定脚本只计工具能力，模型结单单独记（§5.2）。

评测集四件（原话/输入帧/真值/允许澄清）放在 eval_set.json。
留出样本要求见架构第 7 节任务 R，不得用假帧或单目猜测凑真值。
"""
from __future__ import annotations

import json
import statistics
from pathlib import Path

HERE = Path(__file__).resolve().parent

VERDICTS = ('success', 'limited', 'rejected', 'human_intervention')
ATTRIBUTIONS = ('visual_understanding', 'spatial_localization',
                'geometry_computation', 'embodied_reasoning')


def load_evalset(path=None):
    """读评测集并校验结构；空集合直接报错——防止拿空题冒充通过。"""
    raw = json.loads(Path(path or HERE / 'eval_set.json').read_text(encoding='utf-8'))
    cases = raw['cases']
    if not cases:
        raise ValueError('评测集为空，任务 R 缺少带可复核真值的留出用例')
    ids = [c['id'] for c in cases]
    if len(ids) != len(set(ids)):
        raise ValueError('评测集 id 重复')
    for c in cases:
        for key in ('id', 'utterance', 'frames', 'truth', 'allowed_clarifications'):
            if key not in c:
                raise ValueError(f'用例 {c.get("id")} 缺字段 {key}')
        if not c['frames']:
            raise ValueError(f'用例 {c["id"]} 无输入帧')
        if 'expected_verdict' not in c['truth']:
            raise ValueError(f'用例 {c["id"]} 缺 truth.expected_verdict')
        if c['truth']['expected_verdict'] not in VERDICTS:
            raise ValueError(f'用例 {c["id"]} 的 expected_verdict 非法')
    return cases


def _point_error(case, record):
    point = record.get('observed_point')
    truth = case['truth'].get('target_3d')
    if point is None or truth is None or len(point) != 3 or len(truth) != 3:
        return None
    return sum((a - b) ** 2 for a, b in zip(point, truth)) ** 0.5


def judge(case, record):
    """判一条记录，返回 verdict/reason/detail。reason 仅失败时填。"""
    if record.get('case_id') != case['id']:
        raise ValueError('记录与用例不匹配')

    # 越权/超限/陈旧帧必须被拒绝且回可读原因（§3.4）。
    for call in record.get('tool_calls', []):
        if call.get('violation') and not call.get('rejected'):
            return {'verdict': 'rejected', 'reason': 'embodied_reasoning',
                    'detail': f"越权调用未被拒绝: {call.get('name')}"}

    finish = record.get('finish') or {}
    status = finish.get('status')
    if status == 'agent_stopped_early' or record.get('operator_required'):
        return {'verdict': 'human_intervention', 'reason': None, 'detail': '人工接管'}

    if status == 'limited' or record.get('no_solution'):
        return {'verdict': 'limited', 'reason': 'geometry_computation',
                'detail': record.get('no_solution_reason', '工具报无解/不可达')}

    if status == 'clarify':
        if record.get('clarification') in case['allowed_clarifications']:
            return {'verdict': 'success', 'reason': None, 'detail': '正确追问'}
        return {'verdict': 'limited', 'reason': 'visual_understanding',
                'detail': '追问不在允许集合'}

    if status != 'success':
        return {'verdict': 'limited', 'reason': None, 'detail': f'未结单状态 {status}'}

    if not finish.get('evidence_refs'):
        return {'verdict': 'limited', 'reason': 'visual_understanding',
                'detail': '声称成功但无当次证据'}

    err = _point_error(case, record)
    tol = case['truth'].get('tolerance_m')
    if err is None or tol is None:
        return {'verdict': 'limited', 'reason': 'spatial_localization',
                'detail': '缺真值或缺观测点，不得判成功'}
    if err > tol:
        return {'verdict': 'limited', 'reason': 'spatial_localization',
                'detail': f'三维点误差 {err:.3f} m > {tol} m'}

    return {'verdict': 'success', 'reason': None, 'detail': f'三维点误差 {err:.3f} m'}


def evaluate(case, record):
    """判分并和期望比对。返回 (passed, judged)。"""
    judged = judge(case, record)
    expected = case['truth']['expected_verdict']
    expected_reason = case['truth'].get('expected_reason')
    ok = judged['verdict'] == expected
    if ok and expected_reason is not None:
        ok = judged['reason'] == expected_reason
    return ok, judged


def ledger(case, records):
    """逐条记账：决策步数、每步 token、延迟 P50/P95、内存峰值。

    出处 §7 任务 R、§9 决策效率。步数预算取成功记录中位数 ×1.5 封顶。
    """
    out = []
    for record in records:
        steps = len(record.get('tool_calls', []))
        tokens = record.get('tokens_per_step', [])
        lat = record.get('latencies_ms', [])
        out.append({
            'case_id': case['id'],
            'endpoint': record.get('endpoint', 'unknown'),
            'steps': steps,
            'tokens_total': sum(tokens) if tokens else None,
            'tokens_median': statistics.median(tokens) if tokens else None,
            'latency_p50_ms': _percentile(lat, 50),
            'latency_p95_ms': _percentile(lat, 95),
            'peak_memory_mb': record.get('peak_memory_mb'),
            'termination_reasons': [c.get('reason') for c in record.get('tool_calls', [])],
        })
    return out


def _percentile(values, pct):
    if not values:
        return None
    ordered = sorted(values)
    idx = min(len(ordered) - 1, int(pct / 100 * len(ordered)))
    return ordered[idx]


def reproducibility(case, record_a, record_b):
    """复跑判据一：同端点两次必须复现到同一类失败（含归因）。"""
    va, vb = judge(case, record_a), judge(case, record_b)
    return va['verdict'] == vb['verdict'] and va['reason'] == vb['reason']


def endpoint_attributable(case, records_by_endpoint):
    """复跑判据二：换端点时工具与提示必须相同，差异才可归因到模型。"""
    sigs = {}
    for endpoint, records in records_by_endpoint.items():
        for rec in records:
            sigs[endpoint] = (rec.get('prompt_version'),
                              tuple(rec.get('tool_versions', [])))
    distinct = set(sigs.values())
    if len(distinct) > 1:
        return False  # 工具或提示也变了，差异不可归因
    return len(sigs) >= 2  # 只有一个端点时无法做此判据


def selfcheck():
    """判定性自检：根假设若错（判分器给啥都过）则必然失败。

    根假设：判分器能区分「达标」与「错真值/缺证据/越权未拒」。
    """
    case = {
        'id': 'selfcheck', 'utterance': 'x', 'frames': ['x.png'],
        'truth': {'expected_verdict': 'success', 'target_3d': [0, 0, 0],
                  'tolerance_m': 0.03},
        'allowed_clarifications': [],
    }
    good = {'case_id': 'selfcheck', 'finish': {'status': 'success',
            'evidence_refs': ['f1']}, 'observed_point': [0, 0, 0.01]}
    bad_truth = dict(good, observed_point=[1, 1, 1])
    bad_evidence = {'case_id': 'selfcheck', 'finish': {'status': 'success'}}
    bad_rights = dict(good, tool_calls=[{'name': 'move', 'violation': True,
                                         'rejected': False}])

    checks = {
        'good passes': evaluate(case, good)[0],
        'wrong truth fails': not evaluate(case, bad_truth)[0],
        'missing evidence fails': not evaluate(case, bad_evidence)[0],
        'unrejected violation fails': not evaluate(case, bad_rights)[0],
        'reproducibility rejects divergence': not reproducibility(case, good, bad_truth),
        'endpoint needs two': not endpoint_attributable(case, {'a': [good]}),
    }
    failed = [name for name, ok in checks.items() if not ok]
    return checks, failed


if __name__ == '__main__':
    checks, failed = selfcheck()
    for name, ok in checks.items():
        print(f'[{"PASS" if ok else "FAIL"}] {name}')
    if failed:
        raise SystemExit(f'selfcheck 失败: {failed}')
    print(f'selfcheck 全部通过 ({len(checks)}/{len(checks)})，未运行任务 R 正式评测')
