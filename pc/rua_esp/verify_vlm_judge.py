"""能力层验证 / 仿真探索脚本：验证 vlm_judge.py 这个通用判断接口。

目的不是证明某一个具体任务（比如水位判读）调得准，而是验证同一个
``vlm_judge.ask()`` 接口在多种不同性质的视觉任务上都能给出合理的开放式判断，
并且确实在看图（换一张内容不同的图答案会跟着变），而不是不管给什么图都吐一个
固定答案。

若核心假设不成立会如何失败（AGENTS.md 第 10 条要求）：
* 假设"本地 VLM 服务已在 vlm_judge.DEFAULT_ENDPOINT 监听"——不成立时
  ``is_server_up()`` 返回 False，脚本立刻退出并打印清楚原因，不会把"服务没启动"
  误判成"任务通过"。
* 假设"VLM 真的在看图像内容，不是输出固定模板"——用判别式图像对验证：同一个
  问题换一张内容不同的图（红块/蓝块、J1 转角左/右、计数 1/3），若两次回答的
  raw_text 完全相同，判为 FAIL（strong_signal_of_not_looking_at_image）。

状态：本脚本及其结果属于"能力层验证 / 仿真探索"，不代表正式验收，不写入
FACTS.md / GOOSE_ARCHITECTURE.md。

资产来源：
* 真实帧：.workbuddy/archive/fpv_reference/ 下 2026-12-20 实机重采的 FPV 标定照片
  （只读引用，未修改），配合 pc/calibration/fpv_reference.json 的 tag 做索引。
* 合成占位图：pc/rua_esp/vlm_assets/synthetic/，文件里烧录了
  "SYNTHETIC PLACEHOLDER" 水印，不是真实照片。
"""
from __future__ import annotations

import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import vlm_judge  # noqa: E402

ROOT = os.path.dirname(os.path.abspath(__file__))
REAL_DIR = os.path.normpath(os.path.join(ROOT, '..', '..', '.workbuddy', 'archive', 'fpv_reference'))
SYN_DIR = os.path.join(ROOT, 'vlm_assets', 'synthetic')
REPORT_PATH = os.path.join(ROOT, 'vlm_assets', 'verify_vlm_judge_report.json')


def real(name):
    path = os.path.join(REAL_DIR, name)
    if not os.path.isfile(path):
        raise SystemExit('真实参考帧缺失，无法验证: %s' % path)
    return path


def syn(name):
    path = os.path.join(SYN_DIR, name)
    if not os.path.isfile(path):
        raise SystemExit('合成占位图缺失，无法验证: %s' % path)
    return path


# 每条用例: (task_type, case_id, image_path, question, 期望子串列表或 None)
# 期望子串用于粗略自检，VLM 回答本来就是开放式自然语言，不强行要求精确匹配；
# 匹配不上只记 expected_match=False，不代表 vlm_judge.py 本身坏了。
CASES = [
    ('object_color', 'real_no_red_block',
     real('cal4_fpv_j1_+00.jpg'),
     '图中是否有红色方块？如果有，说明大致在画面左/中/右；如果没有，就如实说没有，不要编造。',
     ('没有', '无', '不')),
    ('object_color', 'synthetic_red_block',
     syn('obj_red_block.png'),
     '图中是否有红色方块？如果有，说明大致在画面左/中/右；如果没有，就如实说没有。',
     ('红', '有')),
    ('object_color', 'synthetic_blue_block',
     syn('obj_blue_block.png'),
     '图中是否有红色方块？如果有，说明大致在画面左/中/右；如果没有，就如实说没有。',
     ('没有', '无', '蓝')),

    ('scene_pose', 'real_gripper_tip_left',
     real('cal4_fpv_j1_-09.jpg'),
     '这张图里可见一个橙色的机械爪（夹爪）。它的尖端大致在画面的左边、中间还是右边？'
     '只看位置，不要管其他物体。',
     ('左',)),
    ('scene_pose', 'real_gripper_tip_right',
     real('cal4_fpv_j1_+09.jpg'),
     '这张图里可见一个橙色的机械爪（夹爪）。它的尖端大致在画面的左边、中间还是右边？'
     '只看位置，不要管其他物体。',
     ('右',)),

    ('counting', 'synthetic_count_1',
     syn('count_1.png'),
     '画面里有几个彩色圆形？直接回答数字。',
     ('1', '一个')),
    ('counting', 'synthetic_count_3',
     syn('count_3.png'),
     '画面里有几个彩色圆形？直接回答数字。',
     ('3', '三个')),
]

# 判别式图像对：同一个问题，图像内容不同，期望回答也不同。
DISCRIMINATIVE_PAIRS = [
    ('object_color', 'synthetic_red_block', 'synthetic_blue_block'),
    ('scene_pose', 'real_gripper_tip_left', 'real_gripper_tip_right'),
    ('counting', 'synthetic_count_1', 'synthetic_count_3'),
]


def run():
    if not vlm_judge.is_server_up():
        raise SystemExit(
            '核心假设不成立：VLM 端点不可达 (%s)。请先启动 llama-server 再跑本脚本，'
            '不把"服务未启动"记为通过。' % vlm_judge.DEFAULT_ENDPOINT)

    by_id = {}
    results = []
    for task_type, case_id, path, question, expected_substrings in CASES:
        try:
            res = vlm_judge.ask(path, question)
            error = None
        except vlm_judge.VLMJudgeError as exc:
            res = None
            error = str(exc)
        text_for_match = ((res.get('answer') or '') + ' ' + (res.get('raw_text') or '')) if res else ''
        expected_match = bool(expected_substrings) and any(s in text_for_match for s in expected_substrings)
        record = {
            'task_type': task_type, 'case_id': case_id, 'image': os.path.basename(path),
            'question': question, 'expected_substrings': expected_substrings,
            'expected_match': expected_match, 'error': error,
            'raw_text': res.get('raw_text') if res else None,
            'answer': res.get('answer') if res else None,
            'confidence': res.get('confidence') if res else None,
            'latency_sec': res.get('latency_sec') if res else None,
        }
        results.append(record)
        by_id[case_id] = record
        print('[%s/%s] expected_match=%s answer=%r' % (
            task_type, case_id, expected_match, record['answer'] or record['raw_text']))

    discriminative = []
    for task_type, id_a, id_b in DISCRIMINATIVE_PAIRS:
        a, b = by_id[id_a], by_id[id_b]
        same_text = (a['raw_text'] is not None and a['raw_text'] == b['raw_text'])
        pair_record = {
            'task_type': task_type, 'case_a': id_a, 'case_b': id_b,
            'raw_text_a': a['raw_text'], 'raw_text_b': b['raw_text'],
            'answers_differ': (not same_text),
        }
        discriminative.append(pair_record)
        status = 'PASS(回答随图像变化)' if pair_record['answers_differ'] else 'FAIL(两张不同图给出完全相同回答——可能没真在看图)'
        print('[discriminative/%s] %s vs %s -> %s' % (task_type, id_a, id_b, status))

    task_types_covered = sorted(set(r['task_type'] for r in results))
    n_expected_match = sum(1 for r in results if r['expected_match'])
    n_errors = sum(1 for r in results if r['error'])
    n_discriminative_pass = sum(1 for p in discriminative if p['answers_differ'])

    summary = {
        'schema': 'esp_vlm_judge_verify_v1',
        'status_label': '能力层验证/仿真探索，非正式验收',
        'endpoint': vlm_judge.DEFAULT_ENDPOINT,
        'task_types_covered': task_types_covered,
        'n_cases': len(results),
        'n_expected_match': n_expected_match,
        'n_errors': n_errors,
        'n_discriminative_pairs': len(discriminative),
        'n_discriminative_pass': n_discriminative_pass,
        'cases': results,
        'discriminative_pairs': discriminative,
    }
    with open(REPORT_PATH, 'w', encoding='utf-8') as f:
        json.dump(summary, f, ensure_ascii=False, indent=2)

    print('\n==== 汇总（能力层验证/仿真探索，非正式验收） ====')
    print('覆盖任务类型: %s' % task_types_covered)
    print('用例数=%d, 与预期子串匹配=%d, 调用出错=%d' % (len(results), n_expected_match, n_errors))
    print('判别式图像对=%d, 回答随图像变化的=%d' % (len(discriminative), n_discriminative_pass))
    print('报告已写入: %s' % REPORT_PATH)

    if n_discriminative_pass < len(discriminative):
        print('\n[WARN] 存在判别式图像对回答未变化，说明 vlm_judge 在该场景下可能没有'
              '真正依据图像内容作答，需要人工核查，不能当作接口验证通过。')
        return 1
    if len(task_types_covered) < 3:
        print('\n[WARN] 覆盖任务类型不足 3 种，不满足验证要求。')
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(run())
