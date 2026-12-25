"""能力层验证 / 仿真探索脚本：验证 gesture.py（手势识别最小可行模块）。

【2026-12-25 降级标注】本脚本和它用的图片现在是**已废弃的占位样本**，不再代表
手势识别的验证结果——真实人手照片的验证见同目录下的 `verify_gesture_real.py`
（数据来源 HaGRID / HuggingFace `Jayabalambika/hagrid-classification-512p-dataset`，
CC BY-SA 4.0，真实下载的 JPEG 照片，非合成图），结果见
`vlm_assets/verify_gesture_real_report.json` 和
`.workbuddy/tmp/log_real_assets_fix_2026-12-25.md`。本文件保留仅用于回归对比
（"gesture.py 复用 vlm_judge.ask() 这条链路本身能不能跑通"），不要把这里的
PASS 当成真实手势识别能力的证据。

原始声明（历史记录，2026-12-24 当时属实）：当时没有真实人手图像可用（机械臂/
孪生摄像头拍到的是机械爪，不是人手），下面用的是明确标注过的**合成占位图**
（pc/rua_esp/vlm_assets/synthetic/gesture_*.png，图片里烧录了
"SYNTHETIC PLACEHOLDER" 水印）。这只验证"gesture.py 复用 vlm_judge.py 这条
链路本身能不能跑通、换手势答案是否真的跟着变"，不代表对真实手势识别能力的
正式验收——真实验收需要先采集真实手部图像。

若核心假设不成立会如何失败：
* 假设"VLM 端点可达" —— 不成立时 ``vlm_judge.is_server_up()`` 为 False，
  立即退出，不把"服务未启动"算成通过。
* 假设"换一种手势，回答真的会变" —— 用判别式图像对验证：open_palm vs fist
  vs pointing 两两比较 raw_text，若相同则判 FAIL。
"""
from __future__ import annotations

import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import vlm_judge  # noqa: E402
import gesture  # noqa: E402

ROOT = os.path.dirname(os.path.abspath(__file__))
SYN_DIR = os.path.join(ROOT, 'vlm_assets', 'synthetic')
REPORT_PATH = os.path.join(ROOT, 'vlm_assets', 'verify_gesture_report.json')

CASES = [
    ('open_palm', 'gesture_open_palm.png'),
    ('fist', 'gesture_fist.png'),
    ('pointing', 'gesture_pointing.png'),
]


def run():
    if not vlm_judge.is_server_up():
        raise SystemExit(
            '核心假设不成立：VLM 端点不可达 (%s)，请先启动 llama-server。'
            % vlm_judge.DEFAULT_ENDPOINT)

    results = []
    by_name = {}
    for expected_label, filename in CASES:
        path = os.path.join(SYN_DIR, filename)
        if not os.path.isfile(path):
            raise SystemExit('合成占位图缺失: %s' % path)
        res = gesture.classify_gesture(path)
        label_match = (res['gesture_label'] == expected_label)
        record = {
            'expected_label': expected_label, 'image': filename,
            'gesture_label': res['gesture_label'], 'label_match': label_match,
            'answer': res.get('answer'), 'raw_text': res.get('raw_text'),
            'confidence': res.get('confidence'), 'latency_sec': res.get('latency_sec'),
        }
        results.append(record)
        by_name[expected_label] = record
        print('[gesture/%s] label_match=%s gesture_label=%s answer=%r' % (
            expected_label, label_match, res['gesture_label'], res.get('answer')))

    pairs = [('open_palm', 'fist'), ('fist', 'pointing'), ('open_palm', 'pointing')]
    discriminative = []
    for a_name, b_name in pairs:
        a, b = by_name[a_name], by_name[b_name]
        same_text = (a['raw_text'] is not None and a['raw_text'] == b['raw_text'])
        rec = {'pair': [a_name, b_name], 'answers_differ': not same_text}
        discriminative.append(rec)
        status = 'PASS' if rec['answers_differ'] else 'FAIL(两种手势给出完全相同回答)'
        print('[discriminative] %s vs %s -> %s' % (a_name, b_name, status))

    n_label_match = sum(1 for r in results if r['label_match'])
    n_discriminative_pass = sum(1 for p in discriminative if p['answers_differ'])
    summary = {
        'schema': 'esp_gesture_verify_v1',
        'status_label': '能力层验证/仿真探索，非正式验收；图像为合成占位图，不是真实手部影像',
        'endpoint': vlm_judge.DEFAULT_ENDPOINT,
        'n_cases': len(results), 'n_label_match': n_label_match,
        'n_discriminative_pairs': len(discriminative),
        'n_discriminative_pass': n_discriminative_pass,
        'cases': results, 'discriminative_pairs': discriminative,
    }
    with open(REPORT_PATH, 'w', encoding='utf-8') as f:
        json.dump(summary, f, ensure_ascii=False, indent=2)

    print('\n==== 汇总（能力层验证/仿真探索，非正式验收，合成占位图） ====')
    print('手势用例=%d, 标签匹配=%d' % (len(results), n_label_match))
    print('判别式图像对=%d, 回答随手势变化的=%d' % (len(discriminative), n_discriminative_pass))
    print('报告已写入: %s' % REPORT_PATH)

    if n_discriminative_pass < len(discriminative):
        print('\n[WARN] 存在不同手势给出相同回答的情况，需要人工核查。')
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(run())
