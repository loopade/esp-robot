"""真实手势照片验证脚本（2026-12-25 新增，替代 verify_gesture.py 的合成占位图路径）。

背景：verify_gesture.py 此前只用项目自己画的"简笔画占位图"
（vlm_assets/synthetic/gesture_*.png，图片里烧录了 "SYNTHETIC PLACEHOLDER" 水印），
该脚本和对应的 gesture.py/verify_gesture_report.json 已经在文件内明确标注这不是正式验收，
不代表真实手势识别能力。本脚本改用真实数据集 HaGRID 的样本照片，是对"真实人手照片
场景下识别效果"的首次验证，取代占位图路径来回答"VLM 能不能认真实手"这个问题。

数据来源与许可证（见 .workbuddy/tmp/log_real_assets_fix_2026-12-25.md 的完整记录）：
* 原始数据集：HaGRID (HAnd Gesture Recognition Image Dataset)，作者 Alexander Kapitanov /
  Andrey Makhlyarchuk / Karina Kvanchiani，716GB、552,992 张 1080p 图。
* 实际下载源：HuggingFace `Jayabalambika/hagrid-classification-512p-dataset`
  （HaGRID 的 512p 分类重打包版，507,050 张图，18 类手势标签）。许可证继承自 HaGRID 的
  CC BY-SA 4.0（HuggingFace API 对同源的 `cj-mills/hagrid-sample-120k-384p` 返回
  `"license":"cc-by-sa-4.0"`，两者均为同一原始数据的重打包，未见该库单独声明过更严格的许可证）。
* 下载方式：HuggingFace `datasets-server` 的 `/rows` 接口按 (offset, length) 取回单条
  样本的真实图片签名直链（JPEG），逐张下载到本地，没有下载整个 parquet 分片
  （每个分片约 500MB）或原始 zip（3.49GB）。
* 本地落盘：`pc/rua_esp/vlm_assets/real_gestures/hagrid_<label>_<n>.jpg`，共 8 张，
  覆盖 fist / palm / one / peace 四类，每类 2 张（peace 不在 gesture.py 当前识别的
  三分类范围内，仅作为额外探索样本，不计入主验证）。

核心假设与失败路径（和 verify_gesture.py 保持同样的治理纪律）：
* 假设"VLM 端点可达" —— 不成立时 vlm_judge.is_server_up() 为 False，立即退出，不把
  "服务未启动"算成通过。
* 假设"同一个 VLM 判断接口不用任何手势专用 prompt 调参就能分辨真实手势" —— 本脚本
  **没有**为了让这几张真实照片"认出来"而修改 gesture.GESTURE_QUESTION 的措辞或新增
  手势专用规则；用的是 gesture.py 现成的 open_palm/fist/pointing 三分类问题，
  完全和 verify_gesture.py 跑合成图时用的是同一份代码、同一个问题。如果真实照片下
  识别变差，这是要如实记录的发现，不是要去调 prompt "抢救"的东西。
"""
from __future__ import annotations

import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import vlm_judge  # noqa: E402
import gesture  # noqa: E402

ROOT = os.path.dirname(os.path.abspath(__file__))
REAL_DIR = os.path.join(ROOT, 'vlm_assets', 'real_gestures')
REPORT_PATH = os.path.join(ROOT, 'vlm_assets', 'verify_gesture_real_report.json')

# 主验证：3 类 x 2 张，映射到 gesture.py 现成的三分类（不新增类别、不改措辞）。
MAIN_CASES = [
    ('open_palm', 'hagrid_palm_1.jpg'),
    ('open_palm', 'hagrid_palm_2.jpg'),
    ('fist', 'hagrid_fist_1.jpg'),
    ('fist', 'hagrid_fist_2.jpg'),
    ('pointing', 'hagrid_one_1.jpg'),
    ('pointing', 'hagrid_one_2.jpg'),
]

# 额外探索：HaGRID 的 "peace"（剪刀手/V字）不在 gesture.py 当前三分类范围内，
# 不强行归类，只记录 VLM 的原始开放式回答，供后续决定是否要扩展分类表。
EXTRA_CASES = [
    ('peace(not_in_taxonomy)', 'hagrid_peace_1.jpg'),
    ('peace(not_in_taxonomy)', 'hagrid_peace_2.jpg'),
]


def run():
    if not vlm_judge.is_server_up():
        raise SystemExit(
            '核心假设不成立：VLM 端点不可达 (%s)，请先启动 llama-server。'
            % vlm_judge.DEFAULT_ENDPOINT)

    main_results = []
    for expected_label, filename in MAIN_CASES:
        path = os.path.join(REAL_DIR, filename)
        if not os.path.isfile(path):
            raise SystemExit('真实手势照片缺失: %s' % path)
        res = gesture.classify_gesture(path)
        label_match = (res['gesture_label'] == expected_label)
        record = {
            'expected_label': expected_label, 'image': filename,
            'gesture_label': res['gesture_label'], 'label_match': label_match,
            'answer': res.get('answer'), 'raw_text': res.get('raw_text'),
            'confidence': res.get('confidence'), 'latency_sec': res.get('latency_sec'),
        }
        main_results.append(record)
        print('[real_gesture/%s] file=%s label_match=%s gesture_label=%s answer=%r' % (
            expected_label, filename, label_match, res['gesture_label'], res.get('answer')))

    extra_results = []
    for tag, filename in EXTRA_CASES:
        path = os.path.join(REAL_DIR, filename)
        if not os.path.isfile(path):
            raise SystemExit('真实手势照片缺失: %s' % path)
        res = gesture.classify_gesture(path)
        record = {
            'tag': tag, 'image': filename,
            'gesture_label_forced_into_3class': res['gesture_label'],
            'answer': res.get('answer'), 'raw_text': res.get('raw_text'),
        }
        extra_results.append(record)
        print('[extra/%s] file=%s forced_3class_label=%s raw_text=%r' % (
            tag, filename, res['gesture_label'], res.get('raw_text')))

    n_match = sum(1 for r in main_results if r['label_match'])
    summary = {
        'schema': 'esp_gesture_verify_real_v1',
        'status_label': (
            '真实手势照片验证（非合成占位图）；数据来源 HuggingFace '
            'Jayabalambika/hagrid-classification-512p-dataset（HaGRID 重打包，'
            'CC BY-SA 4.0）；见 .workbuddy/tmp/log_real_assets_fix_2026-12-25.md'
        ),
        'endpoint': vlm_judge.DEFAULT_ENDPOINT,
        'n_main_cases': len(main_results), 'n_label_match': n_match,
        'main_cases': main_results,
        'extra_cases_not_in_taxonomy': extra_results,
    }
    with open(REPORT_PATH, 'w', encoding='utf-8') as f:
        json.dump(summary, f, ensure_ascii=False, indent=2)

    print('\n==== 汇总（真实手势照片，HaGRID 数据集，非占位图） ====')
    print('主验证用例=%d, 标签匹配=%d/%d' % (len(main_results), n_match, len(main_results)))
    print('报告已写入: %s' % REPORT_PATH)

    if n_match < len(main_results):
        print('\n[发现] 真实照片场景下存在标签不匹配，如实记录，不是失败也不是成功的粉饰——'
              '这正是本任务要暴露的"占位图 vs 真实照片下识别效果差异"。')
    return 0


if __name__ == '__main__':
    sys.exit(run())
