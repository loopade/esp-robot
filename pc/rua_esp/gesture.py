"""手势识别最小可行模块。

边界（和 vlm_judge.py 的关系）：
* ``vlm_judge.py`` 负责"图像 + 任务描述 -> VLM 开放式判断"这一通用层，和任务
  类型无关。
* 本模块只是把"手势识别"这一个具体任务，翻译成 ``vlm_judge.ask()`` 能接受的
  问题措辞，并对常见手势词汇做一层很薄的归一化（不是确定性 CV 分类器，也不是
  另一套独立的模型调用逻辑——复用同一个 ``vlm_judge.ask``）。

为什么不写确定性 CV 手势分类器：传统方案（肤色分割/轮廓/凸包缺陷计数等）
需要专门针对目标相机、光照和背景调参，而且本任务没有现成的手部数据集或
标注流程去验证这类分类器的阈值；VLM 路线用同一个通用判断接口即可覆盖
“没见过的任务”，更符合治理铁律第 3 条（引入 VLM 的意义就是处理没有专门
准备过的任务）。如果后续发现传统 CV 在具体相机上明显更快更稳，可以再补一条
独立的确定性路径，但不应该和这里的 VLM 路径混在同一份实现里。

状态标注（2026-12-25 更新）：这仍然是能力层验证 / 仿真探索用的最小可行模块，
不是正式验收的手势识别功能——正式验收入口依旧是 FACTS.md/GOOSE_ARCHITECTURE.md，
本模块从未写入、也不应该写入。但验证证据来源已经升级：

* `verify_gesture.py` + `vlm_assets/synthetic/gesture_*.png`：**已废弃的占位样本**，
  图片是项目自己画的简笔画，文件里烧录了 "SYNTHETIC PLACEHOLDER" 水印。这条路径
  只验证"gesture.py 复用 vlm_judge.ask() 这条链路本身能不能跑通、换手势答案是否
  真的跟着变"，**不代表、也从未代表**真实手势识别能力的验证结果，保留只是为了
  留痕和回归对比，不再是本模块状态的主要依据。
* `verify_gesture_real.py` + `vlm_assets/real_gestures/hagrid_*.jpg`：**真实人手照片**，
  来源 HuggingFace `Jayabalambika/hagrid-classification-512p-dataset`（原始数据集
  HaGRID，CC BY-SA 4.0 许可），逐张通过 datasets-server `/rows` 接口下载真实样本，
  不是合成图。实测结果：open_palm/fist/pointing 三分类主验证 6 个用例中 5 个标签
  匹配，1 个真实误判（见 `.workbuddy/tmp/log_real_assets_fix_2026-12-25.md` 的具体
  分析）——这是"真实照片场景下识别效果不如占位简笔画"的真实发现，不是去调
  prompt 抢救出来的数字，`gesture.py`/`vlm_judge.py` 的代码和问题措辞都未因这几张
  测试图而改动。机械臂/孪生摄像头拍到的仍然是机械爪而非人手，这一点没变。
"""
from __future__ import annotations

import vlm_judge

SCHEMA = 'esp_gesture_v1'

GESTURE_QUESTION = (
    "这张图展示的是一个手势（注意：可能是示意用的合成图，不一定是真实照片）。"
    "请判断它最接近张开手掌(open_palm)、握拳(fist)、指向(pointing)这三种里的"
    "哪一种；如果都不像，就如实说明看到的情况，不要为了凑一个类别而强行归类。"
)

# 仅用于把开放式回答归一化成一个短标签，供批量校验用；不是分类依据本身——
# 分类依据是 VLM 的 raw_text/evidence，这里只是摘录关键词。
_LABELS = ('open_palm', 'fist', 'pointing')
_CN_WORD_TO_LABEL = (
    ('张开手掌', 'open_palm'), ('张开的手掌', 'open_palm'), ('手掌张开', 'open_palm'),
    ('握拳', 'fist'), ('拳头', 'fist'),
    ('指向', 'pointing'), ('指着', 'pointing'),
)


def normalize_label(text):
    """从一句开放式回答里摘录最像的标签；摘不出来就返回 None，不瞎猜。"""
    if not text:
        return None
    low = text.lower()
    for label in _LABELS:
        if label in low:
            return label
    for word, label in _CN_WORD_TO_LABEL:
        if word in text:
            return label
    return None


def classify_gesture(image, question=None, **kwargs):
    """对单张图做手势判断。

    返回 ``vlm_judge.ask()`` 的结果 dict，并追加 ``gesture_label`` 字段
    （归一化后的短标签，摘不出来时为 None——调用方应该展示 raw_text 让人工核实，
    而不是假设 None 等于某个默认手势）。
    """
    result = vlm_judge.ask(image, question or GESTURE_QUESTION, **kwargs)
    source_text = result.get('answer') or result.get('raw_text') or ''
    result['gesture_label'] = normalize_label(source_text)
    result['schema'] = SCHEMA
    return result
