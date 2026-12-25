"""通用 VLM 判断层：一张图 + 一句自然语言任务描述/问题 -> VLM 的开放式判断。

定位（区别于 grounding.py）：
* ``grounding.py`` 是确定性词表解析 + 颜色掩码连通域，边界清楚、可复现、不依赖模型
  服务，用于 G/P 任务的指物与跟踪。
* 本模块反过来：不做任何任务相关的硬编码规则，只是把"图 + 问题"转成 OpenAI 兼容
  的 ``/v1/chat/completions`` 请求发给本地 VLM（llama-server + Qwen2.5-VL），
  原样带回模型的自然语言判断。问题可以是任意视觉问题——颜色/计数/姿态/读数……
  都用同一个接口，不为某一类任务单独写死逻辑。

状态标注：这是"能力层验证 / 仿真探索"用的薄封装，不是经过正式验收的感知模块；
不写入 FACTS.md / GOOSE_ARCHITECTURE.md。VLM 的回答是开放式自然语言判断，
不保证数值精度，只用于"方向性是否合理"这一级别的验证。

本地部署前提（2026-12-20 夜已验证，见 .workbuddy/tmp/i_replay/，只读参考）：
llama.cpp（Vulkan 版，winget 装）+ ModelScope 下载的
unsloth/Qwen2.5-VL-3B-Instruct-GGUF（Q4_K_M + mmproj-BF16），
``llama-server`` 提供 OpenAI 兼容接口。

端口说明：任务 I 之前验证过 8080（vision）/8081（text）。2026-12-24 复用时已用
``netstat``/进程列表核实 8080 当前空闲（无 LISTENING、无 llama 进程），本模块
默认端口沿用 8080；若后续与其他并发任务冲突，可用环境变量
``VLM_JUDGE_ENDPOINT`` 覆盖到其他端口（如 8082），不需要改代码。

依赖：核心 ``ask()`` 只用标准库（urllib/json/base64），不要求 cv2/PIL/numpy/
requests——这台机器上这些包当前都不是开箱可用的，核心调用链刻意不依赖它们。
仅当传入 numpy 数组时才按需 import numpy/PIL，缺失时给出清楚的报错而不是瞎猜。
"""
from __future__ import annotations

import base64
import json
import mimetypes
import os
import time
import urllib.error
import urllib.request

SCHEMA = 'esp_vlm_judge_v1'

DEFAULT_ENDPOINT = os.environ.get(
    'VLM_JUDGE_ENDPOINT', 'http://127.0.0.1:8080/v1/chat/completions')
DEFAULT_MODEL = os.environ.get('VLM_JUDGE_MODEL', 'qwen25vl')
DEFAULT_TIMEOUT = 180

# 要求模型按三段式输出，便于下游拿到结构化字段；解析不出时字段留 None，
# 不伪造、不瞎猜——这不是确定性规则，只是对开放式回答的"尽力摘录"。
_STRUCTURE_HINT = (
    "请按以下格式回答，三行，不要输出多余内容：\n"
    "回答: <你的判断，简明扼要>\n"
    "置信度: <高/中/低>\n"
    "依据: <你在图像中具体看到的视觉证据>"
)

_ANSWER_PREFIXES = ('回答', 'Answer', '答案')
_CONFIDENCE_PREFIXES = ('置信度', 'Confidence')
_EVIDENCE_PREFIXES = ('依据', 'Evidence')


class VLMJudgeError(RuntimeError):
    """VLM 端点不可用、超时或返回格式异常时抛出，调用方据此判断能否继续推进。"""


def _load_image_bytes(image):
    """把 path / bytes / numpy 数组统一转成 (bytes, mime)；不支持的类型直接报错。"""
    if isinstance(image, (bytes, bytearray)):
        return bytes(image), 'image/png'
    if isinstance(image, str):
        if not os.path.isfile(image):
            raise VLMJudgeError('图像路径不存在: %s' % image)
        mime = mimetypes.guess_type(image)[0] or 'image/jpeg'
        with open(image, 'rb') as f:
            return f.read(), mime
    try:
        import numpy as np
    except ImportError:
        np = None
    if np is not None and isinstance(image, np.ndarray):
        try:
            from PIL import Image
        except ImportError as exc:
            raise VLMJudgeError(
                '传入了 numpy 数组但当前环境没有 Pillow，无法编码成图像；'
                '请先把数组存成文件（.png/.jpg）再传路径') from exc
        import io
        buf = io.BytesIO()
        Image.fromarray(image).save(buf, format='PNG')
        return buf.getvalue(), 'image/png'
    raise VLMJudgeError('不支持的 image 类型: %r（支持路径字符串 / bytes / numpy 数组）'
                        % type(image))


def _strip_prefix(line, prefixes):
    for prefix in prefixes:
        if line.startswith(prefix):
            rest = line[len(prefix):]
            return rest.lstrip(' :：').strip()
    return None


def parse_structured(text):
    """尽力解析"回答/置信度/依据"三段；解析不出的字段为 None，不猜测补全。"""
    answer = confidence = evidence = None
    for raw_line in text.splitlines():
        line = raw_line.strip()
        if not line:
            continue
        value = _strip_prefix(line, _ANSWER_PREFIXES)
        if value is not None:
            answer = value
            continue
        value = _strip_prefix(line, _CONFIDENCE_PREFIXES)
        if value is not None:
            confidence = value
            continue
        value = _strip_prefix(line, _EVIDENCE_PREFIXES)
        if value is not None:
            evidence = value
    return answer, confidence, evidence


def is_server_up(endpoint=None, timeout=3):
    """只探测 HTTP 层可达性，不消耗模型生成；用于验证脚本提前给出清楚的失败原因。"""
    endpoint = endpoint or DEFAULT_ENDPOINT
    base = endpoint.split('/v1/')[0]
    for path in ('/health', ''):
        try:
            urllib.request.urlopen(base + path, timeout=timeout)
            return True
        except urllib.error.HTTPError:
            # 服务在起，只是这个路径不是 200（比如根路径 404），算可达。
            return True
        except Exception:
            continue
    return False


def ask(image, question, endpoint=None, model=None, structured=True,
        temperature=0.0, max_tokens=256, timeout=DEFAULT_TIMEOUT,
        extra_system=None):
    """通用接口：一张图 + 一句自然语言问题 -> VLM 的开放式判断。

    不对任务类型做任何假设或硬编码规则——模型看到什么、怎么答，完全由
    ``question`` 的措辞决定。颜色识别、计数、姿态判断、手势、读数……都走
    这一个函数。``structured=True``（默认）时追加三段式格式要求并尝试解析，
    解析失败不报错，只是 answer/confidence/evidence 留空，raw_text 始终保留。

    返回 dict，字段：schema, question, raw_text, answer, confidence, evidence,
    latency_sec, usage, endpoint, model。
    端点不可达 / 响应格式异常时抛 ``VLMJudgeError``，不吞异常、不返回假结果。
    """
    endpoint = endpoint or DEFAULT_ENDPOINT
    model = model or DEFAULT_MODEL
    image_bytes, mime = _load_image_bytes(image)
    b64 = base64.b64encode(image_bytes).decode('ascii')
    prompt = question if not structured else (question.rstrip() + '\n\n' + _STRUCTURE_HINT)
    content = [
        {"type": "image_url", "image_url": {"url": "data:%s;base64,%s" % (mime, b64)}},
        {"type": "text", "text": prompt},
    ]
    messages = []
    if extra_system:
        messages.append({"role": "system", "content": extra_system})
    messages.append({"role": "user", "content": content})
    body = json.dumps({
        "model": model, "messages": messages,
        "temperature": temperature, "max_tokens": max_tokens,
    }).encode('utf-8')
    req = urllib.request.Request(
        endpoint, data=body, headers={"Content-Type": "application/json"})
    t0 = time.time()
    try:
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            payload = json.load(resp)
    except (urllib.error.URLError, OSError) as exc:
        raise VLMJudgeError('VLM 端点不可达 (%s): %s' % (endpoint, exc)) from exc
    except ValueError as exc:
        raise VLMJudgeError('VLM 响应不是合法 JSON: %s' % exc) from exc
    dt = time.time() - t0
    try:
        raw_text = payload["choices"][0]["message"]["content"]
    except (KeyError, IndexError, TypeError) as exc:
        raise VLMJudgeError('VLM 响应缺少 choices[0].message.content: %r' % payload) from exc
    usage = payload.get("usage", {})
    result = {
        "schema": SCHEMA, "question": question, "raw_text": raw_text,
        "answer": None, "confidence": None, "evidence": None,
        "latency_sec": round(dt, 2), "usage": usage,
        "endpoint": endpoint, "model": model,
    }
    if structured:
        answer, confidence, evidence = parse_structured(raw_text)
        result["answer"], result["confidence"], result["evidence"] = answer, confidence, evidence
    return result
