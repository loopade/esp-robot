"""臂 UDP 协议的编解码，与 arm/src/control.rs 的解析逐条对齐。

固件不是 JSON 解析器，而是**子串匹配 + 手写取数**：
  * 先看包里有 `"type":"enable"` / `"release"` / `"stop"`，命中就早返回；
  * 再看 `"type":"joint_goal"`，然后从字面量 `"position":[` 之后取到 `]`，
    按逗号切、逐个 parse，数量必须正好 6，值是**弧度**；
  * `speed_scale` 用 `"speed_scale":` 之后到 , } ] 的文本 parse。
所以客户端必须发紧凑 JSON（无空格），否则真机一个包都认不出来。这里的
decode 逐字复刻上述规则，孪生因此能证明「发给真机的字节 = 发给孪生的字节」。
"""
from __future__ import annotations

import math

JOINT_COUNT = 6


class Command:
    __slots__ = ('kind', 'positions_rad', 'speed_scale', 'min_deg', 'max_deg')

    def __init__(self, kind, positions_rad=None, speed_scale=None, min_deg=None, max_deg=None):
        self.kind = kind                    # enable / release / stop / goal / limits / startup_pose
        self.positions_rad = positions_rad
        self.speed_scale = speed_scale
        self.min_deg = min_deg
        self.max_deg = max_deg

    def __repr__(self):
        return 'Command(%s)' % self.kind


def _extract_array(text, marker):
    start = text.find(marker)
    if start < 0:
        return None
    rest = text[start + len(marker):]
    end = rest.find(']')
    if end < 0:
        return None
    values = []
    for token in rest[:end].split(','):
        try:
            values.append(float(token.strip()))
        except ValueError:
            pass                      # 固件同样用 filter_map 静默丢掉不可解析项
    if len(values) != JOINT_COUNT or any(not math.isfinite(v) for v in values):
        return None
    return values


def _extract_number(text, key):
    marker = '"%s":' % key
    start = text.find(marker)
    if start < 0:
        return None
    value = text[start + len(marker):]
    for stop in (',', '}', ']'):
        cut = value.find(stop)
        if cut >= 0:
            value = value[:cut]
    try:
        return float(value.strip())
    except ValueError:
        return None


def decode(packet):
    """返回 Command 或 None。None 表示固件也会忽略这个包。"""
    try:
        text = packet.decode('utf-8')
    except UnicodeDecodeError:
        return None                    # 固件 from_utf8 失败直接返回空事件
    if '"type":"enable"' in text:
        return Command('enable')
    if '"type":"release"' in text:
        return Command('release')
    if '"type":"stop"' in text:
        return Command('stop')
    if '"type":"set_startup_pose"' in text:
        values = _extract_array(text, '"position":[')
        return None if values is None else Command('startup_pose', positions_rad=values)
    if '"type":"set_joint_limits"' in text:
        minimum = _extract_array(text, '"min_deg":[')
        maximum = _extract_array(text, '"max_deg":[')
        if minimum is None or maximum is None:
            return None
        if any(lo >= hi for lo, hi in zip(minimum, maximum)):
            return None
        return Command('limits', min_deg=minimum, max_deg=maximum)
    if '"type":"joint_goal"' not in text:
        return None
    start = text.find('"position":[')
    if start < 0:
        return None
    rest = text[start + len('"position":['):]
    end = rest.find(']')
    if end < 0:
        return None
    values = []
    for token in rest[:end].split(','):
        try:
            values.append(float(token.strip()))
        except ValueError:
            pass
    if len(values) != JOINT_COUNT:
        return None
    return Command('goal', positions_rad=values, speed_scale=_extract_number(text, 'speed_scale'))


# ---- 客户端：与网页 / control_center 完全一致的紧凑写法 ----
def encode_goal(positions_rad, speed_scale=None):
    body = '{"type":"joint_goal","position":[%s]' % ','.join('%.6f' % v for v in positions_rad)
    if speed_scale is not None:
        body += ',"speed_scale":%.3f' % speed_scale
    return (body + '}').encode('utf-8')


def encode_simple(kind):
    if kind not in ('enable', 'stop', 'release'):
        raise ValueError('不支持的简单指令 %s' % kind)
    return ('{"type":"%s"}' % kind).encode('utf-8')
