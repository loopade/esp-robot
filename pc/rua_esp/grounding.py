"""中文指物、候选区域、轻量跟踪与重投影（任务 G + P 共享核心）。

边界与口径（GOOSE_ARCHITECTURE.md 第 5.2、5.4、6、7、8.1 节）：

* **文本解析**是确定性的属性词表匹配（颜色：红/蓝；类别：方块类；方位：左/右），
  不依赖模型服务，孪生、回放与实机帧共用同一份实现。词表之外或本模块没有图像
  分割依据的类别（杯子、袜子等）一律返回 ``None``，由调用方拒绝为
  ``text_unparsed``，不猜。
* **候选区域**来自 RGB 颜色掩码的连通域，每条候选带像素区域、采样像素与来源
  方法。深度与三维点沿用 ``observation.py`` 的当帧深度聚簇口径，由调用方附加；
  没有当帧深度或标定不匹配时调用方只保留二维并记原因。
* **轻量跟踪**只看图像连续性：上一帧采样像素附近（门限 ``TRACK_GATE_PX``）的
  同色候选。新帧出现多个同类候选时判同类歧义，不擅自挑一个；候选超出关联门限
  时判丢失。每帧写入 history 时绑定证据帧号、该帧相机安装位姿
  ``T_base_from_optical`` 与标定版本，并计算该帧 base_link 三维点重投影回采样
  像素的残差（第 5.4 节重投影残差口径）。
* **重投影**：base_link 点 → 帧外参逆变换 → 光学系 → 按帧标定内参/畸变投影。

阈值是场景调色板下的初始试验值，不是物理极限；真实相机需按实测误差重新标定。
"""
from __future__ import annotations

import cv2
import numpy as np

SCHEMA = 'esp_grounding_v1'

MIN_REGION_PIXELS = 80
TRACK_GATE_PX = 24.0
COLOUR_RULES = {
    'red': 'r > g + 40 and r > b + 40 and r > 90',
    'blue': 'b > r + 25 and b > g + 10 and b > 70',
    # 2026-12-25 新增：pc/twin/scene_apartment.json 五件真实网格家具的识别色
    # （与各 furn_* 的 rgba*255 完全对应，仅用于本模块的确定性颜色区域候选，
    # 不代表材质真实颜色——家具本身已是 Objaverse 真实网格，这里的"橙/棕/绿/
    # 青/紫"只是给 locate(text=) 用的识别辅助色，和 red/blue 同样的定位）。
    'orange': 'r > g + 60 and r > b + 90 and r > 150',       # furn_bed (204,89,51)
    'brown': 'r > g + 15 and r > b + 30 and 40 < r < 150',    # furn_wardrobe (76,46,26)
    'green': 'g > r + 40 and g > b + 30 and g > 70',          # furn_sofa (38,115,64)
    'teal': 'b > r + 80 and g > r + 60 and b > 120',          # furn_coffee_table (26,140,153)
    'purple': 'r > g + 40 and b > g + 30 and r > 70 and b > 70',  # furn_bookshelf (115,38,102)
}
COLOUR_WORDS = {
    '红色': 'red', '红块': 'red', '红': 'red',
    '蓝色': 'blue', '蓝块': 'blue', '蓝': 'blue',
    '橙色': 'orange', '橙': 'orange',
    '棕色': 'brown', '棕': 'brown', '褐色': 'brown',
    '绿色': 'green', '绿': 'green',
    '青色': 'teal', '青': 'teal',
    '紫色': 'purple', '紫': 'purple',
}
# 地标文字 -> 识别色的映射（仅用于本次多房间探索；不是家具材质真值，只是复用
# locate(text=) 的确定性颜色词表机制去识别预设地标，来源见 scene_apartment.json
# 各 furn_* 的 rgba 字段）。
LANDMARK_COLOUR = {'furn_bed': 'orange', 'furn_wardrobe': 'brown', 'furn_sofa': 'green',
                   'furn_coffee_table': 'teal', 'furn_bookshelf': 'purple'}
CATEGORY_WORDS = {
    '方块': 'block', '立方体': 'block', '立方': 'block',
    '长方体': 'block', '立块': 'block', '盒子': 'block', '块': 'block',
}
UNSUPPORTED_CATEGORY_WORDS = ('杯子', '杯', '圆柱', '圆球', '球', '袜子', '衣服')
POSITION_WORDS = {'左': 'left', '右': 'right'}


def parse_text(text):
    """把中文指物短语解析为属性字典；无法确定颜色时返回 ``None``。

    支持：颜色词（红/蓝）+ 可选类别词（方块类）+ 可选方位词（左/右）。
    出现本模块不支持的类别词（杯子/袜子等）时明确返回 ``None``。
    """
    if text is None:
        return None
    value = str(text).strip()
    if not value:
        return None
    if any(word in value for word in UNSUPPORTED_CATEGORY_WORDS):
        return None
    colour = None
    for word in sorted(COLOUR_WORDS, key=len, reverse=True):
        if word in value:
            colour = COLOUR_WORDS[word]
            break
    category = None
    for word in sorted(CATEGORY_WORDS, key=len, reverse=True):
        if word in value:
            category = CATEGORY_WORDS[word]
            break
    position = None
    for word in POSITION_WORDS:
        if word in value:
            position = POSITION_WORDS[word]
            break
    if colour is None:
        return None
    return {'text': value, 'colour': colour, 'category': category,
            'position': position}


def colour_mask(rgb, colour):
    """按调色板规则取二值掩码；未知颜色抛 ValueError。"""
    arr = np.asarray(rgb)
    if arr.ndim != 3 or arr.shape[2] < 3:
        raise ValueError('RGB 必须为 [H, W, 3]')
    r = arr[:, :, 0].astype(np.int16)
    g = arr[:, :, 1].astype(np.int16)
    b = arr[:, :, 2].astype(np.int16)
    if colour == 'red':
        return (r > g + 40) & (r > b + 40) & (r > 90)
    if colour == 'blue':
        return (b > r + 25) & (b > g + 10) & (b > 70)
    if colour == 'orange':
        return (r > g + 60) & (r > b + 90) & (r > 150)
    if colour == 'brown':
        return (r > g + 15) & (r > b + 30) & (r > 40) & (r < 150)
    if colour == 'green':
        return (g > r + 40) & (g > b + 30) & (g > 70)
    if colour == 'teal':
        return (b > r + 80) & (g > r + 60) & (b > 120)
    if colour == 'purple':
        return (r > g + 40) & (b > g + 30) & (r > 70) & (b > 70)
    raise ValueError('未知颜色 %s' % colour)


def _bbox_rect_distance(uv, bbox):
    x0, y0, x1, y1 = bbox
    u, v = float(uv[0]), float(uv[1])
    dx = max(x0 - u, 0.0, u - x1)
    dy = max(y0 - v, 0.0, v - y1)
    return float(np.hypot(dx, dy))


def find_regions(rgb, colour, min_pixels=MIN_REGION_PIXELS):
    """按颜色掩码取显著连通域，返回按从左到右排序的候选区域列表。"""
    mask = colour_mask(rgb, colour).astype(np.uint8)
    count, labels, stats, centroids = cv2.connectedComponentsWithStats(mask, 8)
    regions = []
    for index in range(1, count):
        area = int(stats[index, cv2.CC_STAT_AREA])
        if area < int(min_pixels):
            continue
        x0 = int(stats[index, cv2.CC_STAT_LEFT])
        y0 = int(stats[index, cv2.CC_STAT_TOP])
        x1 = x0 + int(stats[index, cv2.CC_STAT_WIDTH]) - 1
        y1 = y0 + int(stats[index, cv2.CC_STAT_HEIGHT]) - 1
        cx, cy = float(centroids[index][0]), float(centroids[index][1])
        ys, xs = np.nonzero(labels[y0:y1 + 1, x0:x1 + 1] == index)
        xs = xs + x0
        ys = ys + y0
        # 采样像素取掩码内离质心最近的像素（保证落在目标上而不是包围盒背景）。
        nearest = int(np.argmin((xs - cx) ** 2 + (ys - cy) ** 2))
        regions.append({
            'bbox': [x0, y0, x1, y1],
            'pixel_count': area,
            'centroid': [round(cx, 3), round(cy, 3)],
            'sample_uv': [float(xs[nearest]), float(ys[nearest])],
        })
    regions.sort(key=lambda item: (item['bbox'][0], item['bbox'][1], -item['pixel_count']))
    return regions


def select_candidate(regions, position=None):
    """返回唯一候选的下标；未指定方位且有多个候选时返回 ``None``（同类歧义）。"""
    if not regions:
        return None
    if len(regions) == 1:
        return 0
    if position == 'left':
        return min(range(len(regions)),
                   key=lambda i: (regions[i]['centroid'][0], regions[i]['bbox'][0]))
    if position == 'right':
        return max(range(len(regions)),
                   key=lambda i: (regions[i]['centroid'][0], regions[i]['bbox'][0]))
    return None


def clarification(text, candidates):
    """多个同类候选时的追问载荷（供 ``ask`` 或人工澄清使用）。"""
    ordered = sorted(candidates, key=lambda item: item['sample_uv'][0])
    total = len(ordered)
    options = []
    for index, item in enumerate(ordered):
        if index == 0:
            relative = 'left'
        elif index == total - 1:
            relative = 'right'
        else:
            relative = 'middle'
        options.append({
            'candidate_id': item['candidate_id'],
            'relative_position': relative,
            'pixel_region': item['pixel_region'],
            'sample_uv': item['sample_uv'],
            'pixel_count': item.get('pixel_count'),
            'point_3d_status': item.get('status'),
        })
    return {
        'needed': True,
        'kind': 'clarify',
        'question': '找到 %d 个「%s」候选，请说明指哪一个（可用左/右方位或点选位置）。'
                    % (total, text),
        'options': options,
    }


def associate(regions, previous_uv, gate_px=TRACK_GATE_PX):
    """把新帧同类候选与上一采样像素关联。

    * 帧内出现多个同类候选 → ``ambiguous``（不擅自挑一个）；
    * 恰好一个且在关联门限内 → ``unique``；
    * 没有候选，或唯一候选离预测像素超出 ``gate_px`` → ``lost``。
    """
    if not regions:
        return {'status': 'lost', 'reason': 'no_same_class_region', 'matches': []}
    matches = [index for index, region in enumerate(regions)
               if _bbox_rect_distance(previous_uv, region['bbox']) <= float(gate_px)]
    if len(regions) > 1:
        return {'status': 'ambiguous', 'reason': 'multiple_same_class_candidates',
                'matches': matches}
    if len(matches) == 1:
        return {'status': 'unique', 'index': matches[0], 'matches': matches}
    return {'status': 'lost', 'reason': 'candidate_outside_gate', 'matches': []}


def reproject_point(point_base_xyz, T_base_from_optical, K, distortion=None):
    """base_link 三维点 → 帧的像素坐标 ``[u, v]``；点在相机后方或输入非法返回 ``None``。"""
    try:
        point = np.asarray(point_base_xyz, dtype=np.float64)
        T = np.asarray(T_base_from_optical, dtype=np.float64)
        K = np.asarray(K, dtype=np.float64)
    except (TypeError, ValueError):
        return None
    if point.shape != (3,) or not np.isfinite(point).all():
        return None
    if T.shape != (4, 4) or not np.isfinite(T).all():
        return None
    if K.shape != (3, 3) or not np.isfinite(K).all():
        return None
    optical = T[:3, :3].T @ (point - T[:3, 3])
    if optical[2] <= 1e-9:
        return None
    if distortion is None or not np.any(np.asarray(distortion, dtype=np.float64)):
        x = optical[0] / optical[2]
        y = optical[1] / optical[2]
        u = K[0, 0] * x + K[0, 1] * y + K[0, 2]
        v = K[1, 1] * y + K[1, 2]
    else:
        projected, _ = cv2.projectPoints(
            optical.reshape(1, 1, 3), np.zeros(3), np.zeros(3), K,
            np.asarray(distortion, dtype=np.float64))
        u, v = projected.reshape(2)
    return [float(u), float(v)]
