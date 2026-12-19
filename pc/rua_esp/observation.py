"""只读观测共享工具：``look(mode)`` 与 ``locate(point | box | text)``。

同一份实现用于回放（ReplayFrameSource）和孪生（TwinFrameSource），字段口径见
GOOSE_ARCHITECTURE.md 第 5、6、8.1 节：

* ``look(mode)`` 绑定一帧证据帧：``mode="rgb"`` 不取整帧深度（近场契约），
  ``mode="rgbd"`` 取 RGB-D 供远场 F1 直接测量；
* ``locate(point | box)`` 返回目标观测记录：目标 ID、选择方式、证据帧、像素区域、
  标定版本、可选深度及有效比例、可选三维点及参考系、来源、时间、误差范围与拒绝原因；
* ``locate(text)``（任务 G）用确定性中文属性（见 grounding.py）在当帧彩色图里找
  同色候选区域，逐候选给出像素区域、来源与可选三维点（同当帧深度口径）；唯一
  候选才作为目标登记实时层，多个候选回 ``ambiguous_candidates`` 与追问载荷
  ``clarification``，没有候选回 ``no_grounding_match``，属性无法解析回
  ``text_unparsed``；
* 中文指物登记的目标由轻量跟踪在后续 ``look`` 帧更新像素：每帧绑定证据帧号、
  相机安装位姿与标定版本，并记录该帧三维点重投影回采样像素的残差；遮挡、同类
  歧义或跟踪丢失时撤下实时点（写入 ``invalidations``）并只保留二维与原因，需重新
  ``locate(text)`` 指认；
* 只有**当帧深度**可产生三维点；没有当帧深度或定位失败时只回二维与原因，禁止填零点；
* 外参缺失/未验证时不发布车身点，只保留光学系点；
* 校准版本或内参不匹配时停止发布三维坐标；
* 实时观测按采集时刻起算过期（初始预算 300 ms，可配置），过期或显式失效时退出实时层。

坐标与像素约定：像素 ``[u, v] = [列, 行]``，原点左上；``box = [x_min, y_min, x_max, y_max]``
（列/行，闭区间）；相机光学系为 x 右、y 下、z 前，深度是沿光轴的 Z（米）。
"""
from __future__ import annotations

import copy
import hashlib
import json
import math
import os
import time
from dataclasses import dataclass

import cv2
import numpy as np

import grounding
from camera import TwinCamera

SCHEMA = 'esp_observation_v1'
LOOK_SCHEMA = 'esp_look_v1'
SESSION_SCHEMA = 'esp_observation_session_v1'

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_CALIBRATION = os.path.normpath(
    os.path.join(HERE, '..', 'calibration', 'astra_pro_plus_060F.json'))

# 实时观测过期预算初值（GOOSE_ARCHITECTURE.md 第 7、9 节建议值，可配置）。
DEFAULT_EXPIRE_BUDGET_S = 0.3
# 采集时间与本地钟之间允许的小幅负偏差（同机调度抖动）；再负即判时基不符。
CLOCK_FUTURE_TOLERANCE_S = 0.05
# 点选邻域与深度聚类阈值：初始试验值，按实测误差与抓取容差再定，不是物理极限。
PATCH_RADIUS = 4
MIN_VALID_PIXELS = 8
MIN_VALID_RATIO = 0.5
CLUSTER_GAP_M = 0.03
CLUSTER_MIN_PIXELS = 16
CLUSTER_MIN_FRACTION = 0.05
MAX_DEPTH_SPREAD_M = 0.05


def _round(value, digits=5):
    if value is None:
        return None
    return round(float(value), digits)


def _round_list(values, digits=5):
    return [round(float(v), digits) for v in values]


def _matrix(value):
    return np.asarray(value, dtype=np.float64)


def _opencv_distortion(raw):
    """SDK 8 元组 [k1,k2,k3,k4,k5,k6,p1,p2] → OpenCV 参数（同 tools/astra/camera.py）。"""
    k1, k2, k3, k4, k5, k6, p1, p2 = raw
    if k4 == k5 == k6 == 0:
        return np.array([k1, k2, p1, p2, k3], dtype=np.float64)
    return np.array([k1, k2, p1, p2, k3, k4, k5, k6], dtype=np.float64)


def load_calibration_profiles(path=DEFAULT_CALIBRATION):
    """读官方标定文件，给出本工具接受的内参模式。

    * ``twin_render``：pc/twin/mjcf.py 用深度段内参渲染 RGB-D（理想针孔、无畸变）；
    * ``astra_color``：真机彩色流内参 + 出厂畸变（OpenCV 顺序）。
    帧声明自己的模式和内参，工具拿这里逐项比对，不匹配即拒绝三维坐标。
    """
    with open(path, 'r', encoding='utf-8') as handle:
        raw = json.load(handle)
    depth, color = raw['depth'], raw['color']
    k_depth = np.array([[depth['fx'], 0.0, depth['cx']],
                        [0.0, depth['fy'], depth['cy']],
                        [0.0, 0.0, 1.0]], dtype=np.float64)
    k_color = np.array([[color['fx'], 0.0, color['cx']],
                        [0.0, color['fy'], color['cy']],
                        [0.0, 0.0, 1.0]], dtype=np.float64)
    return {'calibration_id': raw['calibration_id'],
            'path': os.path.abspath(path),
            'profiles': {
                'twin_render': {
                    'K': k_depth, 'image_size': [int(depth['height']), int(depth['width'])],
                    'distortion': None, 'model': 'pinhole_no_distortion',
                    'note': 'pc/twin/mjcf.py:load_calibration uses depth intrinsics for '
                            'rendered RGB-D'},
                'astra_color': {
                    'K': k_color, 'image_size': [int(color['height']), int(color['width'])],
                    'distortion': _opencv_distortion(color['distortion']),
                    'model': 'radtan_opencv',
                    'note': 'factory colour intrinsics and distortion (OpenCV order)'},
            }}


@dataclass
class Frame:
    frame_id: str
    source_kind: str
    session_id: str
    rgb: np.ndarray
    depth_m: np.ndarray | None
    intrinsic_K: np.ndarray
    T_base_from_optical: np.ndarray | None
    calibration_id: str
    calibration_mode: str
    distortion: np.ndarray | None = None
    extrinsics_id: str | None = None
    extrinsics_status: str = 'missing'
    origin_kind: str | None = None
    captured_at: float | None = None
    received_at: float = 0.0
    capture_latency_s: float | None = None
    capture_clock: str = 'unknown'
    camera: str = 'astra'
    depth_rendered: bool = False
    depth_disabled_reason: str | None = None

    def __post_init__(self):
        self.rgb = np.array(self.rgb, dtype=np.uint8, copy=True)
        if self.rgb.ndim != 3 or self.rgb.shape[2] != 3:
            raise ValueError('RGB 必须为 [H, W, 3]')
        if self.depth_m is not None:
            self.depth_m = np.array(self.depth_m, dtype=np.float32, copy=True)
            if self.depth_m.shape != self.rgb.shape[:2]:
                raise ValueError('深度与 RGB 尺寸不一致')
        self.intrinsic_K = _matrix(self.intrinsic_K)
        if self.intrinsic_K.shape != (3, 3):
            raise ValueError('内参 K 必须为 3x3')
        if self.T_base_from_optical is not None:
            self.T_base_from_optical = _matrix(self.T_base_from_optical)
            if self.T_base_from_optical.shape != (4, 4):
                raise ValueError('T_base_from_optical 必须为 4x4')
        if self.distortion is not None:
            self.distortion = np.asarray(self.distortion, dtype=np.float64)
        if self.captured_at is not None:
            self.captured_at = float(self.captured_at)
            if not np.isfinite(self.captured_at):
                raise ValueError('captured_at 必须为有限数')
        # 原始数据来源（回放保留录制时的 twin/robot 身份）；默认取当前来源。
        self.origin_kind = self.origin_kind or self.source_kind
        self.extrinsics_status = self.extrinsics_status or 'missing'
        self.rgb_sha256 = hashlib.sha256(
            np.ascontiguousarray(self.rgb).tobytes()).hexdigest()

    @property
    def image_size(self):
        return [int(self.rgb.shape[0]), int(self.rgb.shape[1])]


class ReplayClock:
    """回放模拟时钟：只在显式推进时前进，保证同一录制重跑结果确定。"""
    clock_kind = 'replay_clock'

    def __init__(self, start=0.0):
        self._t = float(start)

    def __call__(self):
        return self._t

    def advance(self, seconds):
        self._t += float(seconds)
        return self._t


class TwinFrameSource:
    """孪生 HTTP 帧源：走 pc/twin/server.py 的 /capture，不读仿真真值。"""

    kind = 'twin'

    def __init__(self, base_url='http://127.0.0.1:8899', camera='astra', timeout=5.0):
        self.base_url = base_url.rstrip('/')
        self.camera = camera
        self._camera = TwinCamera(self.base_url, camera, timeout)
        self._seq = 0

    def capture(self, include_depth):
        raw = self._camera.capture(include_depth=include_depth)
        self._seq += 1
        if not include_depth and (raw.get('depth_rendered') or raw.get('depth_m') is not None):
            raise RuntimeError('近场请求关闭整帧深度，孪生仍渲染/返回了深度')
        if include_depth and raw.get('depth_m') is None:
            raise RuntimeError('远场请求深度，孪生没有返回 depth_m')
        return Frame(
            frame_id='twin-%06d' % self._seq,
            source_kind='twin',
            session_id='twin:%s:%s' % (self.base_url, self.camera),
            rgb=raw['rgb'], depth_m=raw['depth_m'],
            intrinsic_K=raw['intrinsic_K'],
            T_base_from_optical=raw.get('T_base_from_optical'),
            calibration_id=raw['calibration_id'], calibration_mode='twin_render',
            distortion=None,
            extrinsics_id='twin_scene_mount_assumed',
            extrinsics_status=('simulation_assumed'
                               if raw.get('T_base_from_optical') is not None else 'missing'),
            origin_kind='twin',
            captured_at=raw.get('captured_at'),
            capture_clock=raw.get('capture_clock', 'host_wall_clock'),
            camera=self.camera,
            depth_rendered=bool(raw.get('depth_rendered')),
            depth_disabled_reason=None if include_depth else 'near_field_rgb_only')


class ReplayFrameSource:
    """只读回放帧源：打开录制的观测会话目录，只读 manifest 与帧文件。"""

    kind = 'replay'

    def __init__(self, session_dir, depth_enabled=True, clock=None):
        self.session_dir = os.path.abspath(session_dir)
        manifest_path = os.path.join(self.session_dir, 'manifest.json')
        with open(manifest_path, 'r', encoding='utf-8') as handle:
            self.manifest = json.load(handle)
        if self.manifest.get('schema') != SESSION_SCHEMA:
            raise ValueError('回放会话 schema 不是 %s' % SESSION_SCHEMA)
        frames = self.manifest.get('frames') or []
        if not frames:
            raise ValueError('回放会话没有帧')
        self.frames = frames
        self.session_id = self.manifest.get('session_id') or os.path.basename(self.session_dir)
        self.depth_enabled = bool(depth_enabled)
        self.clock = clock or ReplayClock()
        self.index = 0

    def _path(self, rel):
        path = os.path.realpath(os.path.join(self.session_dir, rel))
        if os.path.commonpath([path, self.session_dir]) != self.session_dir:
            raise ValueError('回放路径越出会话目录: %s' % rel)
        return path

    def seek(self, index=None, frame_id=None):
        if frame_id is not None:
            for idx, meta in enumerate(self.frames):
                if meta.get('frame_id') == frame_id:
                    self.index = idx
                    return meta
            raise KeyError('回放会话没有帧 %s' % frame_id)
        idx = int(index or 0)
        if not 0 <= idx < len(self.frames):
            raise IndexError('回放帧号越界: %s' % idx)
        self.index = idx
        return self.frames[idx]

    def advance(self, count=1):
        self.index = min(len(self.frames) - 1, self.index + int(count))
        return self.frames[self.index]

    def capture(self, include_depth):
        if not 0 <= self.index < len(self.frames):
            raise IndexError('回放帧号越界')
        if include_depth and not self.depth_enabled:
            raise PermissionError('回放以近场纯 RGB 打开，不能读取整帧深度')
        meta = self.frames[self.index]
        with open(self._path(meta['rgb']), 'rb') as handle:
            data = handle.read()
        bgr = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_COLOR)
        if bgr is None:
            raise ValueError('回放 RGB 解码失败: %s' % meta['rgb'])
        rgb = np.ascontiguousarray(bgr[:, :, ::-1])
        # 证据校验：清单里的 rgb_sha256 必须与实际解码出的 RGB 一致，否则拒绝该帧
        # （不读深度、不发布三维点）。
        expected_sha = meta.get('rgb_sha256')
        actual_sha = hashlib.sha256(rgb.tobytes()).hexdigest()
        if expected_sha != actual_sha:
            raise ValueError('回放帧 %s 的 rgb_sha256 与清单不符（期望 %s，实际 %s）'
                             % (meta.get('frame_id') or self.index, expected_sha, actual_sha))
        depth = None
        reason = None
        if include_depth:
            if meta.get('depth'):
                with open(self._path(meta['depth']), 'rb') as handle:
                    depth = np.load(handle, allow_pickle=False).astype(np.float32, copy=False)
                if depth.shape != rgb.shape[:2]:
                    raise ValueError('回放深度与 RGB 尺寸不一致')
            else:
                reason = 'depth_not_recorded'
        elif not self.depth_enabled:
            reason = 'near_field_rgb_only'
        else:
            reason = 'rgb_only_look_mode'
        t = meta.get('T_base_from_optical')
        distortion = meta.get('distortion')
        # 回放用回放时钟：帧的采集时刻记在回放时基上，同一录制重放结果确定。
        captured_at = float(self.clock())
        source = self.manifest.get('source') or {}
        return Frame(
            frame_id=meta.get('frame_id') or 'frame-%06d' % (self.index + 1),
            source_kind='replay',
            session_id='replay:%s' % self.session_id,
            rgb=rgb, depth_m=depth,
            intrinsic_K=meta['intrinsic_K'],
            T_base_from_optical=None if t is None else np.asarray(t, dtype=np.float64),
            calibration_id=meta['calibration_id'],
            calibration_mode=meta.get('calibration_mode', 'unknown'),
            distortion=None if distortion is None else np.asarray(distortion, dtype=np.float64),
            extrinsics_id=meta.get('extrinsics_id'),
            extrinsics_status=meta.get('extrinsics_status', 'missing'),
            origin_kind=source.get('origin_kind') or source.get('kind'),
            captured_at=captured_at, capture_clock='replay_clock',
            camera=meta.get('camera', 'astra'),
            depth_rendered=bool(meta.get('depth_rendered', bool(meta.get('depth')))),
            depth_disabled_reason=reason)


class _Reject(Exception):
    def __init__(self, reason):
        super().__init__(reason)
        self.reason = reason


class ObservationUnit:
    """一次会话里的只读观测单元：绑定最新证据帧、校验标定、给出观测记录与失效语义。"""

    def __init__(self, source, calibration_path=DEFAULT_CALIBRATION,
                 expire_budget_s=DEFAULT_EXPIRE_BUDGET_S, clock=None):
        self.source = source
        self.calibration = load_calibration_profiles(calibration_path)
        self.expire_budget_s = float(expire_budget_s)
        self.clock = clock or getattr(source, 'clock', None) or time.monotonic
        self.frames = {}
        self.latest_frame_id = None
        self._obs_seq = 0
        self.live = {}
        self.invalidations = []
        self.tracker = None
        self._prev_calibration_key = None

    # ---- 公共入口 ----
    @property
    def last_frame(self):
        if self.latest_frame_id is None:
            raise RuntimeError('还没有调用 look')
        return self.frames[self.latest_frame_id]

    def look(self, mode='rgb'):
        if mode not in ('rgb', 'rgbd'):
            raise ValueError('look mode 只能是 rgb 或 rgbd')
        frame = self.source.capture(include_depth=(mode == 'rgbd'))
        frame.received_at = float(self.clock())
        frame.capture_latency_s = self._capture_latency(frame, frame.received_at)
        key = (frame.calibration_id, frame.calibration_mode)
        if self._prev_calibration_key is not None and key != self._prev_calibration_key:
            self.invalidate_all('calibration_changed')
        self._prev_calibration_key = key
        self.frames[frame.frame_id] = frame
        self.latest_frame_id = frame.frame_id
        if len(self.frames) > 16:
            for old in list(self.frames)[:-16]:
                self.frames.pop(old, None)
        # 实时层只服务当前证据帧：旧帧的三维点退到历史（失效记录），不再作为当前有效点。
        # 已指认目标先在新帧上做轻量跟踪（更新像素并改绑当前帧），再让其余旧帧项退场。
        self._advance_tracking(frame)
        self._supersede_live(frame.frame_id)
        self.active_observations()
        payload = self._look_payload(frame, mode)
        payload['tracking'] = self.tracking_summary()
        return payload

    def _capture_latency(self, frame, received_at):
        """采集→到达的延迟（秒）。采集时间必须来自帧本身，不能用计数器或到达时间代填。

        * 同机单调钟 / 回放时钟：到达时刻 - 采集时刻；
        * 墙钟采集时间戳（如 SDK epoch 时间）：仅在到达瞬间与墙钟比较一次，之后
          接收后的过期仍由控制端自身单调时钟推进（GOOSE_ARCHITECTURE.md 第 6 节）。
        """
        if frame.captured_at is None:
            return None
        if frame.capture_clock == 'host_wall_clock':
            if self._clock_name() != 'host_monotonic':
                return None
            return float(time.time() - frame.captured_at)
        return float(received_at - frame.captured_at)

    def locate(self, *, point=None, box=None, text=None, target_id=None):
        now = float(self.clock())
        self.active_observations()
        if self.latest_frame_id is None:
            return self._no_frame_record(now, point, box, text, target_id)
        frame = self.last_frame
        self._obs_seq += 1
        obs_id = 'obs-%06d' % self._obs_seq
        received_at = frame.received_at
        latency = frame.capture_latency_s
        post_receipt = max(0.0, now - received_at)
        if latency is None or not np.isfinite(latency):
            age = None
        else:
            age = max(0.0, float(latency)) + post_receipt
        expires_at = received_at + max(0.0, self.expire_budget_s - max(0.0, latency or 0.0))
        record = {
            'schema': SCHEMA, 'tool': 'locate', 'observation_id': obs_id,
            'target_id': target_id, 'selection': None,
            'evidence_frames': [frame.frame_id],
            'pixel_region': None, 'camera': frame.camera,
            'calibration_id': frame.calibration_id,
            'calibration': {'id': frame.calibration_id, 'mode': frame.calibration_mode,
                            'expected_id': self.calibration['calibration_id'],
                            'match': None, 'reason': None},
            'depth': None, 'point_3d': None, 'point_optical': None, 'point_base': None,
            'base_frame_withheld_reason': None,
            'extrinsics': {'id': frame.extrinsics_id, 'status': frame.extrinsics_status,
                           'usable': False},
            'source': {'kind': frame.source_kind, 'session_id': frame.session_id,
                       'camera': frame.camera, 'depth_source': None},
            'time': {'captured_at': _round(frame.captured_at, 6),
                     'received_at': _round(received_at, 6),
                     'observed_at': _round(now, 6),
                     'capture_latency_s': (_round(latency, 4)
                                           if latency is not None else None),
                     'post_receipt_s': _round(post_receipt, 4),
                     'age_s': _round(age, 4) if age is not None else None,
                     'capture_clock': frame.capture_clock,
                     'clock': self._clock_name()},
            'error_range_m': None, 'error_range_basis': None,
            'valid_until': _round(expires_at, 6),
            'status': 'rejected', 'reject_reason': None,
        }
        # 选择方式：当前只接受点选/框选；文本指名本轮无检测服务，明确拒绝。
        provided = sum(v is not None for v in (point, box, text))
        if provided == 0:
            record['reject_reason'] = 'missing_selection'
            return self._finish_reject(record)
        if provided > 1:
            record['reject_reason'] = 'multiple_selections'
            return self._finish_reject(record)
        # 文本指物：确定性属性解析 + 同色区域候选（任务 G），见 grounding.py。
        if text is not None:
            record['selection'] = {'mode': 'text', 'text': str(text)}
            return self._locate_text(frame, record, str(text), now, latency,
                                     post_receipt, age, expires_at, target_id)
        try:
            selection, roi = self._resolve_selection(frame, point, box)
        except _Reject as error:
            record['selection'] = ({'mode': 'point', 'point_uv': list(point)}
                                   if point is not None else
                                   {'mode': 'box', 'box_xyxy': list(box)})
            record['reject_reason'] = error.reason
            return self._finish_reject(record)
        record['selection'] = selection
        record['pixel_region'] = {'xyxy': list(roi),
                                  'coordinate_order': 'xyxy_u_col_v_row_inclusive'}
        if record['target_id'] is None:
            if selection['mode'] == 'point':
                record['target_id'] = 'target-%s-point-%d_%d' % (
                    frame.frame_id, selection['point_uv'][0], selection['point_uv'][1])
            else:
                x0, y0, x1, y1 = selection['box_xyxy']
                record['target_id'] = 'target-%s-box-%d_%d_%d_%d' % (
                    frame.frame_id, x0, y0, x1, y1)

        # 时效：采集时刻起算。先看采集→到达延迟，再看接收后本地钟经过的时间；
        # 时基缺失/未来时间戳都拒绝，不用到达时间顶替采集时间。
        if frame.captured_at is None:
            record['reject_reason'] = 'capture_time_missing'
            return self._finish_reject(record)
        if latency is None:
            record['reject_reason'] = 'capture_clock_incompatible'
            return self._finish_reject(record)
        if latency < -CLOCK_FUTURE_TOLERANCE_S:
            record['reject_reason'] = 'capture_time_in_future'
            return self._finish_reject(record)
        if age > self.expire_budget_s:
            record['reject_reason'] = 'stale_frame'
            self.invalidations.append({'observation_id': obs_id, 'target_id': record['target_id'],
                                       'frame_id': frame.frame_id, 'reason': 'stale_frame',
                                       'invalidated_at': _round(now, 6),
                                       'capture_latency_s': _round(latency, 4),
                                       'post_receipt_s': _round(post_receipt, 4),
                                       'age_s': _round(age, 4)})
            return self._finish_reject(record)

        # 校准版本/内参校验：不匹配就不发布受影响的三维坐标。
        cal = self._check_calibration(frame)
        record['calibration'].update(match=cal['ok'], reason=cal['reason'])
        if not cal['ok']:
            record['status'] = '2d_only'
            record['reject_reason'] = 'calibration_mismatch'
            return self._register_live(record, expires_at)

        # 没有当帧深度：只回二维与原因，depth/point_3d 为空（不填零点）。
        if frame.depth_m is None:
            record['status'] = '2d_only'
            record['reject_reason'] = frame.depth_disabled_reason or 'no_current_depth'
            return self._register_live(record, expires_at)

        anchor = selection['point_uv'] if selection['mode'] == 'point' else None
        stats, reason, pixel = self._analyze_depth(frame, roi, anchor)
        record['depth'] = stats
        record['source']['depth_source'] = 'current_frame_depth'
        if reason is not None:
            record['status'] = '2d_only'
            record['reject_reason'] = reason
            return self._register_live(record, expires_at)

        profile = self.calibration['profiles'][frame.calibration_mode]
        point_optical, p_optical = self._backproject(
            frame, profile, pixel, stats['depth_median_m'])
        record['point_optical'] = point_optical
        extrinsics_public, T_base_optical = self._validate_extrinsics(frame)
        record['extrinsics'] = extrinsics_public
        if T_base_optical is not None and extrinsics_public['usable']:
            p_base = T_base_optical[:3, :3] @ p_optical + T_base_optical[:3, 3]
            point_base = {
                'xyz': _round_list(p_base), 'frame': 'base_link',
                'source': 'current_frame_rgbd_direct',
                'method': 'axial_z_backprojection_and_base_transform',
                'pixel_uv': point_optical['pixel_uv'],
                'extrinsics_id': extrinsics_public['id'],
                'extrinsics_status': extrinsics_public['status'],
            }
            record['point_base'] = point_base
            record['point_3d'] = {k: v for k, v in point_base.items() if k != 'extrinsics_id'}
        else:
            record['point_base'] = None
            record['point_3d'] = {
                'xyz': point_optical['xyz'], 'frame': 'astra_optical',
                'source': 'current_frame_rgbd_direct',
                'method': 'axial_z_backprojection',
                'pixel_uv': point_optical['pixel_uv'],
            }
            if frame.T_base_from_optical is None:
                withheld = 'extrinsics_missing'
            elif extrinsics_public['status'] in ('invalid_matrix', 'invalid_rotation'):
                withheld = 'extrinsics_invalid'
            elif (frame.extrinsics_status == 'simulation_assumed'
                  and frame.origin_kind != 'twin'):
                withheld = 'extrinsics_simulation_assumed_not_allowed_for_source'
            else:
                withheld = 'extrinsics_unverified'
            record['base_frame_withheld_reason'] = withheld
        record['error_range_m'] = stats['depth_spread_m']
        record['error_range_basis'] = (
            'roi_depth_p95_minus_p05_not_validated_accuracy')
        record['status'] = 'located_3d'
        record['reject_reason'] = None
        return self._register_live(record, expires_at)

    # ---- 中文指物与轻量跟踪（任务 G + P） ----
    def _locate_text(self, frame, record, text, now, latency, post_receipt, age,
                     expires_at, target_id):
        """文本指物：候选区域 → 唯一目标或追问；唯一目标按当帧深度出可选三维点。"""
        parsed = grounding.parse_text(text)
        record['selection'] = {'mode': 'text', 'text': text, 'parsed': parsed}
        record['candidates'] = []
        record['clarification'] = None
        if parsed is None:
            record['reject_reason'] = 'text_unparsed'
            return self._finish_reject(record)
        regions = grounding.find_regions(frame.rgb, parsed['colour'])
        shells = [self._text_candidate_shell(frame, region, index, text, parsed)
                  for index, region in enumerate(regions, 1)]
        record['candidates'] = shells
        if not shells:
            record['reject_reason'] = 'no_grounding_match'
            return self._finish_reject(record)

        # 时效：与点选同口径，自采集时刻起算。
        stale_reason = None
        if frame.captured_at is None:
            stale_reason = 'capture_time_missing'
        elif latency is None:
            stale_reason = 'capture_clock_incompatible'
        elif latency < -CLOCK_FUTURE_TOLERANCE_S:
            stale_reason = 'capture_time_in_future'
        elif age > self.expire_budget_s:
            stale_reason = 'stale_frame'
            self.invalidations.append({
                'observation_id': record['observation_id'],
                'target_id': target_id, 'frame_id': frame.frame_id,
                'reason': 'stale_frame', 'invalidated_at': _round(now, 6),
                'capture_latency_s': _round(latency, 4),
                'post_receipt_s': _round(post_receipt, 4),
                'age_s': _round(age, 4)})
        cal = self._check_calibration(frame)
        record['calibration'].update(match=cal['ok'], reason=cal['reason'])
        chosen_index = grounding.select_candidate(regions, parsed.get('position'))
        if stale_reason is not None:
            for shell in shells:
                shell['status'] = 'rejected'
                shell['reject_reason'] = stale_reason
            if chosen_index is not None:
                record['pixel_region'] = shells[chosen_index]['pixel_region']
                if record['target_id'] is None:
                    record['target_id'] = 'target-%s-text-%s' % (
                        frame.frame_id, shells[chosen_index]['candidate_id'])
            record['reject_reason'] = stale_reason
            return self._finish_reject(record)

        candidates = []
        for shell, region in zip(shells, regions):
            geometry = self._geometry_for_region(
                frame, region['sample_uv'], cal['ok'])
            shell.update(geometry)
            candidates.append(shell)
        record['candidates'] = candidates
        if chosen_index is None:
            # 多个同类候选：不擅自挑一个，回追问载荷；不登记实时点。
            record['reject_reason'] = 'ambiguous_candidates'
            record['clarification'] = grounding.clarification(text, candidates)
            return self._finish_reject(record)

        chosen = candidates[chosen_index]
        chosen_region = regions[chosen_index]
        record['selection'] = {'mode': 'text', 'text': text, 'parsed': parsed,
                               'candidate_id': chosen['candidate_id']}
        record['pixel_region'] = chosen['pixel_region']
        if record['target_id'] is None:
            record['target_id'] = 'target-%s-text-%s' % (
                frame.frame_id, chosen['candidate_id'])
        for key in ('depth', 'point_optical', 'point_base', 'point_3d', 'extrinsics',
                    'base_frame_withheld_reason', 'error_range_m', 'error_range_basis',
                    'status', 'reject_reason'):
            record[key] = chosen[key]
        record['source']['depth_source'] = (
            'current_frame_depth' if chosen['depth'] is not None else None)
        if record['status'] in ('located_3d', '2d_only'):
            self._register_live(record, expires_at)
            self._seed_tracking(frame, record, parsed, chosen_region)
        return record

    def _text_candidate_shell(self, frame, region, index, text, parsed):
        return {
            'candidate_id': 'cand-%d' % index,
            'pixel_region': {'xyxy': list(region['bbox']),
                             'coordinate_order': 'xyxy_u_col_v_row_inclusive'},
            'sample_uv': [round(float(region['sample_uv'][0]), 3),
                          round(float(region['sample_uv'][1]), 3)],
            'pixel_count': int(region['pixel_count']),
            'source': {
                'method': 'colour_region_connected_component',
                'grounding': 'deterministic_chinese_attributes',
                'text': text, 'colour': parsed['colour'],
                'colour_rule': grounding.COLOUR_RULES[parsed['colour']],
                'category': parsed.get('category'),
                'pixel_source': 'current_frame_rgb',
                'min_region_pixels': grounding.MIN_REGION_PIXELS,
            },
            'evidence_frames': [frame.frame_id],
            'status': None, 'reject_reason': None,
            'depth': None, 'point_optical': None, 'point_base': None, 'point_3d': None,
            'base_frame_withheld_reason': None,
            'extrinsics': {'id': frame.extrinsics_id,
                           'status': frame.extrinsics_status, 'usable': False},
            'error_range_m': None, 'error_range_basis': None,
        }

    def _geometry_for_region(self, frame, sample_uv, cal_ok):
        """候选采样像素的局部深度测量与反投（与点选同一 PATCH 口径）。

        候选区域给出二维包围盒；三维点取采样像素周围 9×9 邻域的当帧深度簇
        （与点选 locate(point) 一致），只代表该采样像素处的可见表面，不把整块
        区域的深度离散度当测量误差。
        """
        out = {
            'depth': None, 'point_optical': None, 'point_base': None, 'point_3d': None,
            'extrinsics': {'id': frame.extrinsics_id,
                           'status': frame.extrinsics_status, 'usable': False},
            'base_frame_withheld_reason': None,
            'error_range_m': None, 'error_range_basis': None,
            'status': None, 'reject_reason': None,
        }
        if not cal_ok:
            out.update(status='2d_only', reject_reason='calibration_mismatch')
            return out
        if frame.depth_m is None:
            out.update(status='2d_only',
                       reject_reason=frame.depth_disabled_reason or 'no_current_depth')
            return out
        height, width = frame.rgb.shape[:2]
        u = int(round(float(sample_uv[0])))
        v = int(round(float(sample_uv[1])))
        roi = (max(0, u - PATCH_RADIUS), max(0, v - PATCH_RADIUS),
               min(width - 1, u + PATCH_RADIUS), min(height - 1, v + PATCH_RADIUS))
        stats, reason, pixel = self._analyze_depth(frame, roi, [u, v])
        out['depth'] = stats
        if reason is not None:
            out.update(status='2d_only', reject_reason=reason)
            return out
        profile = self.calibration['profiles'][frame.calibration_mode]
        point_optical, p_optical = self._backproject(
            frame, profile, pixel, stats['depth_median_m'])
        out['point_optical'] = point_optical
        extrinsics_public, T_base_optical = self._validate_extrinsics(frame)
        out['extrinsics'] = extrinsics_public
        if T_base_optical is not None and extrinsics_public['usable']:
            p_base = T_base_optical[:3, :3] @ p_optical + T_base_optical[:3, 3]
            point_base = {
                'xyz': _round_list(p_base), 'frame': 'base_link',
                'source': 'current_frame_rgbd_direct',
                'method': 'axial_z_backprojection_and_base_transform',
                'pixel_uv': point_optical['pixel_uv'],
                'extrinsics_id': extrinsics_public['id'],
                'extrinsics_status': extrinsics_public['status'],
            }
            out['point_base'] = point_base
            out['point_3d'] = {k: v for k, v in point_base.items()
                               if k != 'extrinsics_id'}
        else:
            out['point_base'] = None
            out['point_3d'] = {
                'xyz': point_optical['xyz'], 'frame': 'astra_optical',
                'source': 'current_frame_rgbd_direct',
                'method': 'axial_z_backprojection',
                'pixel_uv': point_optical['pixel_uv'],
            }
            if frame.T_base_from_optical is None:
                withheld = 'extrinsics_missing'
            elif extrinsics_public['status'] in ('invalid_matrix', 'invalid_rotation'):
                withheld = 'extrinsics_invalid'
            elif (frame.extrinsics_status == 'simulation_assumed'
                  and frame.origin_kind != 'twin'):
                withheld = 'extrinsics_simulation_assumed_not_allowed_for_source'
            else:
                withheld = 'extrinsics_unverified'
            out['base_frame_withheld_reason'] = withheld
        out['error_range_m'] = stats['depth_spread_m']
        out['error_range_basis'] = 'roi_depth_p95_minus_p05_not_validated_accuracy'
        out['status'] = 'located_3d'
        out['reject_reason'] = None
        return out

    def _tracking_entry(self, frame, observation_id, status, reject_reason,
                        pixel_region, sample_uv, pixel_count, point_3d,
                        point_base_xyz):
        pose = None
        if frame.T_base_from_optical is not None:
            pose = [[round(float(v), 6) for v in row]
                    for row in np.asarray(frame.T_base_from_optical)]
        reprojection = {'pixel_uv': None, 'residual_px': None,
                        'method': 'base_link_xyz_via_frame_extrinsics_and_K'}
        if point_base_xyz is not None and frame.T_base_from_optical is not None:
            cal = self._check_calibration(frame)
            profile = self.calibration['profiles'].get(frame.calibration_mode)
            if cal['ok'] and profile is not None:
                uv = grounding.reproject_point(
                    point_base_xyz, frame.T_base_from_optical,
                    profile['K'], profile['distortion'])
                if uv is not None:
                    reprojection['pixel_uv'] = [round(uv[0], 4), round(uv[1], 4)]
                    reprojection['residual_px'] = round(float(math.hypot(
                        uv[0] - sample_uv[0], uv[1] - sample_uv[1])), 6)
        return {
            'observation_id': observation_id,
            'frame_id': frame.frame_id,
            'captured_at': _round(frame.captured_at, 6),
            'status': status, 'reject_reason': reject_reason,
            'pixel_region': copy.deepcopy(pixel_region),
            'sample_uv': [round(float(sample_uv[0]), 3), round(float(sample_uv[1]), 3)],
            'pixel_count': int(pixel_count) if pixel_count is not None else None,
            'point_3d': copy.deepcopy(point_3d),
            'point_base_xyz': point_base_xyz,
            'reprojection': reprojection,
            'pose': {'frame': 'base_link', 'extrinsics_id': frame.extrinsics_id,
                     'extrinsics_status': frame.extrinsics_status,
                     'T_base_from_optical': pose},
            'calibration_id': frame.calibration_id,
            'calibration_mode': frame.calibration_mode,
            'camera': frame.camera,
            'depth_available': frame.depth_m is not None,
        }

    def _append_tracker_history(self, tracker, entry):
        tracker['history'].append(entry)
        if len(tracker['history']) > 64:
            del tracker['history'][:-64]

    def _seed_tracking(self, frame, record, parsed, region):
        previous = self.tracker
        if previous is not None and previous.get('last_obs_id'):
            if previous['last_obs_id'] != record['observation_id']:
                self.invalidate(previous['last_obs_id'], 'target_reidentified')
        point_base = record.get('point_base') or {}
        sampled = ((record.get('point_3d') or {}).get('pixel_uv')
                   or region['sample_uv'])
        entry = self._tracking_entry(
            frame, record['observation_id'], record['status'], record['reject_reason'],
            record['pixel_region'], sampled, region['pixel_count'],
            record['point_3d'], point_base.get('xyz'))
        depth = record.get('depth') or {}
        self.tracker = {
            'text': record['selection']['text'], 'parsed': parsed,
            'target_id': record['target_id'], 'status': 'tracked',
            'reject_reason': record['reject_reason'],
            'last_obs_id': record['observation_id'],
            'last_frame_id': frame.frame_id,
            'last_pixel_region': copy.deepcopy(record['pixel_region']),
            'last_sample_uv': [float(region['sample_uv'][0]),
                               float(region['sample_uv'][1])],
            'last_point_3d': copy.deepcopy(record['point_3d']),
            'last_depth_m': depth.get('depth_median_m'),
            'last_record': copy.deepcopy(record),
            'lost_reason': None, 'frames_tracked': 1, 'frames_lost': 0,
            'history': [entry],
        }

    def _advance_tracking(self, frame):
        """在新证据帧上推进已指认目标的轻量跟踪；无障碍时撤下实时点并保留二维与原因。"""
        tracker = self.tracker
        if tracker is None:
            return None
        if tracker['status'] != 'tracked':
            return self.tracking_summary()
        parsed = tracker['parsed']
        regions = grounding.find_regions(frame.rgb, parsed['colour'])
        assoc = grounding.associate(regions, tracker['last_sample_uv'])
        now = float(self.clock())
        latency = frame.capture_latency_s
        expires_at = frame.received_at + max(
            0.0, self.expire_budget_s - max(0.0, latency or 0.0))
        if assoc['status'] != 'unique':
            reason = self._tracking_lost_reason(frame, assoc, tracker)
            if tracker.get('last_obs_id'):
                self.invalidate(tracker['last_obs_id'], reason)
            entry = self._tracking_entry(
                frame, None, 'lost', reason, tracker['last_pixel_region'],
                tracker['last_sample_uv'], None, None, None)
            self._append_tracker_history(tracker, entry)
            tracker.update({
                'status': 'lost', 'lost_reason': reason, 'reject_reason': reason,
                'last_obs_id': None, 'last_frame_id': frame.frame_id,
                'last_point_3d': None,
                'last_record': {
                    'schema': SCHEMA, 'tool': 'grounding_tracking',
                    'observation_id': None, 'target_id': tracker['target_id'],
                    'selection': {'mode': 'text', 'text': tracker['text'],
                                  'parsed': parsed, 'tracked': True},
                    'evidence_frames': [frame.frame_id],
                    'pixel_region': copy.deepcopy(tracker['last_pixel_region']),
                    'calibration_id': frame.calibration_id,
                    'depth': None, 'point_3d': None, 'point_optical': None,
                    'point_base': None, 'base_frame_withheld_reason': None,
                    'extrinsics': {'id': frame.extrinsics_id,
                                   'status': frame.extrinsics_status, 'usable': False},
                    'source': {'kind': frame.source_kind,
                               'session_id': frame.session_id,
                               'camera': frame.camera, 'depth_source': None},
                    'time': {'captured_at': _round(frame.captured_at, 6),
                             'received_at': _round(frame.received_at, 6),
                             'observed_at': _round(now, 6),
                             'capture_latency_s': (_round(latency, 4)
                                                   if latency is not None else None),
                             'clock': self._clock_name()},
                    'error_range_m': None, 'error_range_basis': None,
                    'valid_until': None,
                    'status': '2d_only', 'reject_reason': reason,
                    'ambiguous': False, 'clarification': None, 'candidates': [],
                }})
            tracker['frames_lost'] = tracker.get('frames_lost', 0) + 1
            return self.tracking_summary()

        region = regions[assoc['index']]
        cal_ok = self._check_calibration(frame)['ok']
        geometry = self._geometry_for_region(frame, region['sample_uv'], cal_ok)
        self._obs_seq += 1
        obs_id = 'obs-%06d' % self._obs_seq
        cal = self._check_calibration(frame)
        age = (None if latency is None or not np.isfinite(latency)
               else max(0.0, float(latency)) + max(0.0, now - frame.received_at))
        record = {
            'schema': SCHEMA, 'tool': 'grounding_tracking', 'observation_id': obs_id,
            'target_id': tracker['target_id'],
            'selection': {'mode': 'text', 'text': tracker['text'],
                          'parsed': tracker['parsed'], 'tracked': True},
            'evidence_frames': [frame.frame_id],
            'pixel_region': {'xyxy': list(region['bbox']),
                             'coordinate_order': 'xyxy_u_col_v_row_inclusive'},
            'camera': frame.camera,
            'calibration_id': frame.calibration_id,
            'calibration': {'id': frame.calibration_id,
                            'mode': frame.calibration_mode,
                            'expected_id': self.calibration['calibration_id'],
                            'match': cal['ok'], 'reason': cal['reason']},
            'depth': geometry['depth'],
            'point_3d': geometry['point_3d'],
            'point_optical': geometry['point_optical'],
            'point_base': geometry['point_base'],
            'base_frame_withheld_reason': geometry['base_frame_withheld_reason'],
            'extrinsics': geometry['extrinsics'],
            'source': {'kind': frame.source_kind, 'session_id': frame.session_id,
                       'camera': frame.camera,
                       'depth_source': ('current_frame_depth'
                                        if geometry['depth'] is not None else None)},
            'time': {'captured_at': _round(frame.captured_at, 6),
                     'received_at': _round(frame.received_at, 6),
                     'observed_at': _round(now, 6),
                     'capture_latency_s': (_round(latency, 4)
                                           if latency is not None else None),
                     'post_receipt_s': _round(max(0.0, now - frame.received_at), 4),
                     'age_s': _round(age, 4) if age is not None else None,
                     'capture_clock': frame.capture_clock,
                     'clock': self._clock_name()},
            'error_range_m': geometry['error_range_m'],
            'error_range_basis': geometry['error_range_basis'],
            'valid_until': _round(expires_at, 6),
            'status': geometry['status'], 'reject_reason': geometry['reject_reason'],
            'ambiguous': False, 'clarification': None, 'candidates': [],
        }
        self._register_live(record, expires_at)
        if tracker.get('last_obs_id'):
            self.invalidate(tracker['last_obs_id'], 'tracked_frame_updated')
        point_base = record.get('point_base') or {}
        sampled = ((record.get('point_3d') or {}).get('pixel_uv')
                   or region['sample_uv'])
        entry = self._tracking_entry(
            frame, obs_id, record['status'], record['reject_reason'],
            record['pixel_region'], sampled, region['pixel_count'],
            record['point_3d'], point_base.get('xyz'))
        self._append_tracker_history(tracker, entry)
        depth = record.get('depth') or {}
        tracker.update({
            'last_obs_id': obs_id, 'last_frame_id': frame.frame_id,
            'last_pixel_region': copy.deepcopy(record['pixel_region']),
            'last_sample_uv': [float(region['sample_uv'][0]),
                               float(region['sample_uv'][1])],
            'last_point_3d': copy.deepcopy(record['point_3d']),
            'last_depth_m': depth.get('depth_median_m', tracker.get('last_depth_m')),
            'last_record': copy.deepcopy(record),
            'reject_reason': record['reject_reason'],
        })
        tracker['frames_tracked'] = tracker.get('frames_tracked', 0) + 1
        return self.tracking_summary()

    def _tracking_lost_reason(self, frame, assoc, tracker):
        if assoc['status'] == 'ambiguous':
            return 'tracking_ambiguous_same_class'
        uv = tracker['last_sample_uv']
        u, v = int(round(uv[0])), int(round(uv[1]))
        height, width = frame.rgb.shape[:2]
        if not (0 <= u < width and 0 <= v < height):
            return 'tracking_lost_out_of_view'
        previous_depth = tracker.get('last_depth_m')
        new_depth = None
        if frame.depth_m is not None:
            z = float(frame.depth_m[v, u])
            if np.isfinite(z) and z > 0:
                new_depth = z
        if (previous_depth is not None and new_depth is not None
                and new_depth < float(previous_depth) - 0.02):
            return 'tracking_lost_occluded'
        if assoc.get('reason') == 'candidate_outside_gate':
            return 'tracking_lost'
        return 'tracking_lost'

    def tracking_summary(self):
        """当前跟踪状态摘要（look 返回值与调用方共用）；无跟踪时返回 None。"""
        tracker = self.tracker
        if tracker is None:
            return None
        return {
            'schema': SCHEMA, 'active': tracker['status'] == 'tracked',
            'status': tracker['status'], 'text': tracker['text'],
            'parsed': tracker['parsed'], 'target_id': tracker['target_id'],
            'lost_reason': tracker['lost_reason'],
            'reject_reason': tracker['reject_reason'],
            'last_observation_id': tracker['last_obs_id'],
            'last_frame_id': tracker['last_frame_id'],
            'last_pixel_region': copy.deepcopy(tracker['last_pixel_region']),
            'last_sample_uv': [round(float(v), 3) for v in tracker['last_sample_uv']],
            'last_point_3d': copy.deepcopy(tracker['last_point_3d']),
            'frames_tracked': tracker['frames_tracked'],
            'frames_lost': tracker['frames_lost'],
        }

    def tracked_observation(self):
        """已指认目标的当前观测视图：跟踪丢失后为仅二维 + 原因的记录。"""
        if self.tracker is None:
            return None
        record = self.tracker.get('last_record')
        return None if record is None else copy.deepcopy(record)

    # ---- 实时层与失效 ----
    def active_observations(self):
        now = float(self.clock())
        alive = []
        for obs_id in list(self.live):
            entry = self.live[obs_id]
            if now > entry['expires_at']:
                del self.live[obs_id]
                self.invalidations.append(self._invalidation(
                    obs_id, entry, 'expired', now))
            else:
                item = {'observation_id': obs_id, 'target_id': entry['target_id'],
                        'frame_id': entry['frame_id'], 'status': entry['status'],
                        'pixel_region': entry['pixel_region'],
                        'point_3d': entry['point_3d'],
                        'reject_reason': entry['reject_reason'],
                        'expires_at': entry['expires_at'],
                        'remaining_s': _round(entry['expires_at'] - now, 4)}
                alive.append(item)
        return alive

    def invalidate(self, observation_id, reason):
        entry = self.live.pop(observation_id, None)
        if entry is None:
            return False
        now = float(self.clock())
        self.invalidations.append(self._invalidation(observation_id, entry, reason, now))
        return True

    def invalidate_all(self, reason):
        for obs_id in list(self.live):
            self.invalidate(obs_id, reason)

    def _supersede_live(self, current_frame_id):
        """新证据帧绑定后，旧帧的实时项退到失效/历史记录（保留原三维点供追溯）。"""
        now = float(self.clock())
        for obs_id in list(self.live):
            entry = self.live[obs_id]
            if entry['frame_id'] == current_frame_id:
                continue
            del self.live[obs_id]
            self.invalidations.append(self._invalidation(
                obs_id, entry, 'superseded_by_new_look', now))

    def _invalidation(self, observation_id, entry, reason, now):
        age = (max(0.0, entry['capture_latency_s'] or 0.0)
               + max(0.0, now - entry['received_at']))
        return {'observation_id': observation_id, 'target_id': entry['target_id'],
                'frame_id': entry['frame_id'], 'reason': reason,
                'invalidated_at': _round(now, 6),
                'capture_latency_s': _round(entry['capture_latency_s'], 4),
                'post_receipt_s': _round(max(0.0, now - entry['received_at']), 4),
                'age_s': _round(age, 4),
                'point_3d': entry.get('point_3d'),
                'pixel_region': entry.get('pixel_region'),
                'reject_reason': entry.get('reject_reason')}

    # ---- 内部 ----
    def _clock_name(self):
        kind = getattr(self.clock, 'clock_kind', None)
        if isinstance(kind, str) and kind:
            return kind
        if self.clock is time.monotonic:
            return 'host_monotonic'
        if isinstance(self.clock, ReplayClock):
            return 'replay_clock'
        return 'injected_clock'

    def _look_payload(self, frame, mode):
        cal = self._check_calibration(frame)
        depth_payload = None
        if frame.depth_m is not None:
            valid = np.isfinite(frame.depth_m) & (frame.depth_m > 0)
            depth_payload = {
                'available': True, 'units': 'm', 'rendered': frame.depth_rendered,
                'valid_ratio': _round(float(valid.mean()), 4),
            }
        return {
            'schema': LOOK_SCHEMA, 'tool': 'look', 'frame_id': frame.frame_id,
            'mode': mode, 'session_id': frame.session_id,
            'source': {'kind': frame.source_kind, 'session_id': frame.session_id,
                       'camera': frame.camera, 'capture_clock': frame.capture_clock,
                       'origin_kind': frame.origin_kind},
            'time': {'captured_at': (_round(frame.captured_at, 6)
                                     if frame.captured_at is not None else None),
                     'received_at': _round(frame.received_at, 6),
                     'capture_latency_s': (
                         _round(frame.capture_latency_s, 4)
                         if frame.capture_latency_s is not None else None),
                     'capture_clock': frame.capture_clock,
                     'clock': self._clock_name()},
            'image_size': frame.image_size, 'rgb_sha256': frame.rgb_sha256,
            'calibration': {'id': frame.calibration_id, 'mode': frame.calibration_mode,
                            'expected_id': self.calibration['calibration_id'],
                            'match': cal['ok'], 'reason': cal['reason']},
            'depth_enabled': mode == 'rgbd',
            'depth': depth_payload,
            'depth_status': (None if depth_payload is not None
                             else frame.depth_disabled_reason or 'no_current_depth'),
            'extrinsics': {'id': frame.extrinsics_id, 'status': frame.extrinsics_status},
            'coordinate_frames': {'base': 'base_link', 'optical': 'astra_optical'},
        }

    def _no_frame_record(self, now, point, box, text, target_id):
        selection = None
        if point is not None:
            selection = {'mode': 'point', 'point_uv': list(point)}
        elif box is not None:
            selection = {'mode': 'box', 'box_xyxy': list(box)}
        elif text is not None:
            selection = {'mode': 'text', 'text': str(text)}
        return {'schema': SCHEMA, 'tool': 'locate', 'observation_id': None,
                'target_id': target_id, 'selection': selection, 'evidence_frames': [],
                'pixel_region': None, 'calibration_id': None,
                'depth': None, 'point_3d': None, 'point_optical': None,
                'point_base': None, 'source': None,
                'time': {'captured_at': None, 'received_at': None,
                         'observed_at': _round(now, 6),
                         'capture_latency_s': None, 'post_receipt_s': None,
                         'age_s': None, 'capture_clock': None,
                         'clock': self._clock_name()},
                'error_range_m': None, 'reject_reason': 'no_look_frame',
                'status': 'rejected', 'valid_until': None}

    def _finish_reject(self, record):
        record['status'] = 'rejected'
        return record

    def _register_live(self, record, expires_at):
        if record['status'] == 'located_3d' or record['status'] == '2d_only':
            frame = self.last_frame
            self.live[record['observation_id']] = {
                'target_id': record['target_id'], 'frame_id': record['evidence_frames'][0],
                'status': record['status'], 'pixel_region': record['pixel_region'],
                'point_3d': record['point_3d'], 'reject_reason': record['reject_reason'],
                'capture_latency_s': frame.capture_latency_s,
                'received_at': frame.received_at, 'expires_at': expires_at}
        return record

    def _check_calibration(self, frame):
        expected = self.calibration
        if frame.calibration_id != expected['calibration_id']:
            return {'ok': False, 'reason': 'calibration_id_mismatch: frame=%s expected=%s'
                    % (frame.calibration_id, expected['calibration_id'])}
        profile = expected['profiles'].get(frame.calibration_mode)
        if profile is None:
            return {'ok': False, 'reason': 'calibration_mode_unknown: %s'
                    % frame.calibration_mode}
        size = [int(frame.rgb.shape[0]), int(frame.rgb.shape[1])]
        if list(profile.get('image_size') or []) != size:
            return {'ok': False, 'reason': 'calibration_image_size_mismatch: frame=%s expected=%s'
                    % (size, profile.get('image_size'))}
        if not np.allclose(frame.intrinsic_K, profile['K'], rtol=0.0, atol=1e-3):
            return {'ok': False, 'reason': 'calibration_intrinsics_mismatch'}
        if profile['distortion'] is None:
            if frame.distortion is not None and not np.allclose(frame.distortion, 0.0):
                return {'ok': False, 'reason': 'calibration_distortion_mismatch'}
        elif frame.distortion is None or not np.allclose(
                frame.distortion, profile['distortion'], rtol=1e-6, atol=1e-8):
            return {'ok': False, 'reason': 'calibration_distortion_mismatch'}
        return {'ok': True, 'reason': None}

    def _resolve_selection(self, frame, point, box):
        height, width = frame.rgb.shape[:2]
        if point is not None:
            try:
                values = np.asarray(point, dtype=np.float64)
            except (TypeError, ValueError):
                raise _Reject('invalid_point')
            if values.shape != (2,) or not np.isfinite(values).all():
                raise _Reject('invalid_point')
            u, v = int(round(float(values[0]))), int(round(float(values[1])))
            if not (0 <= u < width and 0 <= v < height):
                raise _Reject('point_out_of_frame')
            x0 = max(0, u - PATCH_RADIUS)
            x1 = min(width - 1, u + PATCH_RADIUS)
            y0 = max(0, v - PATCH_RADIUS)
            y1 = min(height - 1, v + PATCH_RADIUS)
            selection = {'mode': 'point', 'point_uv': [u, v]}
            return selection, (x0, y0, x1, y1)
        try:
            values = np.asarray(box, dtype=np.float64)
        except (TypeError, ValueError):
            raise _Reject('invalid_box')
        if values.shape != (4,) or not np.isfinite(values).all():
            raise _Reject('invalid_box')
        x0, y0, x1, y1 = [int(round(float(v))) for v in values]
        if x1 <= x0 or y1 <= y0:
            raise _Reject('invalid_box')
        cx0, cy0 = max(0, x0), max(0, y0)
        cx1, cy1 = min(width - 1, x1), min(height - 1, y1)
        if cx0 > cx1 or cy0 > cy1:
            raise _Reject('box_outside_frame')
        selection = {'mode': 'box', 'box_xyxy': [cx0, cy0, cx1, cy1],
                     'input_box_xyxy': [x0, y0, x1, y1]}
        return selection, (cx0, cy0, cx1, cy1)

    def _analyze_depth(self, frame, roi, anchor=None):
        """在 ROI 内按深度连续性聚类并取代表点。

        * 框选（anchor=None）：整框有效像素需占比足够；多个显著簇即歧义拒绝；
        * 点选（anchor=[u,v]）：先看点击像素自身是否有效（深度洞即拒绝，不拿邻域
          背景顶替）；取包含点击像素深度的连续簇作为目标，要求该簇至少
          MIN_VALID_PIXELS 个像素，不要求它是 ROI 里最大的簇（小前景可被定位）。
        """
        x0, y0, x1, y1 = roi
        z = np.asarray(frame.depth_m[y0:y1 + 1, x0:x1 + 1], dtype=np.float64)
        valid = np.isfinite(z) & (z > 0)
        total = int(z.size)
        count = int(valid.sum())
        stats = {'available': True, 'units': 'm', 'depth_kind': 'axial_z',
                 'selection_mode': 'point' if anchor is not None else 'box',
                 'roi_pixels': total, 'valid_pixels': count,
                 'valid_ratio': _round(count / total, 4) if total else 0.0,
                 'source': 'current_frame_depth'}
        if count == 0:
            return stats, 'no_valid_depth_roi', None
        rows, cols = np.nonzero(valid)
        values = z[rows, cols]
        order = np.argsort(values)
        values = values[order]
        rows = rows[order]
        cols = cols[order]
        splits = np.where(np.diff(values) > CLUSTER_GAP_M)[0] + 1
        segments = np.split(np.arange(len(values)), splits)
        clusters = []
        for idx in segments:
            clusters.append({'idx': idx, 'n': int(len(idx)),
                             'lo': float(values[idx[0]]), 'hi': float(values[idx[-1]])})
        clusters.sort(key=lambda item: -item['n'])
        significant = [c for c in clusters
                       if c['n'] >= max(CLUSTER_MIN_PIXELS,
                                        CLUSTER_MIN_FRACTION * count)]
        stats['clusters'] = len(clusters)
        stats['significant_clusters'] = len(significant)
        stats['largest_cluster_fraction'] = _round(clusters[0]['n'] / count, 4)
        stats['cluster_gap_m'] = CLUSTER_GAP_M
        if anchor is not None:
            au, av = int(anchor[0]) - x0, int(anchor[1]) - y0
            if not (0 <= au < z.shape[1] and 0 <= av < z.shape[0]) or not valid[av, au]:
                return stats, 'no_valid_depth_roi', None
            anchor_z = float(z[av, au])
            main = next(c for c in clusters if c['lo'] <= anchor_z <= c['hi'])
            stats['anchor_cluster_pixels'] = int(main['n'])
            if main['n'] < MIN_VALID_PIXELS:
                return stats, 'insufficient_valid_depth', None
        else:
            if count < MIN_VALID_PIXELS or count / total < MIN_VALID_RATIO:
                return stats, 'insufficient_valid_depth', None
            if len(significant) > 1:
                return stats, 'depth_clusters_ambiguous', None
            main = clusters[0]
        z_in = values[main['idx']]
        z_med = float(np.median(z_in))
        p05, p95 = float(np.percentile(z_in, 5)), float(np.percentile(z_in, 95))
        spread = p95 - p05
        stats.update({'foreground_pixels': int(main['n']),
                      'inlier_ratio': _round(main['n'] / count, 4),
                      'depth_median_m': _round(z_med, 5),
                      'depth_p05_m': _round(p05, 5), 'depth_p95_m': _round(p95, 5),
                      'depth_spread_m': _round(spread, 5)})
        if spread > MAX_DEPTH_SPREAD_M:
            return stats, 'depth_too_spread', None
        u_rep = x0 + float(np.mean(cols[main['idx']]))
        v_rep = y0 + float(np.mean(rows[main['idx']]))
        return stats, None, [u_rep, v_rep]

    def _backproject(self, frame, profile, pixel, z):
        u, v = float(pixel[0]), float(pixel[1])
        if profile['distortion'] is None:
            k = profile['K']
            xn = (u - k[0, 2]) / k[0, 0]
            yn = (v - k[1, 2]) / k[1, 1]
        else:
            normalized = cv2.undistortPoints(
                np.array([[[u, v]]], dtype=np.float64), profile['K'],
                profile['distortion']).reshape(2)
            xn, yn = float(normalized[0]), float(normalized[1])
        xyz = np.array([xn * z, yn * z, z], dtype=np.float64)
        public = {'xyz': _round_list(xyz), 'frame': 'astra_optical',
                  'source': 'current_frame_rgbd_direct',
                  'method': 'axial_z_backprojection',
                  'pixel_uv': [_round(u, 3), _round(v, 3)],
                  'depth_z_m': _round(z, 5),
                  'intrinsics_mode': frame.calibration_mode}
        return public, xyz

    def _validate_extrinsics(self, frame):
        T = frame.T_base_from_optical
        public = {'id': frame.extrinsics_id, 'status': frame.extrinsics_status,
                  'usable': False, 'T_base_from_optical': None}
        if T is None:
            return public, None
        public['T_base_from_optical'] = _round_list(T.ravel(), 6)
        if not np.isfinite(T).all() or not np.allclose(T[3], [0, 0, 0, 1], atol=1e-6):
            public['status'] = 'invalid_matrix'
            return public, None
        R = T[:3, :3]
        if (not np.allclose(R.T @ R, np.eye(3), atol=1e-3)
                or not abs(np.linalg.det(R) - 1.0) < 1e-3):
            public['status'] = 'invalid_rotation'
            return public, None
        if frame.extrinsics_status == 'verified':
            public['usable'] = True
            return public, T
        # simulation_assumed 只对已确认来源是孪生的数据成立；实机来源沿用即扣留车身点。
        if frame.extrinsics_status == 'simulation_assumed' and frame.origin_kind == 'twin':
            public['usable'] = True
            return public, T
        return public, None


def record_replay_session(unit, out_dir, count=1, mode='rgbd', session_id=None, note=''):
    """从观测单元录制只读会话：RGB PNG + float32 深度 npy + 内参/外参清单。"""
    out_dir = os.path.abspath(out_dir)
    if os.path.exists(out_dir) and os.listdir(out_dir):
        raise FileExistsError('录制目录必须为空或不存在: %s' % out_dir)
    os.makedirs(os.path.join(out_dir, 'frames'), exist_ok=True)
    frames = []
    for index in range(int(count)):
        unit.look(mode)
        frame = unit.last_frame
        stem = 'frame-%03d' % index
        rgb_rel = 'frames/%s.png' % stem
        ok, buffer = cv2.imencode('.png', frame.rgb[:, :, ::-1])
        if not ok:
            raise RuntimeError('RGB PNG 编码失败')
        with open(os.path.join(out_dir, rgb_rel), 'wb') as handle:
            handle.write(buffer.tobytes())
        depth_rel = None
        if frame.depth_m is not None:
            depth_rel = 'frames/%s.npy' % stem
            with open(os.path.join(out_dir, depth_rel), 'wb') as handle:
                np.save(handle, frame.depth_m.astype(np.float32, copy=False))
        frames.append({
            'frame_id': frame.frame_id,
            'rgb': rgb_rel, 'depth': depth_rel,
            'captured_at': frame.captured_at,
            'capture_clock': frame.capture_clock,
            'intrinsic_K': frame.intrinsic_K.tolist(),
            'T_base_from_optical': (None if frame.T_base_from_optical is None
                                    else frame.T_base_from_optical.tolist()),
            'extrinsics_id': frame.extrinsics_id,
            'extrinsics_status': frame.extrinsics_status,
            'calibration_id': frame.calibration_id,
            'calibration_mode': frame.calibration_mode,
            'distortion': (None if frame.distortion is None
                           else frame.distortion.tolist()),
            'camera': frame.camera,
            'depth_rendered': bool(frame.depth_rendered),
            'depth_units': 'm' if frame.depth_m is not None else None,
            'rgb_sha256': frame.rgb_sha256,
        })
    manifest = {
        'schema': SESSION_SCHEMA,
        'session_id': session_id or os.path.basename(out_dir),
        'recorded_at': time.time(),
        'source': {'kind': frame.source_kind, 'origin_kind': frame.origin_kind,
                   'session_id': frame.session_id, 'note': note},
        'frames': frames,
    }
    with open(os.path.join(out_dir, 'manifest.json'), 'w', encoding='utf-8') as handle:
        json.dump(manifest, handle, ensure_ascii=False, indent=2)
    return out_dir
