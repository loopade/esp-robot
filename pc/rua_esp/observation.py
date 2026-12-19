"""只读观测共享工具：``look(mode)`` 与点选式 ``locate(point | box)``。

同一份实现用于回放（ReplayFrameSource）和孪生（TwinFrameSource），字段口径见
GOOSE_ARCHITECTURE.md 第 5、6、8.1 节：

* ``look(mode)`` 绑定一帧证据帧：``mode="rgb"`` 不取整帧深度（近场契约），
  ``mode="rgbd"`` 取 RGB-D 供远场 F1 直接测量；
* ``locate(point | box)`` 返回目标观测记录：目标 ID、选择方式、证据帧、像素区域、
  标定版本、可选深度及有效比例、可选三维点及参考系、来源、时间、误差范围与拒绝原因；
* 只有**当帧深度**可产生三维点；没有当帧深度或定位失败时只回二维与原因，禁止填零点；
* 外参缺失/未验证时不发布车身点，只保留光学系点；
* 校准版本或内参不匹配时停止发布三维坐标；
* 实时观测按采集时刻起算过期（初始预算 300 ms，可配置），过期或显式失效时退出实时层。

坐标与像素约定：像素 ``[u, v] = [列, 行]``，原点左上；``box = [x_min, y_min, x_max, y_max]``
（列/行，闭区间）；相机光学系为 x 右、y 下、z 前，深度是沿光轴的 Z（米）。
"""
from __future__ import annotations

import hashlib
import json
import os
import time
from dataclasses import dataclass

import cv2
import numpy as np

from camera import TwinCamera

SCHEMA = 'esp_observation_v1'
LOOK_SCHEMA = 'esp_look_v1'
SESSION_SCHEMA = 'esp_observation_session_v1'

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_CALIBRATION = os.path.normpath(
    os.path.join(HERE, '..', 'calibration', 'astra_pro_plus_060F.json'))

# 实时观测过期预算初值（GOOSE_ARCHITECTURE.md 第 7、9 节建议值，可配置）。
DEFAULT_EXPIRE_BUDGET_S = 0.3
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
                    'K': k_depth, 'distortion': None, 'model': 'pinhole_no_distortion',
                    'note': 'pc/twin/mjcf.py:load_calibration uses depth intrinsics for '
                            'rendered RGB-D'},
                'astra_color': {
                    'K': k_color,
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
    captured_at: float | None = None
    received_at: float = 0.0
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
        self.extrinsics_status = self.extrinsics_status or 'missing'
        self.rgb_sha256 = hashlib.sha256(
            np.ascontiguousarray(self.rgb).tobytes()).hexdigest()

    @property
    def image_size(self):
        return [int(self.rgb.shape[0]), int(self.rgb.shape[1])]


class ReplayClock:
    """回放模拟时钟：只在显式推进时前进，保证同一录制重跑结果确定。"""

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
            captured_at=raw.get('captured_at'),
            capture_clock='host_wall_clock', camera=self.camera,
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
            captured_at=meta.get('captured_at'),
            capture_clock='session_clock', camera=meta.get('camera', 'astra'),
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
        key = (frame.calibration_id, frame.calibration_mode)
        if self._prev_calibration_key is not None and key != self._prev_calibration_key:
            self.invalidate_all('calibration_changed')
        self._prev_calibration_key = key
        self.frames[frame.frame_id] = frame
        self.latest_frame_id = frame.frame_id
        if len(self.frames) > 16:
            for old in list(self.frames)[:-16]:
                self.frames.pop(old, None)
        self.active_observations()
        return self._look_payload(frame, mode)

    def locate(self, *, point=None, box=None, text=None, target_id=None):
        now = float(self.clock())
        self.active_observations()
        if self.latest_frame_id is None:
            return self._no_frame_record(now, point, box, text, target_id)
        frame = self.last_frame
        self._obs_seq += 1
        obs_id = 'obs-%06d' % self._obs_seq
        age = max(0.0, now - frame.received_at)
        expires_at = frame.received_at + self.expire_budget_s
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
            'time': {'captured_at': frame.captured_at,
                     'received_at': _round(frame.received_at, 6),
                     'observed_at': _round(now, 6), 'age_s': _round(age, 4),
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
        if text is not None:
            record['selection'] = {'mode': 'text', 'text': str(text)}
            if record['target_id'] is None:
                record['target_id'] = 'target-%s-text' % frame.frame_id
            record['reject_reason'] = 'text_selection_unavailable'
            return self._finish_reject(record)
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

        # 帧过期：按采集时刻（到达单调时基）起算，过期帧不发布三维点。
        if age > self.expire_budget_s:
            record['reject_reason'] = 'stale_frame'
            self.invalidations.append({'observation_id': obs_id, 'target_id': record['target_id'],
                                       'frame_id': frame.frame_id, 'reason': 'stale_frame',
                                       'invalidated_at': _round(now, 6),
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

        stats, reason, pixel = self._analyze_depth(frame, roi)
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
            record['base_frame_withheld_reason'] = (
                'extrinsics_missing' if frame.T_base_from_optical is None
                else 'extrinsics_unverified')
        record['error_range_m'] = stats['depth_spread_m']
        record['error_range_basis'] = (
            'roi_depth_p95_minus_p05_not_validated_accuracy')
        record['status'] = 'located_3d'
        record['reject_reason'] = None
        return self._register_live(record, expires_at)

    # ---- 实时层与失效 ----
    def active_observations(self):
        now = float(self.clock())
        alive = []
        for obs_id in list(self.live):
            entry = self.live[obs_id]
            if now > entry['expires_at']:
                del self.live[obs_id]
                self.invalidations.append({
                    'observation_id': obs_id, 'target_id': entry['target_id'],
                    'frame_id': entry['frame_id'], 'reason': 'expired',
                    'invalidated_at': _round(now, 6),
                    'age_s': _round(now - entry['received_at'], 4)})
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
        self.invalidations.append({
            'observation_id': observation_id, 'target_id': entry['target_id'],
            'frame_id': entry['frame_id'], 'reason': reason,
            'invalidated_at': _round(now, 6),
            'age_s': _round(now - entry['received_at'], 4)})
        return True

    def invalidate_all(self, reason):
        for obs_id in list(self.live):
            self.invalidate(obs_id, reason)

    # ---- 内部 ----
    def _clock_name(self):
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
                       'camera': frame.camera, 'capture_clock': frame.capture_clock},
            'time': {'captured_at': frame.captured_at,
                     'received_at': _round(frame.received_at, 6),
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
                'time': {'observed_at': _round(now, 6), 'clock': self._clock_name()},
                'error_range_m': None, 'reject_reason': 'no_look_frame',
                'status': 'rejected', 'valid_until': None}

    def _finish_reject(self, record):
        record['status'] = 'rejected'
        return record

    def _register_live(self, record, expires_at):
        if record['status'] == 'located_3d' or record['status'] == '2d_only':
            self.live[record['observation_id']] = {
                'target_id': record['target_id'], 'frame_id': record['evidence_frames'][0],
                'status': record['status'], 'pixel_region': record['pixel_region'],
                'point_3d': record['point_3d'], 'reject_reason': record['reject_reason'],
                'received_at': self.last_frame.received_at, 'expires_at': expires_at}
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

    def _analyze_depth(self, frame, roi):
        x0, y0, x1, y1 = roi
        z = np.asarray(frame.depth_m[y0:y1 + 1, x0:x1 + 1], dtype=np.float64)
        valid = np.isfinite(z) & (z > 0)
        total = int(z.size)
        count = int(valid.sum())
        stats = {'available': True, 'units': 'm', 'depth_kind': 'axial_z',
                 'roi_pixels': total, 'valid_pixels': count,
                 'valid_ratio': _round(count / total, 4) if total else 0.0,
                 'source': 'current_frame_depth'}
        if count == 0:
            return stats, 'no_valid_depth_roi', None
        if count < MIN_VALID_PIXELS or count / total < MIN_VALID_RATIO:
            return stats, 'insufficient_valid_depth', None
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
        if frame.extrinsics_status not in ('verified', 'simulation_assumed'):
            return public, None
        public['usable'] = True
        return public, T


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
        'source': {'kind': frame.source_kind, 'session_id': frame.session_id,
                   'note': note},
        'frames': frames,
    }
    with open(os.path.join(out_dir, 'manifest.json'), 'w', encoding='utf-8') as handle:
        json.dump(manifest, handle, ensure_ascii=False, indent=2)
    return out_dir
