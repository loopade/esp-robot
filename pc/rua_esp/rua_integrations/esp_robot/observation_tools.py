"""只读观测工具（``look`` / 点选式 ``locate``）的框架适配。

语义、字段与拒绝判据都在 ``pc/rua_esp/observation.py``，这里只把框架的环境快照
（``episode.env.capture``）转成观测帧并返回工具结果。回放与孪生共用同一份
``ObservationUnit``：回放用 ``ReplayFrameSource``（见 observation.py 与
verify_observation.py），孪生经由本适配层或 ``TwinFrameSource`` 接入。
"""
from __future__ import annotations

import time

import cv2
import numpy as np

from uni_robot_agent.execution.scheduler import ToolExecutionPolicy
from uni_robot_agent.services.environment.contracts import CaptureRequest, RequestRejected
from uni_robot_agent.tools.scene.perception import _frame_and_image
from uni_robot_agent.tools.toolkit import (
    ImageAttachment, ToolOutput, ToolProvider, ToolSpec, bind_tools, schema,
)

import observation as core

NAMES = ('look', 'locate')


def tool_policies():
    return {name: ToolExecutionPolicy(resource_key='perception', concurrency='parallel')
            for name in NAMES}


def tool_specs():
    return [
        ToolSpec(
            'look',
            'Capture the current robot camera view and bind it as an evidence frame. '
            'mode="rgb" captures RGB only and does NOT acquire whole-frame depth (near-field contract); '
            'mode="rgbd" acquires aligned depth for far-field direct RGB-D measurement. '
            'Returns frame_id, source, time, calibration diagnostic, depth availability and the image. '
            'Pass the returned point/box selection to locate on this same frame.',
            schema({'mode': {'type': 'string', 'enum': ['rgb', 'rgbd'], 'default': 'rgb'}}, ())),
        ToolSpec(
            'locate',
            'Locate a target on the latest look() evidence frame by point click or box. '
            'point=[u,v] and box=[x_min,y_min,x_max,y_max] in pixels ([u,v]=[column,row], origin top-left). '
            'Returns one observation record: target_id, selection, evidence_frames, pixel_region, '
            'calibration id/mode, optional depth with valid_ratio, optional 3D point with frame '
            '(base_link only when extrinsics are usable; otherwise astra_optical and a withheld reason), '
            'source, time, error_range_m and reject_reason. '
            'Without current-frame depth or with calibration mismatch only the 2D region is returned; '
            'a 3D point is never zero-filled. Text selection is unavailable in this read-only phase.',
            schema({'point': {'type': 'array', 'minItems': 2, 'maxItems': 2,
                              'items': {'type': 'number'}},
                    'box': {'type': 'array', 'minItems': 4, 'maxItems': 4,
                            'items': {'type': 'number'}},
                    'text': {'type': 'string'},
                    'target_id': {'type': 'string', 'minLength': 1}}, ())),
    ]


class _SnapshotFrameSource:
    """把框架环境服务的单次 capture 快照转成 core.Frame（不读仿真真值）。

    深度可用性由环境声明的相机能力决定（``CameraDescription.has_depth``，对应
    EspBackend 的 depth_enabled / serve.py --no-depth）。框架的 CaptureRequest
    没有按次开关深度的字段，所以：
      * 相机无深度（--no-depth）时 ``look(rgb)`` 才从源头关深度；请求 rgbd 在
        发起采集前明确拒绝；
      * 相机带深度（默认服务）时单次无法在源头关深度，``look(rgb)`` 在采集前
        明确拒绝，不先取回深度再丢弃。
    采集完成后还会核对快照实际内容与请求一致（请求 rgb 却带深度、请求 rgbd
    却无深度都拒收）。
    """

    def __init__(self, episode):
        self.episode = episode
        cameras = [camera for camera in episode.description.environment.cameras
                   if camera.has_calibration]
        if not cameras:
            raise RequestRejected('没有带标定的相机，无法建立观测帧')
        self.camera = cameras[0].name
        self.has_depth = bool(getattr(cameras[0], 'has_depth', False))
        self._seq = 0

    def capture(self, include_depth):
        if include_depth and not self.has_depth:
            raise RequestRejected('当前环境服务未启用深度（--no-depth / 相机未声明深度），'
                                  'rgbd 模式不可用；已在采集前拒绝')
        if not include_depth and self.has_depth:
            raise RequestRejected('当前环境服务按整帧 RGB-D 采集，单次调用无法在源头关闭深度；'
                                  '近场纯 RGB 请以 --no-depth 启动环境服务；已在采集前拒绝')
        manifest = self.episode.env.capture(CaptureRequest(cameras=[self.camera]))
        snapshot = manifest['cameras'][self.camera]
        if not include_depth and snapshot.get('depth_m') is not None:
            raise RequestRejected('请求纯 RGB 但快照仍含深度，拒绝作为近场帧')
        if include_depth and snapshot.get('depth_m') is None:
            raise RequestRejected('请求 RGB-D 但快照没有深度，拒绝发布三维点')
        frame, _ = _frame_and_image(self.episode.env, manifest, self.camera,
                                    mirror=self.episode.artifact_mirror,
                                    load_depth=include_depth)
        cal = frame.calibration or {}
        metadata = self.episode.description.environment.metadata
        calibration_mode = cal.get('mode', metadata.get('calibration_mode', 'twin_render'))
        source_kind = cal.get('source_kind') or (
            'twin' if calibration_mode == 'twin_render' else 'robot')
        T_base = cal.get('T_base_from_optical')
        if T_base is not None:
            T_base = np.asarray(T_base, dtype=np.float64)
        captured_at = manifest.get('captured_at')
        if captured_at is not None:
            captured_at = float(captured_at)
        self._seq += 1
        extrinsics_status = cal.get(
            'extrinsics_status', 'simulation_assumed' if source_kind == 'twin' else 'missing')
        return core.Frame(
            frame_id=str(manifest.get('snapshot_id') or 'snapshot-%06d' % self._seq),
            source_kind=source_kind, session_id=str(
                manifest.get('episode_id', getattr(self.episode, 'episode_id', ''))),
            rgb=frame.rgb, depth_m=frame.depth_m, intrinsic_K=frame.intrinsic_K,
            T_base_from_optical=T_base, calibration_id=str(cal.get('id', '')),
            calibration_mode=calibration_mode, distortion=None,
            extrinsics_id=cal.get('extrinsics_id'),
            extrinsics_status=extrinsics_status,
            origin_kind=source_kind,
            captured_at=captured_at,
            capture_clock=cal.get('capture_clock') or metadata.get('capture_clock')
            or 'host_wall_clock',
            camera=self.camera,
            depth_rendered=bool(snapshot.get('depth_m')),
            depth_disabled_reason=None if include_depth else 'near_field_rgb_only')


class ObservationTools(ToolProvider):
    provider_id = 'observation'

    def __init__(self, episode):
        self.episode = episode
        self.unit = core.ObservationUnit(_SnapshotFrameSource(episode))

    def get_tools(self):
        return bind_tools(tool_specs(), provider_id=self.provider_id,
                          handlers={'look': self.look, 'locate': self.locate},
                          invoke=self.episode.invoke)

    def _png(self, rgb, record=None):
        image = rgb[:, :, ::-1].copy()
        if record is not None and record.get('pixel_region'):
            x0, y0, x1, y1 = record['pixel_region']['xyxy']
            cv2.rectangle(image, (int(x0), int(y0)), (int(x1), int(y1)), (0, 255, 255), 1)
            if record.get('point_3d'):
                u, v = record['point_3d'].get('pixel_uv', [x0, y0])
                cv2.drawMarker(image, (int(round(u)), int(round(v))), (0, 0, 255),
                               cv2.MARKER_CROSS, 9, 1)
        ok, buffer = cv2.imencode('.png', image)
        if not ok:
            raise RequestRejected('观测图像编码失败')
        return buffer.tobytes()

    def look(self, mode='rgb'):
        self.episode.require_active()
        try:
            payload = self.unit.look(mode)
        except RequestRejected:
            raise
        except (ValueError, RuntimeError, PermissionError) as error:
            raise RequestRejected(str(error))
        data = self._png(self.unit.last_frame.rgb)
        return ToolOutput(extra={'frame': payload},
                          images=[ImageAttachment(data, mime_type='image/png', name='look')])

    def locate(self, point=None, box=None, text=None, target_id=None):
        self.episode.require_active()
        record = self.unit.locate(point=point, box=box, text=text, target_id=target_id)
        images = []
        if self.unit.latest_frame_id is not None:
            data = self._png(self.unit.last_frame.rgb, record)
            images.append(ImageAttachment(data, mime_type='image/png', name='locate_overlay'))
        return ToolOutput(extra={'observation': record, 'active_observations':
                                 self.unit.active_observations()},
                          images=images)
