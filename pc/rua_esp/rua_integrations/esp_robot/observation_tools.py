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
    """把框架环境服务的单次 capture 快照转成 core.Frame（不读仿真真值）。"""

    kind = 'twin'

    def __init__(self, episode):
        self.episode = episode
        cameras = [camera for camera in episode.description.environment.cameras
                   if camera.has_calibration]
        if not cameras:
            raise RequestRejected('没有带标定的相机，无法建立观测帧')
        self.camera = cameras[0].name
        self._seq = 0

    def capture(self, include_depth):
        manifest = self.episode.env.capture(CaptureRequest(cameras=[self.camera]))
        snapshot = manifest['cameras'][self.camera]
        frame, _ = _frame_and_image(self.episode.env, manifest, self.camera,
                                    mirror=self.episode.artifact_mirror,
                                    load_depth=include_depth)
        cal = frame.calibration or {}
        metadata = self.episode.description.environment.metadata
        calibration_mode = cal.get('mode', metadata.get('calibration_mode', 'twin_render'))
        T_base = cal.get('T_base_from_optical')
        if T_base is not None:
            T_base = np.asarray(T_base, dtype=np.float64)
        self._seq += 1
        extrinsics_status = cal.get('extrinsics_status', 'simulation_assumed')
        return core.Frame(
            frame_id=str(manifest.get('snapshot_id') or 'snapshot-%06d' % self._seq),
            source_kind='twin' if calibration_mode == 'twin_render' else 'robot',
            session_id=str(manifest.get('episode_id', getattr(self.episode, 'episode_id', ''))),
            rgb=frame.rgb, depth_m=frame.depth_m, intrinsic_K=frame.intrinsic_K,
            T_base_from_optical=T_base, calibration_id=str(cal.get('id', '')),
            calibration_mode=calibration_mode, distortion=None,
            extrinsics_id=cal.get('extrinsics_id'),
            extrinsics_status=extrinsics_status,
            captured_at=None, capture_clock='environment_snapshot',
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
