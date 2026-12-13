"""相机源：孪生的 HTTP RGB-D，和真机的 Astra 走同一个返回结构。

真机侧接到 tools/astra/camera.py（同一台设备、同一份标定）；孪生侧接
pc/twin 的 /capture。两者的 K/T 都由各自来源给出，上层代码不需要分支。
"""
from __future__ import annotations

import io
import urllib.parse
import urllib.request

import numpy as np


class TwinCamera:
    def __init__(self, base_url='http://127.0.0.1:8899', camera='fixture', timeout=5.0):
        self.base_url = base_url.rstrip('/')
        self.camera = camera
        self.timeout = timeout

    def capture(self):
        # 相机名必须进 URL：孪生服务端在缺参数时回退到机器自带的 astra，
        # 不传就等于静默换了一台相机。
        query = urllib.parse.urlencode({'camera': self.camera})
        with urllib.request.urlopen('%s/capture?%s' % (self.base_url, query),
                                    timeout=self.timeout) as reply:
            payload = reply.read()
        with np.load(io.BytesIO(payload)) as data:
            if str(data['camera']) != self.camera:
                raise RuntimeError('孪生返回的相机是 %s，请求的是 %s'
                                   % (str(data['camera']), self.camera))
            return dict(rgb=data['rgb'], depth_m=data['depth_m'], intrinsic_K=data['K'],
                        T_world_from_optical=data['T_world_from_optical'],
                        calibration_id=str(data['calibration_id']))

    def state(self):
        import json
        with urllib.request.urlopen('%s/state' % self.base_url, timeout=self.timeout) as reply:
            return json.loads(reply.read().decode('utf-8'))
