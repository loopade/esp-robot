"""调试探针：编译 MJCF、打印模型规模、渲染两个视角。

不是验收脚本，只用来肉眼确认几何/相机是否正确。产物落在 .build/。
"""
import os
import sys

import cv2
import mujoco
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from mjcf import SceneBuilder  # noqa: E402

builder = SceneBuilder()
xml = builder.build()
os.makedirs(os.path.join(HERE, '.build'), exist_ok=True)
model = mujoco.MjModel.from_xml_string(xml)
data = mujoco.MjData(model)
mujoco.mj_forward(model, data)
print('nbody=%d ngeom=%d njnt=%d nu=%d nq=%d' % (model.nbody, model.ngeom, model.njnt, model.nu, model.nq))
for name in ('joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_5_slave', 'joint_6', 'joint_1_slave'):
    jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
    print('  %-16s id=%d qposadr=%d' % (name, jid, model.jnt_qposadr[jid]))
cam_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, 'astra')
print('astra camera id', cam_id, 'fovy', model.cam_fovy[cam_id])
renderer = mujoco.Renderer(model, 960, 1280)
renderer.update_scene(data, camera='overview')
cv2.imwrite(os.path.join(HERE, '.build', 'overview.png'), cv2.cvtColor(renderer.render(), cv2.COLOR_RGB2BGR))
renderer.close()
renderer = mujoco.Renderer(model, 480, 640)
renderer.update_scene(data, camera='astra')
cv2.imwrite(os.path.join(HERE, '.build', 'astra.png'), cv2.cvtColor(renderer.render(), cv2.COLOR_RGB2BGR))
print('cam pos', data.cam_xpos[cam_id], '\nR=', np.round(data.cam_xmat[cam_id].reshape(3, 3), 3))
for note in builder.notes:
    print('NOTE', note)
