"""G0 离线反证。实拍对照和目标遮挡仅用于评测，不能认证外参或抓取。"""
import hashlib
import json
from pathlib import Path
import sys

import cv2
import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
TWIN = HERE.parent / 'twin'
sys.path.insert(0, str(TWIN))
from twin import Twin  # noqa: E402

REFERENCE = HERE.parent / 'calibration' / 'fpv_reference.json'
PHOTOS = HERE.parents[1] / '.workbuddy' / 'archive' / 'fpv_reference'
OUTPUT = HERE / 'runs' / 'fpv'
TAGS = ('j1_-09', 'j1_+00', 'j1_+09', 'ex_00', 'ex_01')


def digest(data):
    return hashlib.sha256(data).hexdigest()


def save(path, rgb):
    if not cv2.imwrite(str(path), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)):
        raise OSError(path)


def visible_bodies(twin, renderer, option):
    renderer.update_scene(twin.data, camera='astra', scene_option=option)
    ids, types = renderer.render().transpose(2, 0, 1)
    geom = types == mujoco.mjtObj.mjOBJ_GEOM
    bodies = np.full_like(ids, -1)
    bodies[geom] = twin.model.geom_bodyid[ids[geom]]
    return bodies


def target_check(twin, renderer):
    # 仅在评分画面单独渲染目标，保持同一相机和物体位姿。
    model = twin.model
    block = model.body('block').id
    seen = visible_bodies(twin, renderer, twin._option) == block
    only = mujoco.MjvOption()
    only.geomgroup[:] = 0
    only.geomgroup[5] = 1
    groups = model.geom_group.copy()
    try:
        model.geom_group[:] = (model.geom_bodyid == block) * 5
        full = visible_bodies(twin, renderer, only) == block
    finally:
        model.geom_group[:] = groups
    x, y, w, h = cv2.boundingRect(full.astype('uint8'))
    center = (y + h // 2, x + w // 2)
    return dict(visible_px=int(seen.sum()), isolated_px=int(full.sum()),
                center_visible=bool(full[center] and seen[center]))


def compare(twin, renderer, frames, output, photos):
    jaws = [twin.model.body(name).id for name in twin.scene['collision']['jaw_links']]
    if len(set(jaws)) != 2 or len(jaws) != 2:
        raise ValueError('双颚模型缺失')
    results, missing, centers, real = {}, [], {}, {}
    for f in frames:
        tips = np.asarray(f['tips_px'], dtype=float)
        if tips.shape != (2, 2):
            raise ValueError('参考帧缺颚尖坐标：%s' % f['tag'])
        real[f['tag']] = tips
    for f in frames:
        tag = f['tag']
        twin.plant.mirror_to(f['q_deg'])
        twin.advance(0)
        rgb = twin.capture(include_depth=False)['rgb']
        bodies = visible_bodies(twin, renderer, twin._option)
        counts = [int((bodies == jaw).sum()) for jaw in jaws]
        if all(counts):
            y, x = np.where(np.isin(bodies, jaws))
            centers[tag] = [float(x.mean()), float(y.mean())]
        results[tag] = dict(jaw_px=counts, mask_center=centers.get(tag))
        path = photos / ('cal3_fpv_' + tag + '.jpg')
        data = path.read_bytes() if path.is_file() else b''
        if digest(data) != f['sha256']:
            missing.append(path.name)
            continue
        photo = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
        if photo is None or photo.shape != rgb.shape:
            missing.append(path.name)
            continue
        save(output / (tag + '.png'), np.hstack((photo[:, :, ::-1], rgb)))
    # 判据按第 5.2 节 G0 文字：仿真双颚掩膜重心的顺序与实拍一致；实拍颚尖端点跨过图像中线。
    # 重心 y 在实拍里也只有 ~117/47 px（夹爪贴在画面上沿），不能拿 240 水平中线去卡重心。
    order = (len(centers) == len(TAGS)
             and centers['j1_-09'][0] < centers['j1_+00'][0] < centers['j1_+09'][0]
             and centers['ex_00'][1] > centers['ex_01'][1])
    j1_x = np.concatenate([real[t][:, 0] for t in TAGS[:3]])
    ex_y = np.concatenate([real[t][:, 1] for t in TAGS[3:]])
    endpoints = bool(j1_x.min() < 320 < j1_x.max() and ex_y.min() < 240 < ex_y.max())
    return results, dict(order=order, endpoints=endpoints), missing


def check(scene, photos=PHOTOS, root=OUTPUT):
    scene = Path(scene)
    output = root / scene.stem
    output.mkdir(parents=True, exist_ok=True)
    reference = REFERENCE.read_bytes()
    frames = json.loads(reference)['frames']
    if tuple(f['tag'] for f in frames) != TAGS:
        raise ValueError('实拍基准不完整')
    twin = Twin(str(scene), physics=False)
    try:
        camera = twin.scene['camera']
        save(output / 'start.png', twin.capture(include_depth=False)['rgb'])
        with mujoco.Renderer(twin.model, 480, 640) as renderer:
            renderer.enable_segmentation_rendering()
            target = target_check(twin, renderer)
            poses, checks, missing = compare(twin, renderer, frames, output, photos)
        reasons = []
        if camera['active'] != 'goose':
            reasons.append('unexpected_mount')
        if not target['center_visible']:
            reasons.append('initial_target_center_occluded_or_absent')
        if not all(all(p['jaw_px']) for p in poses.values()):
            reasons.append('missing_jaw_in_replay')
        elif not checks['order']:
            reasons.append('motion_or_position_mismatch')
        if not checks['endpoints']:
            reasons.append('reference_tips_not_crossing_midline')
        status = 'failed' if reasons else 'unverified' if missing else 'screened'
        report = dict(scope='fpv_screen_only', status=status, reasons=reasons,
                      missing_or_changed=missing, scene=scene.name, mount=camera['active'],
                      scene_sha256=digest(scene.read_bytes()), reference_sha256=digest(reference),
                      mjcf_sha256=digest(twin.xml.encode()), render_intrinsics=twin.calib,
                      target=target, poses=poses,
                      motion_order_matches=checks['order'],
                      endpoints_cross_midline=checks['endpoints'])
        (output / 'report.json').write_text(json.dumps(report, indent=2), encoding='utf-8')
        print('G0', scene.name, status, reasons, missing, output, flush=True)
        return status
    finally:
        twin.close()


def preflight(scene):
    if sys.argv[1:] == ['--self-test']:
        print('SELF-TEST ONLY | 跳过 G0，仅运行软件回归，不计入能力验收', flush=True)
        return True
    if sys.argv[1:]:
        raise SystemExit('仅支持无参数或 --self-test')
    status = check(scene)
    if status != 'screened':
        print('前提未通过，未运行任务。此前软件回归不计入本次结果。')
        raise SystemExit(1 if status == 'failed' else 2)
    print('视野粗检符合，外参和任务能力仍须独立复验。')
    return False


if __name__ == '__main__':
    states = [check(TWIN / name) for name in ('scene_parking.json', 'scene_grounding.json')]
    raise SystemExit(1 if 'failed' in states else 2 if 'unverified' in states else 0)
