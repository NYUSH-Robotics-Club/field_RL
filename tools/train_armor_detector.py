"""Train the RGB patch MLP on independently seeded MuJoCo scenes.

Run with python -m tools.train_armor_detector. RM_CAMERA_CONFIG,
RM_ARMOR_CONFIG and RM_ARMOR_MODEL select the calibration, detector settings
and output path. Only the training generator knows the synthetic object poses.
"""
from collections import Counter
import json
from math import cos, radians, sin
from pathlib import Path
import sys

import mujoco as mj
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from arena import terrain
from arena.armor_vision import (
    Pinhole, _extract_patch, find_lightbars, load_detector_config, pair_lightbars,
)
from arena.camera_config import load_camera_config
from arena.fiducials import MARKER_ASSET, TEAM_RGBA, marker, visual_box


def _scene(lens):
    # A genuine marker, a single bar and a blank two-bar plate. Moving all
    # three independently makes false pairings possible in the same frame.
    target = marker('sample', 0, np.zeros(3), (-1, 0, 0), panel_size=(.141, .019, .13))
    blank = marker('blank', 0, np.zeros(3), (-1, 0, 0), panel_size=(.141, .019, .13))
    single = visual_box('single', (0, 0, 0), (.0003, .0045, .0275), TEAM_RGBA[0], material="lightbar")
    return mj.MjModel.from_xml_string(f"""
    <mujoco>
      {MARKER_ASSET}
      <visual><global offwidth="{lens.width}" offheight="{lens.height}"/></visual>
      <worldbody>
        <camera name="cam" pos="0 0 1" xyaxes="0 -1 0 0 0 1"/>
        <light pos="0 0 5" dir="0 0 -1" directional="true"/>
        <geom name="wall" type="box" pos="7 0 1" size=".05 6 3"/>
        <geom name="floor" type="plane" pos="0 0 -.5" size="10 10 .1"/>
        <body name="sample" mocap="true">{target}</body>
        <body name="single" mocap="true">{single}</body>
        <body name="blank" mocap="true">{blank}</body>
      </worldbody>
    </mujoco>""")


def _pose(model, data, name, pos, yaw, pitch):
    # MJCF angles are avoided here. These rotations are in radians, Rz @ Ry.
    z, y = radians(yaw)/2, radians(pitch)/2
    index = model.body(name).mocapid[0]
    data.mocap_pos[index] = pos
    data.mocap_quat[index] = cos(z)*cos(y), -sin(z)*sin(y), cos(z)*sin(y), sin(z)*cos(y)


def _noisy(rgb, rng):
    # Exposure, per-channel gain, read noise and signal-dependent shot noise.
    signal = rgb.astype(np.float32)
    signal *= rng.uniform(.85, 1.16) * rng.uniform(.95, 1.05, 3)
    signal += rng.standard_normal(rgb.shape, dtype=np.float32) * np.sqrt(
        rng.uniform(1., 12.) + signal * rng.uniform(.02, .16))
    return np.clip(signal, 0, 255).astype(np.uint8)


def _project(lens, point):
    x, y, z = point
    return np.array(lens.project(-y/x, (1-z)/x))


def _examples(lens, detection, rng, frames):
    model = _scene(lens)
    data = mj.MjData(model)
    size = detection['patch_size']
    bars = ['sample_left', 'sample_right', 'single', 'blank_left', 'blank_right']
    model.geom('blank_glyph').rgba[3] = 0.
    with mj.Renderer(model, lens.height, lens.width) as renderer:
        for n in range(frames):
            team = n % 2
            color = ('red', 'blue')[team]
            for name in bars:
                model.geom(name).rgba[:] = np.fromstring(TEAM_RGBA[team], sep=' ')
            # Include the endpoints for both colours as well as continuous poses.
            edge = (n // 2) % 32
            distance = (.8, 6.)[edge] if edge < 2 else rng.uniform(.8, 6.)
            yaw = (-35, 35)[edge] if edge < 2 else rng.uniform(-35, 35)
            pitch = (15, -15)[edge] if edge < 2 else rng.uniform(-15, 15)
            side = rng.choice([-1, 1])
            y = side * rng.uniform(.06, .24)
            z = rng.uniform(-.09, .09)
            _pose(model, data, 'sample', [distance, distance*y, 1+distance*z], yaw, pitch)
            _pose(model, data, 'single', [distance, distance*y, 1+distance*(z - np.copysign(.18, z))], 0, 0)
            _pose(model, data, 'blank', [distance, -side*distance*rng.uniform(.16, .25),
                                         1+distance*rng.uniform(-.12, .12)], -yaw, pitch)
            # Span both the matte Sentry surround and bright Cross panels.
            for name in ('sample_panel', 'blank_panel'):
                model.geom(name).rgba[:3] = rng.uniform(.2, .85) * np.array([.9, 1., 1.1])
            model.vis.headlight.ambient[:] = rng.uniform(.08, .45)
            model.vis.headlight.diffuse[:] = rng.uniform(.35, .72)
            model.vis.headlight.specular[:] = rng.uniform(0., .36)
            for name in ('wall', 'floor'):
                model.geom(name).rgba[:3] = rng.uniform(.14, .65) * rng.uniform(.90, 1.1, 3)
            mj.mj_forward(model, data)
            renderer.update_scene(data, camera='cam')
            rgb = _noisy(lens.render(renderer, data.cam_xpos[0], data.cam_xmat[0].reshape(3, 3)), rng)
            # Ground truth is independent of RGB appearance and the classifier.
            ends = sorted((_project(lens, data.geom(key).xpos) for key in bars[:2]), key=lambda p: p[0])
            tol = max(2., .12 * (ends[1][0] - ends[0][0]))
            detected = find_lightbars(rgb, color, detection)
            positive, negatives = [], []
            for cand in pair_lightbars(rgb, detected, color, detection):
                error = max(np.linalg.norm(cand[key] - point)
                            for key, point in zip(('left', 'right'), ends))
                if error < tol:
                    positive.append((error, cand['feature']))
                else:
                    negatives.append(cand['feature'])
            if positive:
                yield min(positive, key=lambda pair: pair[0])[1], 'positive'
            else:
                yield None, 'missed'
            # Bound each scene's influence even if noise fragments a wall.
            for index in rng.choice(len(negatives), min(4, len(negatives)), replace=False):
                yield negatives[index], 'false_pair'
            u, v = _project(lens, data.geom('single').xpos)
            w = .1 * lens.fx / distance
            h = .055 * lens.fy / distance
            u += rng.uniform(-.6, .6)*w
            yield _extract_patch(rgb, color, u-w, u+w, v-h, v+h, size), 'single'
            # The upper band lies above all three objects.
            u = rng.uniform(.1, .9)*lens.width
            v = .055*lens.height
            yield _extract_patch(rgb, color, u-v, u+v, v*.5, v*1.5, size), 'wall'


def _terrain_examples(lens, detection, rng, count):
    for field in ('ul3', 'uc'):
        model = terrain.build(field, '<camera name="sample" pos="0 0 1"/>')
        data = mj.MjData(model)
        mj.mj_forward(model, data)
        with mj.Renderer(model, lens.height, lens.width) as renderer:
            for i in range(count):
                x, y, z, heading = terrain.spawns(field)[i % len(terrain.spawns(field))]
                yaw, pitch = heading + rng.uniform(-.9, .9), rng.uniform(-.28, .06)
                forward = np.array([cos(yaw)*cos(pitch), sin(yaw)*cos(pitch), sin(pitch)])
                right = np.array([sin(yaw), -cos(yaw), 0.])
                rot = np.column_stack([right, np.cross(right, forward), -forward])
                renderer.update_scene(data, camera='sample')
                rgb = _noisy(lens.render(renderer, [x, y, z+rng.uniform(.3, .9)], rot), rng)
                for color in ('red', 'blue'):
                    for _ in range(3):
                        w = rng.uniform(.025, .15)*lens.width
                        u, v = rng.uniform([0., 0.], [lens.width-w, lens.height-w/2])
                        yield _extract_patch(rgb, color, u, u+w, v, v+w/2, detection['patch_size']), field


def collect_dataset(det_cfg, camera, frames, seed):
    rng = np.random.default_rng(seed)
    lens = Pinhole(camera, det_cfg['render'])
    detection = det_cfg['detection']
    counts = Counter()
    features, labels = [], []
    for stream in (_examples(lens, detection, rng, frames),
                   _terrain_examples(lens, detection, rng, frames//32)):
        for item, category in stream:
            counts[category] += 1
            if item is not None:
                features.append(item)
                labels.append(category == 'positive')
    return np.asarray(features, dtype=np.float32), np.asarray(labels, dtype=np.float32), counts


def train_mlp(train, validation, threshold, hidden=32, epochs=60, lr=.003, seed=42):
    rng = np.random.default_rng(seed)
    X_tr, y_tr, _ = train
    X_va, y_va, counts = validation
    d_in = X_tr.shape[1]
    w1 = rng.normal(0.0, np.sqrt(2.0 / d_in), size=(d_in, hidden)).astype(np.float32)
    b1 = np.zeros(hidden, dtype=np.float32)
    w2 = rng.normal(0.0, np.sqrt(2.0 / hidden), size=(hidden, 1)).astype(np.float32)
    b2 = np.zeros(1, dtype=np.float32)

    # Adam state
    params = [w1, b1, w2, b2]
    m_s = [np.zeros_like(p) for p in params]
    v_s = [np.zeros_like(p) for p in params]
    batch = 64
    t = 0
    for _ in range(epochs):
        perm = rng.permutation(len(X_tr))
        for start in range(0, len(X_tr), batch):
            t += 1
            xb = X_tr[perm[start:start + batch]]
            yb = y_tr[perm[start:start + batch], None]
            z1 = xb @ w1 + b1
            h1 = np.maximum(0.0, z1)
            logits = np.clip(h1 @ w2 + b2, -20.0, 20.0)
            probs = 1.0 / (1.0 + np.exp(-logits))
            dz2 = (probs - yb) / len(xb)
            dw2 = h1.T @ dz2 + 1e-4 * w2
            db2 = dz2.sum(axis=0)
            dh1 = dz2 @ w2.T
            dz1 = dh1 * (z1 > 0)
            dw1 = xb.T @ dz1 + 1e-4 * w1
            db1 = dz1.sum(axis=0)
            grads = [dw1, db1, dw2, db2]
            for i, (p, g) in enumerate(zip(params, grads)):
                m_s[i] = 0.9 * m_s[i] + 0.1 * g
                v_s[i] = 0.999 * v_s[i] + 0.001 * (g * g)
                mh = m_s[i] / (1.0 - 0.9 ** t)
                vh = v_s[i] / (1.0 - 0.999 ** t)
                p -= lr * mh / (np.sqrt(vh) + 1e-8)

    # Validation metrics
    h_va = np.maximum(0.0, X_va @ w1 + b1)
    p_va = 1.0 / (1.0 + np.exp(-np.clip(h_va @ w2 + b2, -20.0, 20.0))).reshape(-1)
    pred = (p_va >= threshold).astype(np.float32)
    tp = float(((pred == 1) & (y_va == 1)).sum())
    fp = float(((pred == 1) & (y_va == 0)).sum())
    # Include frames where the bar proposal stage missed the marker.
    fn = float(((pred == 0) & (y_va == 1)).sum()) + counts['missed']
    prec = tp / max(1.0, tp + fp)
    rec = tp / max(1.0, tp + fn)
    f1 = 2 * prec * rec / max(1e-6, prec + rec)
    return (w1, b1, w2, b2), dict(precision=prec, recall=rec, f1=f1,
                                 tp=int(tp), fp=int(fp), fn=int(fn))


def main():
    camera = load_camera_config()
    detector = load_detector_config()
    # Never split neighbouring crops from one frame between training and validation.
    train = collect_dataset(detector, camera, 768, seed=42)
    validation = collect_dataset(detector, camera, 192, seed=43)
    weights, metrics = train_mlp(train, validation, detector['detection']['classifier_threshold'])
    for kind, (features, _, counts) in [('train', train), ('validation', validation)]:
        print(kind, len(features), json.dumps(counts, sort_keys=True))
    print('Validation', json.dumps(metrics))
    if metrics['precision'] < .95 or metrics['recall'] < .92 or metrics['f1'] < .95:
        raise SystemExit('Validation failed, keeping the previous weights')
    out = Path(detector['weights_resolved'])
    out.parent.mkdir(parents=True, exist_ok=True)
    np.savez(out, **dict(zip(('w1', 'b1', 'w2', 'b2'), weights)))
    print(f"Camera config {camera['source']}")
    print(f"Saved weights {out}")


if __name__ == '__main__':
    main()
