"""Zero-truth RGB camera armor detector and 6-state Kalman filter tracker.

Operates strictly on offscreen images rendered by ``mujoco.Renderer`` from the
ego robot's onboard camera, external Hikvision calibration parameters loaded via
``arena.camera_config.load_camera_config``, externally trained detector weights,
and the ego camera pose/team. Never reads any opponent ground-truth state.
"""
from collections import deque
from collections.abc import Mapping
from copy import deepcopy
from dataclasses import dataclass
import json
from math import atan, cos, hypot, isfinite, radians, sin
import os
from pathlib import Path

import mujoco as mj
import numpy as np

from .camera_config import load_camera_config

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_DETECTOR_CONFIG = ROOT / 'profiles' / 'armor-detector.json'


def _merge(dst, src):
    if not isinstance(src, Mapping):
        raise ValueError('Expected a mapping for detector overrides')
    for k, v in src.items():
        if k not in dst:
            raise ValueError(f'Unknown armor detector setting {k}')
        if isinstance(dst[k], dict):
            _merge(dst[k], v)
        else:
            dst[k] = deepcopy(v)


def load_detector_config(path=None, *, overrides=None, weights_path=None):
    """Load external detector & Kalman config without global caching."""
    if isinstance(path, Mapping):
        if overrides is not None:
            raise ValueError('Supply detector overrides only once')
        path, overrides = None, path
    source = Path(path or os.getenv('RM_ARMOR_CONFIG') or DEFAULT_DETECTOR_CONFIG).expanduser().resolve()
    cfg = json.loads(source.read_text(encoding='utf8'))
    if not isinstance(cfg, dict):
        raise ValueError('Expected a detector configuration object')
    if overrides is not None:
        _merge(cfg, overrides)
    for key in ('width', 'height'):
        value = cfg['render'][key]
        if type(value) is not int or value < 2:
            raise ValueError(f'Invalid render {key}')
    detection = cfg['detection']
    if not (0 <= detection['classifier_threshold'] <= 1
            and detection['min_bar_height_px'] > 1 and detection['color_diff_threshold'] > 0):
        raise ValueError('Invalid detection thresholds')
    w_raw = weights_path or os.getenv('RM_ARMOR_MODEL') or cfg['weights_path']
    w_path = Path(w_raw).expanduser()
    if not w_path.is_absolute():
        w_path = (ROOT / w_path).resolve()
    cfg['weights_resolved'] = str(w_path)
    cfg['source'] = str(source)
    return cfg


def _rpy_matrix(rpy_deg):
    rx, ry, rz = (radians(float(a)) for a in rpy_deg)
    cx, sx = cos(rx), sin(rx)
    cy, sy = cos(ry), sin(ry)
    cz, sz = cos(rz), sin(rz)
    rot_x = np.array([[1., 0., 0.], [0., cx, -sx], [0., sx, cx]])
    rot_y = np.array([[cy, 0., sy], [0., 1., 0.], [-sy, 0., cy]])
    rot_z = np.array([[cz, -sz, 0.], [sz, cz, 0.], [0., 0., 1.]])
    return rot_z @ rot_y @ rot_x


class Pinhole:
    """Scale the external lens to the RGB buffer. Never mutate the shared model."""

    def __init__(self, camera, render):
        self.width, self.height = render['width'], render['height']
        sx, sy = self.width / camera['width'], self.height / camera['height']
        lens = camera['intrinsics']
        self.fx, self.fy = lens['fx'] * sx, lens['fy'] * sy
        self.cx, self.cy = lens['cx'] * sx, lens['cy'] * sy
        self.distortion = camera['distortion']
        self.focal = self.fy
        self._rgb = np.empty((self.height, self.width, 3), dtype=np.uint8)
        self._map = None
        if (self.fx != self.fy or self.cx != self.width/2 or self.cy != self.height/2
                or any(self.distortion.values())):
            self._prepare_map()

    def _distort(self, x, y):
        d = self.distortion
        r2 = x*x + y*y
        radial = 1 + r2 * (d['k1'] + r2 * (d['k2'] + r2 * d['k3']))
        return (x * radial + 2*d['p1']*x*y + d['p2']*(r2 + 2*x*x),
                y * radial + d['p1']*(r2 + 2*y*y) + 2*d['p2']*x*y)

    def project(self, x, y):
        """Normalized optical coordinates (right, down) to sensor pixels."""
        u, v = self._distort(x, y)
        return self.cx + self.fx*u, self.cy + self.fy*v

    def normalized(self, u, v):
        """Invert Brown-Conrady distortion for a point or an entire sensor grid."""
        xd, yd = (u - self.cx) / self.fx, (v - self.cy) / self.fy
        x, y = xd, yd
        if any(self.distortion.values()):
            for _ in range(8):
                a, b = self._distort(x, y)
                x, y = x + (xd - a), y + (yd - b)
        return x, y

    def _prepare_map(self):
        # The GL renderer supplies an ideal centred lens with square pixels.
        # Cover the whole sensor, including the corners of an off-axis lens.
        h, w = self.height, self.width
        v, u = np.indices((h, w), dtype=float)
        x, y = self.normalized(u + .5, v + .5)
        self.focal = min((w-1)/2 / np.max(abs(x)), (h-1)/2 / np.max(abs(y)))
        if not isfinite(self.focal) or self.focal <= 0:
            raise ValueError('Invalid distortion over the camera field of view')
        u = np.clip(x * self.focal + (w-1)/2, 0, w-1)
        v = np.clip(y * self.focal + (h-1)/2, 0, h-1)
        i, j = np.minimum(u.astype(int), w-2), np.minimum(v.astype(int), h-2)
        self._map = i, j, (u-i).astype('f')[..., None], (v-j).astype('f')[..., None]

    def render(self, renderer, pos, rot):
        # Both eyes coincide for a monocular sensor. Changes are local to this
        # renderer and get replaced on the next update_scene call.
        for eye in renderer.scene.camera:
            eye.pos[:] = pos
            eye.forward[:] = -rot[:, 2]
            eye.up[:] = rot[:, 1]
            eye.frustum_center = 0.
            eye.frustum_top = eye.frustum_near * self.height / (2 * self.focal)
            eye.frustum_bottom = -eye.frustum_top
        rgb = renderer.render(out=self._rgb)
        if self._map is None:
            return rgb
        i, j, du, dv = self._map
        top = rgb[j, i]*(1-du) + rgb[j, i+1]*du
        bottom = rgb[j+1, i]*(1-du) + rgb[j+1, i+1]*du
        return np.rint(top*(1-dv) + bottom*dv).astype(np.uint8)


def _extract_patch(rgb, target_color, u0, u1, v0, v1, size=16):
    """Extract a normalized (size x size) feature patch from an RGB armor ROI."""
    h, w, _ = rgb.shape
    iu0 = max(0, min(w - 1, int(round(u0))))
    iu1 = max(iu0 + 1, min(w, int(round(u1))))
    iv0 = max(0, min(h - 1, int(round(v0))))
    iv1 = max(iv0 + 1, min(h, int(round(v1))))
    ys = np.linspace(iv0, iv1 - 1, size).astype(np.int32)
    xs = np.linspace(iu0, iu1 - 1, size).astype(np.int32)
    crop = rgb[np.ix_(ys, xs)].astype(np.float32) / 255.0
    r, g, b = crop[:, :, 0], crop[:, :, 1], crop[:, :, 2]
    gray = 0.299 * r + 0.587 * g + 0.114 * b
    cdiff = np.clip((r - b) if target_color == 'red' else (b - r), 0.0, 1.0)
    return np.concatenate([gray.ravel(), cdiff.ravel()])


def _components(mask):
    """Bounding boxes of 4-connected runs. Large solid field markings are common."""
    # Find the two edges of every horizontal run in one pass.
    edges = np.flatnonzero(np.diff(mask, axis=1, prepend=False, append=False))
    stride = mask.shape[1] + 1
    ys, starts = np.divmod(edges[::2], stride)
    ends = edges[1::2] % stride
    previous, current = [], []
    row = -2
    # Keep an index per run and merge overlapping components from the row above.
    labels, bounds = [], []

    def root(i):
        while labels[i] != i:
            labels[i] = labels[labels[i]]
            i = labels[i]
        return i

    for y, a, b in zip(ys.tolist(), starts.tolist(), ends.tolist()):
        if y != row:
            previous, current = (current if y == row + 1 else []), []
            row, start = y, 0
        while start < len(previous) and previous[start][1] <= a:
            start += 1
        idx = len(labels)
        labels.append(idx)
        bounds.append((a, y, b, y+1, b-a))
        for k in range(start, len(previous)):
            left, _, parent = previous[k]
            if left >= b:
                break
            parent = root(parent)
            if parent != idx:
                x0, y0, x1, _, n = bounds[idx]
                u0, v0, u1, _, m = bounds[parent]
                bounds[parent] = min(x0, u0), min(y0, v0), max(x1, u1), y+1, n+m
                labels[idx] = parent
                idx = parent
        current.append((a, b, idx))
    for i, box in enumerate(bounds):
        if labels[i] == i:
            yield box


def _strip_height(crop, rows):
    # An antialiased end row can contain only a fraction of a pixel of LED.
    # Compare its integrated colour contrast to that of a fully covered row.
    if rows < 4 or len(crop) != rows + 2:
        return float(rows)
    signal = np.maximum(crop, 0).sum(axis=1)
    signal = np.maximum(signal - min(signal[0], signal[-1]), 0)
    interior = signal[2:-2].mean()
    if interior <= 0:
        return float(rows)
    return float(np.clip(signal.sum() / interior, rows - 2, rows + 2))


def find_lightbars(rgb, target_color, det_cfg):
    """Pure-NumPy connected-component vertical LED lightbar extractor."""
    r, g, b = rgb.transpose(2, 0, 1)
    target, other = (r, b) if target_color == 'red' else (b, r)
    if target_color != 'red':
        g = np.multiply(g, 3, dtype=np.uint16) >> 2
    diff = np.subtract(target, np.maximum(other, g), dtype=np.int16)
    # A positive contrast threshold already requires target > other.
    threshold = int(det_cfg['color_diff_threshold'])
    mask = (diff >= threshold) & (target >= int(det_cfg['brightness_threshold']))
    bars = []
    for xmin, ymin, xmax, ymax, count in _components(mask):
        bh, bw = ymax - ymin, xmax - xmin
        if (count < det_cfg['min_bar_pixels'] or bh < det_cfg['min_bar_height_px']
                or bw / bh > det_cfg['max_bar_aspect_w_over_h']):
            continue
        # Include partially covered edge pixels in the centroid. A thresholded
        # one-pixel bar alone cannot resolve motion across a pixel boundary.
        x0, y0 = max(0, xmin-1), max(0, ymin-1)
        crop = diff[y0:ymax+1, x0:xmax+1]
        # Use symmetric red-blue contrast for subpixel weights. At 4x MSAA,
        # retain partial edge coverage down to 60% of the segmentation cutoff
        # without giving a tinted panel background weight in the centroid.
        roi = np.s_[y0:ymax+1, x0:xmax+1]
        contrast = np.subtract(target[roi], other[roi], dtype=np.int16)
        weights = np.maximum(contrast - round(.6*threshold), 0)
        total = weights.sum()
        bars.append((
            x0 + .5 + float(weights.sum(axis=0) @ np.arange(crop.shape[1]) / total),
            y0 + .5 + float(weights.sum(axis=1) @ np.arange(crop.shape[0]) / total),
            bh,
            _strip_height(crop, bh),
        ))
    bars.sort(key=lambda item: item[0])
    return bars


def pair_lightbars(rgb, bars, target_color, det_cfg):
    """Pair adjacent vertical LED lightbars into candidate legacy armor ROIs."""
    candidates = []
    r_min = float(det_cfg['pair_ratio_min'])
    r_max = float(det_cfg['pair_ratio_max'])
    max_hr = float(det_cfg['max_height_ratio'])
    truncated = float(det_cfg['truncated_height_ratio'])
    max_yo = float(det_cfg['max_y_offset_ratio'])
    psize = int(det_cfg['patch_size'])
    n = len(bars)
    for i in range(n):
        x1, y1, h1, strip1 = bars[i]
        for j in range(i + 1, n):
            x2, y2, h2, strip2 = bars[j]
            dx = x2 - x1
            if dx > r_max * .5 * (1 + max_hr) * h1:
                break  # Sorted by X, no taller compatible partner can be in range.
            if dx <= 1.0:
                continue
            avg_h = 0.5 * (h1 + h2)
            hr = max(h1, h2) / max(1e-6, min(h1, h2))
            if hr > max_hr:
                continue
            if abs(y2 - y1) > max_yo * avg_h:
                continue
            ratio = dx / max(1e-6, avg_h)
            if not (r_min <= ratio <= r_max):
                continue
            cx = 0.5 * (x1 + x2)
            cy = 0.5 * (y1 + y2)
            pad_x = 0.20 * dx
            pad_y = 0.45 * avg_h
            feat = _extract_patch(
                rgb, target_color,
                x1 - pad_x, x2 + pad_x,
                cy - avg_h * 0.5 - pad_y, cy + avg_h * 0.5 + pad_y,
                size=psize,
            )
            candidates.append({
                'cx': cx,
                'cy': cy,
                'left': (x1, y1), 'right': (x2, y2),
                # If one bar is truncated, use the complete strip for scale.
                'height_px': max(strip1, strip2) if hr > truncated else (strip1 + strip2)/2,
                'feature': feat,
            })
    return candidates


class ArmorClassifier:
    """Lightweight pure-NumPy 2-layer MLP loaded from external .npz weights."""

    def __init__(self, weights_path, patch_size=None):
        self.patch_size = patch_size
        self.load(weights_path)

    def load(self, path):
        with np.load(path, allow_pickle=False) as archive:
            arrays = [archive[key].astype(np.float32) for key in ('w1', 'b1', 'w2', 'b2')]
        w1, b1, w2, b2 = arrays
        if (w1.ndim != 2 or b1.shape != (w1.shape[1],) or w2.shape != (b1.size, 1)
                or not b1.size or b2.shape != (1,)
                or self.patch_size and w1.shape[0] != 2 * self.patch_size**2
                or not all(np.isfinite(a).all() for a in arrays)):
            raise ValueError(f'Invalid classifier weights for patch size {self.patch_size}: {path}')
        self.w1, self.b1, self.w2, self.b2 = arrays
        self.weights_path = str(path)
        self.loaded = True

    def score(self, feature):
        x = feature.astype(np.float32)
        h = np.maximum(0.0, x @ self.w1 + self.b1)
        logit = float(np.clip((h @ self.w2 + self.b2).reshape(-1)[0], -20.0, 20.0))
        return 1.0 / (1.0 + float(np.exp(-logit)))


class ArmorKalmanTracker:
    """6-state constant-velocity Kalman filter [x, y, z, vx, vy, vz]."""

    def __init__(self, cfg):
        self.q_pos = float(cfg['q_pos'])
        self.q_vel = float(cfg['q_vel'])
        self.r_base = float(cfg['r_base_m'])
        self.r_scale = float(cfg['r_range_scale'])
        self.gate_m = float(cfg['gate_m'])
        self.max_coast_s = float(cfg['max_coast_s'])
        self.min_confirm = int(cfg['min_confirm_frames'])
        self.reset()

    def reset(self):
        self.x = np.zeros(6, dtype=float)
        self.P = np.eye(6, dtype=float)
        self.initialized = False
        self.hits = 0
        self.last_update_s = -1e9
        self.last_predict_s = -1e9

    def _advance(self, now_s):
        if not self.initialized:
            return
        dt = max(0.0, now_s - self.last_predict_s)
        if dt <= 1e-6:
            return
        F = np.eye(6, dtype=float)
        F[0, 3] = F[1, 4] = F[2, 5] = dt
        Q = np.diag([
            self.q_pos * dt, self.q_pos * dt, self.q_pos * dt,
            self.q_vel * dt, self.q_vel * dt, self.q_vel * dt,
        ])
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + Q
        self.last_predict_s = now_s

    def update(self, z_world, distance_m, now_s):
        z = np.asarray(z_world, dtype=float)
        self._advance(now_s)
        innov = z - self.x[:3]
        if (not self.initialized or now_s - self.last_update_s > self.max_coast_s
                or np.linalg.norm(innov) > self.gate_m):
            # A large spatial jump or a stale track starts a new observation.
            self.x[:3] = z
            self.x[3:] = 0.0
            self.P = np.diag([0.05, 0.05, 0.05, 2.0, 2.0, 1.0])
            self.initialized = True
            self.hits = 1
            self.last_update_s = self.last_predict_s = now_s
            return True

        sigma = self.r_base + self.r_scale * max(0.0, float(distance_m))
        R = np.eye(3, dtype=float) * (sigma * sigma)
        H = np.zeros((3, 6), dtype=float)
        H[0, 0] = H[1, 1] = H[2, 2] = 1.0
        S = H @ self.P @ H.T + R
        K = np.linalg.solve(S, H @ self.P).T
        self.x = self.x + K @ innov
        # Joseph form preserves covariance symmetry after repeated updates.
        A = np.eye(6) - K @ H
        self.P = A @ self.P @ A.T + K @ R @ K.T
        self.hits += 1
        self.last_update_s = now_s
        return True

    def state_at(self, now_s, dt_ahead=0.0):
        if not self.initialized:
            return None
        age = now_s - self.last_update_s
        if age > self.max_coast_s or self.hits < self.min_confirm:
            return None
        dt = max(0.0, (now_s - self.last_predict_s) + float(dt_ahead))
        pos = self.x[:3] + self.x[3:] * dt
        vel = self.x[3:].copy()
        return pos, vel, age


@dataclass(frozen=True, slots=True)
class VisionTrack:
    valid: bool
    pos_world: tuple[float, float, float] | None = None
    vel_world: tuple[float, float, float] | None = None
    pos_cam: tuple[float, float, float] | None = None
    distance_m: float = 0.0
    confidence: float = 0.0
    age_s: float = 0.0
    latency_s: float = 0.0
    frame_count: int = 0
    raw_detections: int = 0


class ArmorVisionSystem:
    """RGB perception and tracking for any seat with an onboard camera."""

    def __init__(self, model, seat, team, *, profile='sentry', camera_config=None,
                 detector_config=None, weights_path=None, seed=0):
        self.seat = int(seat)
        self.team = int(team)
        self.target_color = 'blue' if self.team == 0 else 'red'
        self.profile = str(profile)
        self.cam_name = f'cart_{self.seat}_camera'
        self.cam_id = int(model.camera(self.cam_name).id)
        self.rng = np.random.default_rng(seed)

        self.cam_cfg = load_camera_config(camera_config, profile=self.profile)
        self.det_cfg = load_detector_config(detector_config, weights_path=weights_path)
        self.classifier = ArmorClassifier(self.det_cfg['weights_resolved'],
                                          self.det_cfg['detection']['patch_size'])
        self.kalman = ArmorKalmanTracker(self.det_cfg['kalman'])

        self.lens = Pinhole(self.cam_cfg, self.det_cfg['render'])
        self.width, self.height = self.lens.width, self.lens.height
        self.fps = self.cam_cfg['fps']
        self.frame_period_s = 1.0 / self.fps
        self.latency_s = self.cam_cfg['latency_ms'] / 1000.0
        self.mount_t = np.array(self.cam_cfg['mount']['translation_m'])
        self.mount_r = _rpy_matrix(self.cam_cfg['mount']['rpy_deg'])
        self._renderer = mj.Renderer(model, height=self.height, width=self.width)
        self.defer_render = False
        self.reset()

    def reset(self):
        self.kalman.reset()
        self._queue = deque()
        self._pending = None
        self._last_render_s = self._next_render_s = -1e9
        self.frame_count = 0
        self.last_raw_detections = 0
        self.last_confidence = 0.0
        self._detections = []
        self._cam_pos = self._cam_rot = None
        self.last_update_s = self._frozen_since = None
        self.last_track = VisionTrack(valid=False, latency_s=self.latency_s)

    def close(self):
        self._pending = None
        if self._renderer is not None:
            self._renderer.close()
            self._renderer = None

    def _backproject(self, cand):
        geo = self.det_cfg['armor_geometry']
        noise = self.cam_cfg['noise']
        # Undistort the endpoints independently before measuring angular size.
        x1, y1 = self.lens.normalized(*cand['left'])
        x2, y2 = self.lens.normalized(*cand['right'])
        z_width = geo['lightbar_spacing_m'] / hypot(x2-x1, y2-y1)
        # The horizontal baseline is longer and more precise head-on.
        # At oblique views foreshortening makes its range estimate too large.
        half = .5 * cand['height_px']
        top = self.lens.normalized(cand['cx'], cand['cy'] - half)
        bottom = self.lens.normalized(cand['cx'], cand['cy'] + half)
        z_height = geo['lightbar_height_m'] / hypot(bottom[0] - top[0], bottom[1] - top[1])
        limit = self.det_cfg['detection']['foreshortening_ratio']
        depth = z_height if z_width > limit * z_height else z_width
        if noise['range_std_m']:
            depth += self.rng.normal(0., noise['range_std_m'])
        if not geo['min_range_m'] <= depth <= geo['max_range_m']:
            return None
        u, v = cand['cx'], cand['cy']
        if noise['pixel_std']:
            du, dv = self.rng.normal(0., noise['pixel_std'], 2)
            u, v = u + du, v + dv
        x, y = self.lens.normalized(u, v)
        # MuJoCo camera frame: +X right, +Y up, -Z forward.
        return depth * np.array([x, -y, -1.]), depth

    def _detect_in_frame(self, rgb, cam_pos, cam_rot):
        det_cfg = self.det_cfg['detection']
        bars = find_lightbars(rgb, self.target_color, det_cfg)
        cands = pair_lightbars(rgb, bars, self.target_color, det_cfg)
        thresh = float(det_cfg['classifier_threshold'])
        accepted = []
        for cand in cands:
            conf = self.classifier.score(cand['feature'])
            if conf < thresh:
                continue
            proj = self._backproject(cand)
            if proj is None:
                continue
            pos_cam, depth = proj
            # Prefer higher-confidence, centered, closer detections.
            center_err = hypot(cand['cx'] - self.lens.cx, cand['cy'] - self.lens.cy) / max(1.0, self.width)
            rank = depth + 2.0 * center_err - 0.5 * conf
            accepted.append((rank, cam_pos + cam_rot @ pos_cam, depth, conf, cand))
        accepted.sort(key=lambda item: item[0])
        return len(accepted), accepted[:4]

    def render_due(self, now_s):
        # Spread GL readback and the 15 Hz scan over different physics ticks,
        # using only the latency already budgeted for this image.
        return self._pending is not None and now_s >= self._last_render_s + min(.008, self.latency_s)

    def finish_capture(self):
        """Render the frozen scene on its owning thread before it can be replaced."""
        capture_s, pos, rot = self._pending
        self._pending = None
        rgb = self.lens.render(self._renderer, pos, rot)
        count, detections = self._detect_in_frame(rgb, pos, rot)
        self._queue.append((capture_s + self.latency_s, capture_s, count, detections))

    def update(self, data, now_s, *, frozen_wall_s=None):
        """Render at configured FPS, queue latency, and update the Kalman tracker."""
        if now_s < self._last_render_s:
            self.reset()
        # In a spectator-only room the physics clock stops. Allow the one
        # still image to finish processing without advancing the filter clock.
        delivery_s = now_s
        if frozen_wall_s is None:
            self._frozen_since = None
        else:
            if self._frozen_since is None:
                self._frozen_since = frozen_wall_s
            delivery_s += frozen_wall_s - self._frozen_since
            if self._pending is not None:
                self.finish_capture()
            if self.last_update_s == now_s and (not self._queue or self._queue[0][0] > delivery_s):
                return self.last_track
        base = data.cam_xmat[self.cam_id].reshape(3, 3)
        cam_pos = data.cam_xpos[self.cam_id] + base @ self.mount_t
        cam_rot = base @ self.mount_r
        self._cam_pos, self._cam_rot = cam_pos, cam_rot
        self.last_update_s = now_s
        if self._pending is not None and (now_s >= self._next_render_s - 1e-9
                                          or delivery_s >= self._last_render_s + self.latency_s - 1e-9):
            self.finish_capture()
        if self._renderer is not None and now_s >= self._next_render_s - 1e-9:
            # Keep cadence on a fixed grid when simulation ticks do not
            # divide the frame period. Never backfill missed frames.
            if now_s - self._next_render_s >= self.frame_period_s:
                self._next_render_s = now_s
            self._next_render_s += self.frame_period_s
            self._last_render_s = now_s
            self.frame_count += 1
            self._renderer.update_scene(data, camera=self.cam_name)
            self._pending = now_s, cam_pos, cam_rot
            if not self.defer_render or not self.latency_s or frozen_wall_s is not None:
                self.finish_capture()

        while self._queue and self._queue[0][0] <= delivery_s + 1e-9:
            _, capture_s, count, self._detections = self._queue.popleft()
            self.last_raw_detections = count
            if self._detections:
                _, pos_world, depth, conf, _ = self._detections[0]
                self.kalman.update(pos_world, depth, capture_s)
                self.last_confidence = float(conf)

        est = self.kalman.state_at(now_s, dt_ahead=0.0)
        if est is None:
            self.last_track = VisionTrack(
                valid=False,
                latency_s=self.latency_s,
                frame_count=self.frame_count,
                raw_detections=self.last_raw_detections,
            )
            return self.last_track

        pos, vel, age = est
        dist = float(np.linalg.norm(pos - cam_pos))
        self.last_track = VisionTrack(
            valid=True,
            pos_world=(float(pos[0]), float(pos[1]), float(pos[2])),
            vel_world=(float(vel[0]), float(vel[1]), float(vel[2])),
            pos_cam=tuple(cam_rot.T @ (pos - cam_pos)),
            distance_m=dist,
            confidence=self.last_confidence,
            age_s=float(age),
            latency_s=self.latency_s,
            frame_count=self.frame_count,
            raw_detections=self.last_raw_detections,
        )
        return self.last_track

    def _uv(self, point):
        x, y, z = point
        if z >= -1e-6:
            return None, None
        u, v = self.lens.project(-x/z, y/z)
        return float(u/self.width), float(v/self.height)

    def _hud_detection(self, detection):
        # Box and centre refer to the delivered sensor image. Re-express its
        # estimated 3D point in the current eye to compensate for camera motion.
        _, pos, depth, conf, cand = detection
        left, y_left = cand['left']
        right, y_right = cand['right']
        height = cand['height_px']
        dx, dy = (right-left)/2 + .09*height, (height + abs(y_right-y_left))/2
        cx, cy = cand['cx'], cand['cy']
        w, h = self.width, self.height
        box = [max(0., (cx-dx)/w), max(0., (cy-dy)/h),
               min(1., (cx+dx)/w), min(1., (cy+dy)/h)]
        x0, y0 = self.lens.normalized(cx-dx, cy-dy)
        x1, y1 = self.lens.normalized(cx+dx, cy+dy)
        point = self._cam_rot.T @ (pos - self._cam_pos)
        scale = .5 * depth / max(1e-6, -point[2])
        return dict(box=box, center=[cx/w, cy/h], confidence=conf, color=self.target_color,
                    distance_m=float(np.linalg.norm(point)), pos_cam=point.tolist(),
                    half_w_rad=atan(scale*abs(x1-x0)), half_h_rad=atan(scale*abs(y1-y0)))

    def hud_snapshot(self):
        """Public RGB estimates only. Sensor UV uses top-left origin, in frame units."""
        t = self.last_track
        track = dict(valid=t.valid, distance_m=t.distance_m, confidence=t.confidence,
                     speed_mps=0., age_s=t.age_s, pos_cam=None, pred_cam=None,
                     u=None, v=None, pred_u=None, pred_v=None)
        if t.valid:
            point = np.asarray(t.pos_cam)
            future = point + self._cam_rot.T @ np.asarray(t.vel_world) * .2
            u, v = self._uv(point)
            pred_u, pred_v = self._uv(future)
            track.update(pos_cam=point.tolist(), pred_cam=future.tolist(), u=u, v=v,
                         pred_u=pred_u, pred_v=pred_v, speed_mps=float(np.linalg.norm(t.vel_world)))
        ok = self._renderer is not None
        meta = dict(enabled=ok, ready=ok and self.classifier.loaded, renderer_ok=ok,
                    profile=self.profile, camera_model=self.cam_cfg.get('metadata', {}).get('model', 'Hikvision'),
                    weights_loaded=self.classifier.loaded, weights_name=Path(self.classifier.weights_path).name,
                    fps=self.fps, latency_ms=self.cam_cfg['latency_ms'], frame_count=self.frame_count)
        if self._cam_pos is not None:
            # Row-major 3x4 ego camera transform. The browser levels the horizon
            # and interpolates between poses independently of sensor capture.
            meta['eye'] = np.column_stack((self._cam_rot, self._cam_pos)).ravel().tolist()
        return dict(meta=meta, detections=[self._hud_detection(d) for d in self._detections],
                    track=track)

    def predict(self, now_s, dt_ahead=0.0):
        """Predict target (pos_world, vel_world) forward by dt_ahead seconds."""
        est = self.kalman.state_at(now_s, dt_ahead=dt_ahead)
        if est is None:
            return None
        pos, vel, _ = est
        return pos, vel

    def status(self):
        t = self.last_track
        return {
            'profile': self.profile,
            'renderer_ok': self._renderer is not None,
            'fps': self.fps,
            'latency_ms': round(self.latency_s * 1000.0, 1),
            'frame_count': self.frame_count,
            'valid': t.valid,
            'raw_detections': t.raw_detections,
            'confidence': round(t.confidence, 3),
            'distance_m': round(t.distance_m, 3) if t.valid else None,
            'camera_config': self.cam_cfg['source'],
            'detector_config': self.det_cfg['source'],
            'weights_loaded': self.classifier.loaded,
            'weights_path': self.classifier.weights_path,
        }
