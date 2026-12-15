"""Read-only, CPU-based terrain and optional live scans. No device I/O.

+X forward, +Y left, +Z up. Quaternions are wxyz. See docs/lidar.md.
"""
from concurrent.futures import ThreadPoolExecutor, wait
from copy import copy, deepcopy
from functools import lru_cache
import json
import math
import os
from pathlib import Path
from threading import Lock
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np

from . import terrain
from .world import FIELDS, PERIOD


_DIR = Path(__file__).resolve().parents[1] / 'profiles' / 'lidar'
_IDS = ('odin1', 'odin1-lite', 'mid360')

# Share a bounded pool across rooms. The calling thread casts one slice too.
_LANES = min(6, os.cpu_count() or 1)
_POOL = ThreadPoolExecutor(max_workers=max(1, _LANES - 1), thread_name_prefix='lidar')


def _vector(value, length):
    a = np.asarray(value, dtype=float)
    if a.shape != (length,) or not np.isfinite(a).all():
        raise ValueError(f'Expected {length} finite numbers')
    return a


def _validate(p):
    if not (all(type(p[k]) in (int, float) and math.isfinite(p[k])
                for k in ('hfov', 'vfov', 'bottom_deg', 'min_m', 'max_m'))
            and 0 < p['hfov'] <= 360 and 0 < p['vfov'] <= 180
            and -90 <= p['bottom_deg'] <= 90-p['vfov']
            and 0 < p['min_m'] < p['max_m'] <= 100
            and 0 <= p['sigma_m'] <= 1 and 0 < p['hz'] <= 100):
        raise ValueError('Invalid range, field of view or rate')
    _vector(p['mount_m'], 3)
    _vector(p['rpy_deg'], 3)
    for grid in ([p['width'], p['height']], p['native_grid']):
        if grid is not None and (len(grid) != 2 or
                not all(type(v) is int and 0 < v <= 512 for v in grid)
                or math.prod(grid) > 43200):
            raise ValueError('Invalid grid')


@lru_cache(maxsize=2*len(_IDS))
def _profile(key, vehicle):
    if key not in _IDS:
        raise ValueError('Unknown lidar profile')
    p = json.loads((_DIR / f'{key}.json').read_text(encoding='utf8'))
    if key == 'odin1' and vehicle == 'sentry':
        from .sentry import definition
        mount = definition()['odin1']
        p.update(mount_m=mount['mount_m'], rpy_deg=mount['rpy_deg'])
    _validate(p)
    return dict(p, id=key, rays=p['width']*p['height'])


def profiles(vehicle='sample'):
    """Return independent copies of the bundled preview parameters."""
    return [deepcopy(_profile(key, vehicle)) for key in _IDS]


@lru_cache(maxsize=len(FIELDS))
def _static_model(field):
    if field != 'uc':
        return terrain.build(field, '')
    # Keep UC's visible meshes, skipping the 56k invisible contact proxies.
    # Even masked proxies add work to each ray. Never alter the cached source.
    xml, assets = terrain._championship_assets()
    root = ET.fromstring(xml)
    for parent in (root, root.find('worldbody')):
        for node in parent.findall('include'):
            if not node.get('file').startswith('visual_'):
                parent.remove(node)
    visible = {k: v for k, v in assets.items() if 'visual_' in k}
    return mj.MjModel.from_xml_string(ET.tostring(root, encoding='unicode'), assets=visible)


def _directions(profile, width, height):
    # Uniform angular cell centres, ordered from top left to bottom right.
    az = np.deg2rad(profile['hfov']*(.5 - (np.arange(width)+.5)/width))
    el = np.deg2rad(profile['bottom_deg'] + profile['vfov']*(1 - (np.arange(height)+.5)/height))
    a, e = np.meshgrid(az, el)
    return np.stack((np.cos(a)*np.cos(e), np.sin(a)*np.cos(e), np.sin(e)), axis=-1).reshape(-1, 3)


def _calibrated(table, width, height):
    vectors = np.asarray(table, dtype=float)
    if vectors.shape != (height, width, 3):
        raise ValueError('Expected a [height, width, 3] calibration grid')
    norm = np.linalg.norm(vectors, axis=2, keepdims=True)
    if not np.isfinite(norm).all() or np.any(norm < 1e-9):
        raise ValueError('Invalid calibration direction')
    return np.ascontiguousarray((vectors/norm).reshape(-1, 3))


def _rotation(q):
    matrix = np.empty(9)
    mj.mju_quat2Mat(matrix, q)
    return matrix.reshape(3, 3)


class Scanner:
    """Owns its own MjData. Pass a field name for snapshot scans or a local World."""

    def __init__(self, world, profile_id='odin1', *, native=False, noise=True,
                 mount_m=None, rpy_deg=None, ray_table=None, accelerated=False,
                 live=False, hfov=None, vfov=None, bottom_deg=None,
                 min_m=None, max_m=None, width=None, height=None, vehicle='sample'):
        self.world = None if isinstance(world, str) else world
        self.field = world if self.world is None else world.field
        self.live = live
        if self.world is not None:
            vehicle = world.profile
        if live and (accelerated or self.world is None or self.field != 'ul3'
                     or vehicle not in ('sample', 'sentry')):
            raise ValueError('Live scans require a local UL3 sample or sentry world and MuJoCo')
        self.seats = len(world.carts) if live else len(terrain.spawns(self.field))
        self.profile = p = deepcopy(_profile(profile_id, vehicle))
        if live and vehicle == 'sentry' and profile_id == 'odin1':
            mount = world.default['odin1']
            p.update(mount_m=mount['mount_m'], rpy_deg=mount['rpy_deg'])
        if native and not p['native_grid']:
            raise ValueError('No native rectangular grid for this profile')
        if native and (width is not None or height is not None):
            raise ValueError('Choose native or custom density')
        if native:
            p['width'], p['height'] = p['native_grid']
        for key, value in dict(hfov=hfov, vfov=vfov, bottom_deg=bottom_deg,
                               min_m=min_m, max_m=max_m, width=width, height=height).items():
            if value is not None:
                p[key] = value
        _validate(p)
        self.width, self.height = p['width'], p['height']
        p['rays'] = self.width * self.height
        self.sigma = p['sigma_m'] if noise else 0.
        self.offset = _vector(p['mount_m'] if mount_m is None else mount_m, 3).copy()
        angles = _vector(p['rpy_deg'] if rpy_deg is None else rpy_deg, 3)
        self.mount_q = np.empty(4)
        mj.mju_euler2Quat(self.mount_q, np.deg2rad(angles), 'XYZ')
        self.directions = (_directions(p, self.width, self.height) if ray_table is None else
                           _calibrated(ray_table, self.width, self.height))
        self.accelerated = accelerated
        if live:
            # bodyexclude alone leaves the rotating wheel bodies in the beam.
            # Use private groups to mask the entire free-joint subtree.
            self.model = copy(world.model)
            self.data = mj.MjData(self.model)
            self._roots = self.model.body_rootid[self.model.geom_bodyid]
            self._groups = np.zeros(mj.mjNGROUP, dtype=np.uint8)
            self._groups[0] = 1
            self._scratch = []
        elif not accelerated:
            self.model = _static_model(self.field)
            self.data = mj.MjData(self.model)
            mj.mj_forward(self.model, self.data)
        self._lock = Lock()

    def _cast_live(self, origin, vec, ids, dist, far):
        # mj_multiRay uses the mjData stack. Each lane needs private scratch,
        # while the scanner lock keeps the masked model and pose immutable.
        n = len(ids)
        lanes = max(1, min(_LANES, n // 7200))
        if not self._scratch:
            self._scratch = [self.data] + [mj.MjData(self.model) for _ in range(lanes - 1)]
        for data in self._scratch[1:]:
            data.qpos[:] = self.data.qpos

        def cast(i):
            data = self._scratch[i]
            mj.mj_fwdPosition(self.model, data)
            a, b = i*n//lanes, (i+1)*n//lanes
            mj.mj_multiRay(self.model, data, origin, vec[3*a:3*b], self._groups, True, -1,
                           ids[a:b], dist[a:b], None, b-a, far)

        pending = []
        try:
            for i in range(1, lanes):
                pending.append(_POOL.submit(cast, i))
            cast(0)
        finally:
            # Even on failure no worker may outlive the scanner lock.
            wait(pending)
        for task in pending:
            task.result()

    def _check(self, seat):
        if type(seat) is not int or not 0 <= seat < self.seats:
            raise ValueError('Invalid lidar seat')

    def scan(self, seat, *, organized=False, for_mapping=False):
        """Read a local World. Mapping uses live NumPy points without JSON packing."""
        self._check(seat)
        if self.world is None:
            raise ValueError('Use scan_pose for detached snapshots')
        if for_mapping and (not self.live or organized):
            raise ValueError('Mapping requires a live unorganized scan')
        a = self.world.carts[seat].qpos_adr
        pose = self.world.data.qpos[a:a+7].copy()
        return self._scan(seat, self.world.tick*PERIOD, pose[:3], pose[3:], organized, False, for_mapping)

    def scan_local(self, seat) -> np.ndarray:
        """Live first returns only. Metres from the lens in chassis FLU axes."""
        self._check(seat)
        if not self.live:
            raise ValueError('Local scan requires a live scanner')
        a = self.world.carts[seat].qpos_adr
        pose = self.world.data.qpos[a:a+7].copy()
        return self._scan(seat, self.world.tick*PERIOD, pose[:3], pose[3:],
                          False, False, local=True)

    def scan_pose(self, seat, t, p, q, *, organized=False, binary=False):
        """Return JSON-ready first returns from static geometry, given one vehicle pose."""
        if self.live:
            raise ValueError('Live scans need a complete world. Use scan(seat)')
        self._check(seat)
        return self._scan(seat, t, p, q, organized, binary)

    def _scan(self, seat, t, p, q, organized, binary, for_mapping=False, *, local=False):
        if not math.isfinite(t) or t < 0:
            raise ValueError('Expected simulation seconds')
        q = _vector(q, 4)
        norm = np.linalg.norm(q)
        if not .99 <= norm <= 1.01:
            raise ValueError('Expected unit quaternion')
        q = q/norm
        origin = _vector(p, 3) + _rotation(q) @ self.offset
        sensor_q = np.empty(4)
        mj.mju_mulQuat(sensor_q, q, self.mount_q)
        vec = (self.directions @ _rotation(sensor_q).T).ravel()
        n = len(self.directions)
        spec = self.profile
        near, far = spec['min_m'], spec['max_m']
        if self.accelerated:
            from .fast_depth import distances
            dist = distances(self.field, origin, vec.reshape(-1,3))
            valid = (dist >= near) & (dist <= far)
        else:
            ids, dist = np.empty(n, np.int32), np.empty(n)
            with self._lock:
                if self.live:
                    self.model.geom_group[:] = self._roots == self.world.carts[seat].body_id
                    self.data.qpos[:] = self.world.data.qpos
                    self._cast_live(origin, vec, ids, dist, far)
                else:
                    mj.mj_multiRay(self.model, self.data, origin, vec, None, True, -1,
                                   ids, dist, None, n, far)
            valid = (ids >= 0) & (dist >= near) & (dist <= far)
        frame = math.floor(t * spec['hz'] + 1e-9)
        if self.sigma:
            # Per-ray noise is reproducible across replays and independent of request order.
            rng = np.random.default_rng([frame, seat, _IDS.index(spec['id'])])
            dist += rng.normal(0., self.sigma, size=n)
            valid &= (dist >= near) & (dist <= far)
        if local:
            # Branch before assembling metadata or projecting endpoints.
            xyz = (self.directions[valid] * dist[valid, None]) @ _rotation(self.mount_q).T
            xyz.flags.writeable = False
            return xyz
        result = dict(profile=spec['id'], field=self.field, seat=seat, t=float(t), frame=frame,
                      origin=origin.tolist(), q=sensor_q.tolist(), rays=n, count=int(valid.sum()),
                      width=self.width, height=self.height)
        if binary:
            if far > 65.535:
                raise ValueError('uint16 radial range exceeded')
            result.update(hfov=spec['hfov'], vfov=spec['vfov'], bottom_deg=spec['bottom_deg'])
            return result, np.rint(1000*np.where(valid, dist, 0)).astype('<u2').tobytes()
        if self.live:
            indices = np.flatnonzero(valid)
            points = origin + vec.reshape(-1, 3)[indices] * dist[indices, None]
            if for_mapping:
                return dict(result, ray_index=indices, world_xyz=points)
            # Aligned compact arrays, without object identities or associations.
            result.update(ray_index=indices.tolist(), range_m=dist[indices].tolist(),
                          world_xyz=points.tolist())
        xyz = self.directions[valid] * dist[valid, None]
        result['xyz'] = xyz.round(5).ravel().tolist()
        if organized:
            # Radial depth, not distance along the forward axis. 0 means no return.
            result['range_mm'] = np.rint(1000*np.where(valid, dist, 0)).astype(np.int32).tolist()
        return result
