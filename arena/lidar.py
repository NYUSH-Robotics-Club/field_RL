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
from time import monotonic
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


def _parallel(lanes, cast):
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


@lru_cache(maxsize=12)
def _ray_model(assets, capacity):
    # Ray-only slots must have no static collision BVH at their placeholder poses.
    slots = '<geom type="box" size=".01 .01 .01" contype="0" conaffinity="0"/>' * capacity
    return mj.MjModel.from_xml_string(
        f'<mujoco><size memory="1M"/><asset>{assets}</asset><worldbody>{slots}</worldbody></mujoco>')


class _RayTiles:
    """Cull by bounding sphere before running the same MuJoCo intersections."""

    def __init__(self, assets, model, directions):
        self.assets = assets
        self.scratch = [{} for _ in range(_LANES)]
        # Split 180 rows by 240 columns into 24 tiles. A wide horizontal
        # strip puts most work on the one lane containing the horizon.
        rows, cols = 30, 60
        grid = np.arange(len(directions)).reshape(180//rows, rows, 240//cols, cols)
        self.indices = grid.transpose(0, 2, 1, 3).reshape(-1, rows*cols)
        # Use an actual ray as each cone axis, so the world-space rotation is
        # already available in the batch. Enclose every ray, including corners.
        self.centers = self.indices[:, (rows//2)*cols + cols//2]
        dot = np.einsum('ijk,ik->ij', directions[self.indices], directions[self.centers])
        self.cos = dot.min(axis=1)[:, None].clip(0., 1.)
        self.sin = np.sqrt(1. - self.cos**2)
        alpha = model.geom_rgba[:, 3].copy()
        material = model.geom_matid >= 0
        alpha[material] = model.mat_rgba[model.geom_matid[material], 3]
        self.visible = alpha > 0
        self.ids = np.empty(self.indices.shape, np.int32)
        self.dist = np.empty(self.indices.shape)

    def cast(self, model, data, origin, vec, groups, ids, dist, far):
        mj.mj_fwdPosition(model, data)
        rays = vec.reshape(-1, 3)
        offset = data.geom_xpos - origin
        along = rays[self.centers] @ offset.T
        side = np.sqrt(np.maximum(0., (offset*offset).sum(axis=1) - along**2))
        radius = model.geom_rbound + 1e-6
        # Reject only spheres entirely behind the eye or outside a cone wall.
        keep = (along >= -radius) & (side*self.cos - along*self.sin <= radius)
        keep &= self.visible & (model.geom_group == 0)
        batches = np.take(rays, self.indices, axis=0)

        def cast_lane(lane):
            cache = self.scratch[lane]
            for tile in range(lane, len(batches), _LANES):
                selected = np.flatnonzero(keep[tile])
                n = len(selected)
                capacity = max(16, 1 << (n-1).bit_length())
                if capacity not in cache:
                    m = copy(_ray_model(self.assets, capacity))
                    cache[capacity] = m, mj.MjData(m)
                m, d = cache[capacity]
                # These models are ray-only. Copy exact shape definitions and
                # world transforms in original tie-break order. Mask spare slots.
                m.geom_group[:n], m.geom_group[n:] = 0, 1
                for field in ('geom_type', 'geom_size', 'geom_dataid', 'geom_rbound', 'geom_aabb'):
                    getattr(m, field)[:n] = getattr(model, field)[selected]
                d.geom_xpos[:n] = data.geom_xpos[selected]
                d.geom_xmat[:n] = data.geom_xmat[selected]
                mj.mj_multiRay(m, d, origin, batches[tile].ravel(), groups, True, -1,
                               self.ids[tile], self.dist[tile], None, len(batches[tile]), far)

        _parallel(_LANES, cast_lane)
        # Only hit/miss is consumed outside the scanner.
        ids[self.indices] = self.ids
        dist[self.indices] = self.dist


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
    if key == 'odin1' and vehicle.startswith('custom:'):
        from .cad_package import load
        mount = load(vehicle[7:])['sensors'].get('LIDAR_ODIN1')
        if mount:
            # Match mju_euler2Quat(..., 'XYZ') for display and manual scans.
            r = _rotation(np.array(mount['quat_wxyz'], dtype=float))
            horizontal = math.hypot(r[0, 0], r[1, 0])
            roll = math.atan2(r[2, 1], r[2, 2]) if horizontal > 1e-9 else 0.
            yaw = (math.atan2(r[1, 0], r[0, 0]) if horizontal > 1e-9
                   else math.atan2(-r[0, 1], r[1, 1]))
            p.update(mount_m=mount['pos_m'], rpy_deg=list(map(math.degrees,
                     (roll, math.atan2(-r[2, 0], horizontal), yaw))))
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
        self.peak_scan = 0.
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
            self._tiles = None
            assets = terrain.ray_assets(world.model)
            if (assets and native and profile_id == 'odin1' and ray_table is None
                    and hfov is None and vfov is None and bottom_deg is None
                    and (self.width, self.height) == (240, 180)):
                template = _ray_model(assets, 16)
                if (np.array_equal(template.mesh_vert, self.model.mesh_vert)
                        and np.array_equal(template.mesh_face, self.model.mesh_face)):
                    self._tiles = _RayTiles(assets, self.model, self.directions)
        elif not accelerated:
            self.model = _static_model(self.field)
            self.data = mj.MjData(self.model)
            mj.mj_forward(self.model, self.data)
        self._lock = Lock()

    def _cast_live(self, origin, vec, ids, dist, far):
        if self._tiles is not None:
            self._tiles.cast(self.model, self.data, origin, vec, self._groups, ids, dist, far)
            return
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

        _parallel(lanes, cast)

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
        start = monotonic()
        points = self._scan(seat, self.world.tick*PERIOD, pose[:3], pose[3:],
                            False, False, local=True)
        self.peak_scan = max(self.peak_scan, monotonic() - start)
        return points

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
