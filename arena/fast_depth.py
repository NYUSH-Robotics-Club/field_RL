"""Optional Embree backend for static field ranging. Inputs are world-space metres."""
from functools import lru_cache
from hashlib import sha256
import json
from pathlib import Path
import struct
from threading import Lock

import numpy as np

_FIELDS = Path(__file__).resolve().parents[1] / 'fields'
_BUILD = Lock()


@lru_cache(maxsize=3)
def _scene(field):
    # Read only the verified, untransformed Z-up triangle batches written by
    # tools/build_fields.py. No vehicle geometry or arbitrary asset paths.
    from embreex.mesh_construction import TriangleMesh
    from embreex.rtcore_scene import EmbreeScene

    manifest = json.loads((_FIELDS / 'manifest.json').read_text(encoding='utf-8'))
    if field == 'uc':
        field = 'uc-source'
    raw = (_FIELDS / f'{field}.glb').read_bytes()
    if sha256(raw).hexdigest() != manifest[field]['file_sha256']:
        raise ValueError(f'Unexpected terrain checksum for {field}')
    size = struct.unpack_from('<I', raw, 12)[0]
    doc = json.loads(raw[20:20+size])

    def batch(index, dtype):
        acc = doc['accessors'][index]
        view = doc['bufferViews'][acc['bufferView']]
        start = 28 + size + view['byteOffset']
        return np.frombuffer(raw, dtype, view['byteLength']//4, start).reshape(-1, 3)

    scene = EmbreeScene()
    meshes = []
    for obj in doc['meshes']:
        if obj['name'].startswith('TrainingPaint_'):
            continue
        primitive = obj['primitives'][0]
        vertices = batch(primitive['attributes']['POSITION'], '<f4')
        indices = batch(primitive['indices'], '<i4')
        if indices.min() < 0 or indices.max() >= len(vertices):
            raise ValueError('Invalid triangle indices')
        meshes.append(TriangleMesh(scene, vertices, indices))
    # Retain geometry wrappers and serialize access to each lazily committed scene.
    return scene, meshes, Lock()


def distances(field, origin, directions):
    """Return nearest radial distances as float64, with inf for no return."""
    if field not in ('uc', 'ul3', 'ul1'):
        raise ValueError('Unknown terrain')
    point = np.asarray(origin, dtype=np.float32)
    vec = np.asarray(directions, dtype=np.float64)
    if point.shape != (3,) or not np.isfinite(point).all():
        raise ValueError('Expected one finite xyz origin')
    if vec.ndim != 2 or vec.shape[1] != 3:
        raise ValueError('Expected N by 3 directions')
    if not len(vec):
        return np.empty(0)
    lengths = np.linalg.norm(vec, axis=1)
    if not np.isfinite(lengths).all() or np.any(lengths == 0):
        raise ValueError('Expected finite nonzero directions')
    rays = np.ascontiguousarray(vec/lengths[:, None], dtype=np.float32)
    origins = np.broadcast_to(point, rays.shape).copy()
    with _BUILD:
        scene, _, lock = _scene(field)
    with lock:
        result = scene.run(origins, rays, query='DISTANCE').astype(np.float64)
    # embreex 4.4 returns the untouched 1e37 far bound for misses.
    result[result >= 1e36] = np.inf
    return result
