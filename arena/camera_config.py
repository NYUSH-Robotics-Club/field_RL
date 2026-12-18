"""Read a simulation camera preset without a renderer, camera driver or global cache."""
from collections.abc import Mapping
from copy import deepcopy
import json
from math import isfinite
import os
from pathlib import Path

DEFAULT_PATH = Path(__file__).resolve().parents[1] / 'profiles' / 'camera-hikvision.json'


def _merge(config, values):
    if not isinstance(values, Mapping):
        raise ValueError('Expected a camera configuration mapping')
    for key, value in values.items():
        if key not in config:
            raise ValueError(f'Unknown camera setting {key}')
        if isinstance(config[key], dict):
            _merge(config[key], value)
        else:
            config[key] = deepcopy(value)


def _number(value):
    if type(value) not in (int, float) or not isfinite(value):
        raise ValueError('Camera parameters must be finite numbers')
    return value


def load_camera_config(path=None, profile='sentry', *, overrides=None):
    """Reload on every call. A mapping in place of path overlays the selected file."""
    if isinstance(path, Mapping):
        if overrides is not None:
            raise ValueError('Supply overrides only once')
        path, overrides = None, path
    source = Path(path or os.getenv('RM_CAMERA_CONFIG') or DEFAULT_PATH).expanduser().resolve()
    config = json.loads(source.read_text(encoding='utf8'))
    if not isinstance(config, dict):
        raise ValueError('Expected a camera configuration object')
    if overrides is not None:
        _merge(config, overrides)
    try:
        # Imported mounts are already baked into the MJCF camera. The
        # optional correction is relative to that frame, like built-in mounts.
        if profile.startswith('custom:'):
            config['mounts'].setdefault(profile, dict(translation_m=[0, 0, 0], rpy_deg=[0, 0, 0]))
        mount = config['mounts'][profile]
        for name in ('translation_m', 'rpy_deg'):
            vector = mount[name]
            if not isinstance(vector, list) or len(vector) != 3:
                raise ValueError(f'Expected three values for {name}')
            for v in vector:
                _number(v)
        for dim in ('width', 'height'):
            if type(config[dim]) is not int or config[dim] <= 0:
                raise ValueError(f'Invalid camera {dim}')
        lens = config['intrinsics']
        for axis, dim in [('x', 'width'), ('y', 'height')]:
            if _number(lens['f'+axis]) <= 0 or not 0 <= _number(lens['c'+axis]) < config[dim]:
                raise ValueError('Invalid camera intrinsics')
        for key in ('k1', 'k2', 'p1', 'p2', 'k3'):
            _number(config['distortion'][key])
        if _number(config['fps']) <= 0 or _number(config['latency_ms']) < 0:
            raise ValueError('Invalid camera timing')
        for key in ('pixel_std', 'range_std_m'):
            if _number(config['noise'][key]) < 0:
                raise ValueError(f'Invalid {key}')
    except (KeyError, TypeError, OverflowError) as exc:
        raise ValueError(f'Invalid camera configuration for {profile} in {source}: {exc}') from exc
    return dict(config, profile=profile, mount=mount, source=str(source))
