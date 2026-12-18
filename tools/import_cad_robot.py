"""Import local annotated GLB/glTF or STEP into an immutable RM Sim CAD package."""
import argparse
from collections import defaultdict
import json
from pathlib import Path
import re
import struct
import sys

import numpy as np

if __package__ in ('', None):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from arena import cad_package as package
from arena.cad_package import CORNERS, SIDES, check
from arena.cart import parse_vehicle
from tools.cad_sources import gltf_parts, step_parts

ROLES = {'CHASSIS', 'FRAME', 'TURRET_YAW', 'TURRET_PITCH', 'LIDAR_ODIN1', 'CAMERA_MAIN',
         *(f'{part}_{corner}' for part in ('WHEEL', 'STEER', 'CARRIER') for corner in CORNERS),
         *('ARMOR_' + side.upper() for side in SIDES)}
AXES = {'FLU': np.eye(3), 'Y_UP': np.array([[1., 0, 0], [0, 0, -1], [0, 1, 0]])}


def fields(v, allowed):
    check(type(v) is dict and v.keys() <= set(allowed), '旁注字段错误，请核对 cad-manifest.schema.json')
    return v


def number(value, lo, hi):
    check(type(value) in (float, int) and lo <= value <= hi, f'旁注数值范围为 [{lo}, {hi}]')
    return float(value)


def selectors(manifest):
    fields(manifest, 'schema id name axes units drive mass_kg roles density_kg_m3 suspension '
                     'radii_m spin_axes steer_corners controller'.split())
    check(manifest.get('schema', 'rm.cad-manifest.v1') == 'rm.cad-manifest.v1', '旁注版本不兼容')
    check(manifest.get('drive', 'omni') in package.DRIVES, '未知驱动拓扑')
    check(manifest.get('units', 'm') in ('m', 'mm') and manifest.get('axes', 'FLU') in AXES,
          '坐标系或单位无效')
    for key, names in [('roles', ROLES), ('density_kg_m3', ROLES | {'default'}),
                       ('radii_m', CORNERS), ('spin_axes', CORNERS)]:
        fields(manifest.get(key, {}), names)
    for density in manifest.get('density_kg_m3', {}).values():
        number(density, 1, 30000)
    for radius in manifest.get('radii_m', {}).values():
        number(radius, .015, .25)
    for vector in manifest.get('spin_axes', {}).values():
        check(type(vector) is list and len(vector) == 3, '轮轴需要三个数值')
        for component in vector:
            number(component, -1e6, 1e6)
    fields(manifest.get('suspension', {}), ('spring_n_per_m', 'damping_ns_per_m', 'preload_m', 'travel_m'))
    compiled = {}
    for role, rule in manifest.get('roles', {}).items():
        if isinstance(rule, str):
            check(rule, '部件名不可为空')
            compiled[role] = re.compile(re.escape(rule))
        elif isinstance(rule, dict) and set(rule) == {'regex'} and isinstance(rule['regex'], str):
            check(0 < len(rule['regex']) <= 256, '正则长度必须在 1 到 256 之间')
            compiled[role] = re.compile(rule['regex'])
        elif isinstance(rule, dict) and set(rule) == {'bbox_m'}:
            for point in rule['bbox_m']:
                for coordinate in point:
                    number(coordinate, -1e6, 1e6)
            box = np.asarray(rule['bbox_m'], dtype=float)
            check(box.shape == (2, 3) and np.isfinite(box).all() and (box[1] > box[0]).all(),
                  '选择框格式应为 [[xmin,ymin,zmin],[xmax,ymax,zmax]]')
            compiled[role] = box
        else:
            raise ValueError('部件映射需要原名、regex 或 bbox_m')
    return compiled


def _role(part, rules):
    center = (part.xyz.min(axis=0) + part.xyz.max(axis=0)) / 2
    matches = {name for name, box in rules.items() if isinstance(box, np.ndarray)
               and (box[0] <= center).all() and (center <= box[1]).all()}
    check(len(matches) <= 1, '部件落入多个选择框')
    for alias in part.names:
        if not alias:
            continue
        matches.update(name for name, rule in rules.items()
                       if isinstance(rule, re.Pattern) and rule.fullmatch(alias))
        if matches:
            check(len(matches) == 1, f'部件 {alias} 同时匹配了多个角色')
            return matches.pop()
        if alias.upper() in ROLES and alias.upper() not in rules:
            return alias.upper()
    return next(iter(matches), 'FIXED')


def _moments(part):
    """Exact B-rep or tetrahedron integration about a nearby reference origin.

    Tetrahedra use signed volumes, so shared internal faces cancel. Open or
    degenerate surfaces use their axis-aligned bounding solid as an estimate.
    """
    if part.solid and part.solid['volume_m3'] > 0:
        t = part.transform
        rot = t[:3, :3]
        return (part.solid['volume_m3'], rot @ part.solid['center_m'] + t[:3, 3],
                rot @ part.solid['inertia_m5'] @ rot.T)
    low, high = part.xyz.min(axis=0), part.xyz.max(axis=0)
    origin = (low+high)/2
    tri = (part.xyz - origin)[part.faces]
    normals = np.cross(tri[:, 1]-tri[:, 0], tri[:, 2]-tri[:, 0])
    dv = np.einsum('ij,ij->i', tri[:, 0], normals) / 6
    volume = dv.sum()
    if abs(volume) > 1e-12 and np.linalg.norm(normals.sum(axis=0)) <= 1e-6*np.abs(normals).sum():
        total = tri.sum(axis=1)
        com = dv @ total / (4*volume)
        second = (np.einsum('i,ij,ik->jk', dv, total, total)
                  + np.einsum('i,ilj,ilk->jk', dv, tri, tri)) / (20*volume)
        covariance = second - np.outer(com, com)
        if np.linalg.eigvalsh(covariance).min() > 0:
            return abs(volume), origin + com, abs(volume)*_inertia(covariance)
    size = np.maximum(high-low, .0001)
    return size.prod(), origin, size.prod()*_inertia(np.diag(size**2/12))


def _inertia(second):
    return np.eye(3)*np.trace(second) - second


def combine(moments):
    mass = sum(m for m, _, _ in moments)
    check(mass > 0, '部件质量为零')
    com = sum(m*p for m, p, _ in moments)/mass
    inertia = sum(i + m*_inertia(np.outer(p-com, p-com)) for m, p, i in moments)
    return dict(mass_kg=float(mass), com_m=com.tolist(), inertia_kg_m2=inertia.tolist())


def quat(transform):
    import mujoco as mj
    rotation = transform[:3, :3]
    rotation = rotation / np.linalg.norm(rotation, axis=0)
    check(np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-6)
          and np.linalg.det(rotation) > 0, '传感器坐标轴存在反射或剪切')
    q = np.empty(4)
    mj.mju_mat2Quat(q, rotation.ravel())
    return q.tolist()


def _merge(parts, pivot):
    arrays, triangles = [], []
    offset = 0
    for part in parts:
        arrays.append(part.xyz-pivot)
        triangles.append(part.faces.astype(np.int64)+offset)
        offset += len(part.xyz)
    return np.concatenate(arrays), np.concatenate(triangles)


def _bounds(parts, origin):
    xyz = np.concatenate([p.xyz for p in parts])
    lo, hi = xyz.min(axis=0), xyz.max(axis=0)
    return dict(center_m=((hi+lo)/2-origin).tolist(), half_m=((hi-lo)/2).tolist())


def _wheels(parts, options):
    marked = [c for c in CORNERS if parts.get('STEER_'+c)]
    drive = options.get('drive', 'mixed_swerve' if marked else 'omni')
    steering = options.get('steer_corners', marked or (['FL', 'RR'] if drive == 'mixed_swerve' else []))
    check(type(steering) is list and len(steering) == len(set(steering))
          and set(marked) <= set(steering) <= set(CORNERS), '舵轮角标错误')
    wheels = []
    for i, corner in enumerate(CORNERS):
        key = 'WHEEL_' + corner
        check(key in parts, '缺少标注 ' + key)
        geometry = _bounds(parts[key], np.zeros(3))
        hub = np.array(geometry['center_m'])
        radius = options.get('radii_m', {}).get(corner, geometry['half_m'][2])
        steer = corner in steering
        axis = ([0, 1, 0] if steer or drive == 'mecanum' else [(-1, 1)[i % 2], 1, 0])
        axis = np.array(options.get('spin_axes', {}).get(corner, axis), dtype=float)
        check(axis.shape == (3,) and np.isfinite(axis).all() and np.linalg.norm(axis) > 0,
              '错误的轮轴方向 ' + key)
        axis /= np.linalg.norm(axis)
        width = np.ptp(np.concatenate([p.xyz @ axis for p in parts[key]]))
        wheels.append(dict(corner=corner, hub_m=hub, radius_m=radius, width_m=float(width),
                           spin_axis=axis.tolist(), steer=steer))
    center = np.mean([w['hub_m'] for w in wheels], axis=0)
    center[2] -= np.mean([w['radius_m'] for w in wheels])
    for wheel in wheels:
        hub = wheel['hub_m'] - center
        wheel['level_delta_m'] = float(wheel['radius_m'] - hub[2])
        check(abs(wheel['level_delta_m']) <= .02, '各轮接地平面偏差超过 20 mm，请核对轮径和悬挂姿态')
        hub[2] = wheel['radius_m']
        wheel['hub_m'] = hub.tolist()
    return wheels, drive, center


def convert(source, options, controller=None):
    rules = selectors(options)
    robot_id = package.check_id(options.get('id', source.stem.lower()))
    suffix = source.suffix.lower()
    check(suffix in ('.glb', '.gltf', '.step', '.stp'), '需要 GLB、glTF、STEP 或 STP')
    step = suffix in ('.step', '.stp')
    check(not (step and options.get('units') == 'mm'), 'OCP 已将 STEP 单位转换到米，请省略 units')
    basis = AXES[options.get('axes', 'FLU')]
    scale = .001 if options.get('units') == 'mm' else 1.
    parts = defaultdict(list)
    for part in (step_parts if step else gltf_parts)(source):
        part.xyz = (part.xyz @ basis.T) * scale
        part.transform = part.transform.copy()
        part.transform[:3] = basis @ part.transform[:3]
        part.transform[:3, 3] *= scale
        role = _role(part, rules)
        if len(part.faces) or role in ('LIDAR_ODIN1', 'CAMERA_MAIN'):
            parts[role].append(part)
    missing = rules.keys() - parts.keys()
    check(not missing, '未匹配旁注角色 ' + ', '.join(sorted(missing)))
    frame = parts.get('CHASSIS', []) + parts.get('FRAME', [])
    check(frame, '需要 CHASSIS 或 FRAME 实体')
    wheels, drive, origin = _wheels(parts, options)
    groups, moments = defaultdict(list), defaultdict(list)
    density = options.get('density_kg_m3', {})
    for role, pieces in parts.items():
        group = 'Frame'
        if role.startswith(('WHEEL_', 'STEER_', 'CARRIER_')):
            idx = CORNERS.index(role.rsplit('_', 1)[1])
            group = ('Wheel' if role.startswith('WHEEL_') else 'Carrier') + str(idx)
        rho = density.get(role, density.get('default', 1000.))
        for part in pieces:
            if not len(part.faces):
                continue
            vol, pos, tensor = _moments(part)
            if group != 'Frame':
                delta = np.array([0., 0., wheels[idx]['level_delta_m']])
                part.xyz = part.xyz + delta
                pos = pos + delta
            groups[group].append(part)
            moments[group].append((vol*rho, pos-origin, tensor*rho))

    raw_mass = sum(m for items in moments.values() for m, _, _ in items)
    target = options.get('mass_kg', raw_mass if density else 16.)
    ratio = number(target, 6, 54) / raw_mass
    meshes, frame_mass, total = {}, [], []
    for group, items in moments.items():
        scaled = [(m*ratio, p, i*ratio) for m, p, i in items]
        total.extend(scaled)
        if group == 'Frame':
            pivot = origin
            frame_mass = scaled
        else:
            wheel = wheels[int(group[-1])]
            wheel['mass_kg'] = wheel.get('mass_kg', 0.) + float(sum(m for m, _, _ in scaled))
            pivot = origin + wheel['hub_m']
        meshes[group] = _merge(groups[group], pivot)
    chassis = combine(frame_mass)
    glb = package.make_glb(wheels, meshes)
    suspension = dict(spring_n_per_m=3400., damping_ns_per_m=116., travel_m=.04)
    suspension.update(options.get('suspension', {}))
    spring = number(suspension['spring_n_per_m'], 1500, 8000)
    suspension.setdefault('preload_m', chassis['mass_kg'] * 9.81 / (4*spring))
    mechanical = dict(name=options.get('name', robot_id[:24]), chassis_mass_kg=chassis['mass_kg'],
                      spring_n_per_m=spring, damping_ns_per_m=suspension['damping_ns_per_m'])
    config = parse_vehicle(mechanical).as_dict()
    sha = {'source': package.digest(source.read_bytes()), 'model.glb': package.digest(glb)}
    plates = [dict(side=side, **_bounds(parts[key], origin)) for side in SIDES
              if (key := 'ARMOR_' + side.upper()) in parts]
    sensors = {}
    for key in ('LIDAR_ODIN1', 'CAMERA_MAIN'):
        if key in parts:
            transform = parts[key][0].transform
            sensors[key] = dict(pos_m=(transform[:3, 3]-origin).tolist(), quat_wxyz=quat(transform))
    model = dict(schema='rm.cad.v1', id=robot_id, name=config['name'], drive=drive, **combine(total),
                 chassis=chassis, wheels=wheels, collision_boxes=[_bounds(frame, origin)],
                 armor=plates, sensors=sensors, suspension=suspension, vehicle=config, sha256=sha)
    return bind(model, glb, controller) if controller is not None else (model, glb, None)


def bind(model, glb, controller, *, units=(), includes=()):
    """Keep CAD-derived mechanics when attaching a controller or prebuilt bundle."""
    from tools.rmsim_cli import build
    package.validate_package(model, glb)
    config = model['vehicle']
    bundle = build(controller, vehicle=config if not controller.name.endswith('.rmcar.json') else None,
                   units=units, includes=includes)
    mechanical = {k: config[k] for k in ('name', 'chassis_mass_kg', 'spring_n_per_m', 'damping_ns_per_m')}
    bundle['vehicle'] = parse_vehicle({**bundle['vehicle'], **mechanical}).as_dict()
    sha = {**model['sha256'], 'controller.rmcar.json': package.digest(package.canonical(bundle))}
    return dict(model, vehicle=bundle['vehicle'], sha256=sha), glb, bundle


def main(argv=None):
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('source', type=Path)
    cli.add_argument('--id', help='Immutable lower-case robot identifier')
    cli.add_argument('--manifest', type=Path, help='Local annotation sidecar')
    cli.add_argument('--controller', type=Path, help='Trusted local source, .wasm or .rmcar.json')
    cli.add_argument('--output-root', type=Path, help='Parent directory of the package')
    args = cli.parse_args(argv)
    try:
        options = json.loads(args.manifest.read_bytes()) if args.manifest else {}
        check(type(options) is dict, '旁注需要 JSON 对象')
        if args.id:
            options['id'] = args.id
        controller = args.controller
        if 'controller' in options:
            check(type(options['controller']) is str and options['controller'], 'controller 需要文件名')
            controller = controller or args.manifest.parent / options['controller']
        model, glb, bundle = convert(args.source, options, controller)
        folder = package.register(model, glb, bundle, root=args.output_root)
    except (OSError, KeyError, IndexError, TypeError, ValueError, OverflowError, RecursionError,
            np.linalg.LinAlgError, struct.error, re.error, RuntimeError) as exc:
        cli.error(str(exc))
    print(folder)


if __name__ == '__main__':
    main()
