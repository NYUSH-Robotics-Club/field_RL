"""Data-only, immutable CAD packages shared by the importer and room.

The network boundary accepts only the small GLB dialect produced here. Original
CAD, general glTF, paths, XML, scripts and sidecar selectors never cross it.
"""
import hashlib
import json
import os
from pathlib import Path
import re
import struct
from tempfile import TemporaryDirectory

import numpy as np

from .cart import parse_vehicle

ROOT = Path(os.environ.get('RMSIM_CUSTOM_ROOT') or Path(__file__).resolve().parents[1] / 'local-models' / 'custom')
MAX_GLB = 16 * 1024 * 1024
CORNERS = ('FR', 'FL', 'RL', 'RR')
SIDES = ('front', 'right', 'rear', 'left')
DRIVES = ('omni', 'mecanum', 'mixed_swerve')
NODES = ('Frame', *(f'Wheel{i}' for i in range(4)), *(f'Carrier{i}' for i in range(4)))


def check(condition, message):
    if not condition:
        raise ValueError(message)


def check_id(value):
    check(type(value) is str and re.fullmatch('[a-z0-9][a-z0-9_-]{0,31}', value)
          and not re.fullmatch('con|prn|aux|nul|(?:com|lpt)[0-9]', value), '非法 CAD 车型 ID')
    return value


def canonical(data):
    return (json.dumps(data, sort_keys=True, ensure_ascii=False, allow_nan=False,
                       separators=(',', ':')) + '\n').encode()


def digest(blob):
    return hashlib.sha256(blob).hexdigest()


def make_glb(wheels, meshes):
    """Build the closed, untextured FLU subset. Index/position arrays are little endian."""
    blob = bytearray()
    nodes, objects, views, accessors = [], [], [], []

    def append(array, target, **fields):
        views.append(dict(buffer=0, byteOffset=len(blob), byteLength=array.nbytes, target=target))
        blob.extend(array.tobytes())
        accessors.append(dict(bufferView=len(views)-1, count=len(array), **fields))
        return len(accessors)-1

    for name in NODES:
        node = dict(name=name)
        nodes.append(node)
        if name != 'Frame':
            wheel = wheels[int(name[-1])]
            # Browser JSON round-trips map 0.0 / -0.0 to 0. Canonicalize the
            # numeric spelling before comparing the re-encoded binary.
            node['translation'] = [float(x) or 0.0 for x in wheel['hub_m']]
            if name.startswith('Wheel'):
                node['extras'] = dict(spin_axis=[float(x) or 0.0 for x in wheel['spin_axis']])
        if name not in meshes:
            check(name.startswith('Carrier'), '缺少结构件或轮组 ' + name)
            continue
        vertices, faces = meshes[name]
        xyz = np.asarray(vertices, dtype='<f4')
        indices = np.asarray(faces, dtype='<u4').reshape(-1)
        check(xyz.ndim == 2 and xyz.shape[1] == 3 and len(xyz) >= 3 and np.all(np.abs(xyz) <= 3)
              and len(indices) >= 3 and len(indices) % 3 == 0 and indices.max() < len(xyz),
              '无效的三角网格 ' + name)
        pos = append(xyz, 34962, type='VEC3', componentType=5126,
                     min=xyz.min(axis=0).tolist(), max=xyz.max(axis=0).tolist())
        idx = append(indices, 34963, type='SCALAR', componentType=5125)
        node['mesh'] = len(objects)
        objects.append(dict(primitives=[dict(attributes=dict(POSITION=pos), indices=idx)]))
    doc = dict(asset=dict(version='2.0'), scene=0, scenes=[dict(nodes=list(range(len(nodes))))],
               nodes=nodes, meshes=objects, accessors=accessors, bufferViews=views,
               buffers=[dict(byteLength=len(blob))])
    raw = canonical(doc)
    raw += b' ' * (-len(raw) % 4)
    return (struct.pack('<4sIII4s', b'glTF', 2, 28 + len(raw) + len(blob), len(raw), b'JSON')
            + raw + struct.pack('<I4s', len(blob), b'BIN\0') + blob)


def _check_glb(wheels, glb):
    # Extract only consecutive, tightly packed ranges. Re-encoding and comparing
    # every byte also excludes URI, extension, accessor/stride and scene tricks.
    check(type(glb) is bytes and 28 <= len(glb) <= MAX_GLB, 'GLB 文件长度无效')
    length, = struct.unpack_from('<I', glb, 12)
    check(length < 32768 and 28 + length <= len(glb), 'GLB 元数据无效')
    doc = json.loads(glb[20:20 + length])
    check(len(doc['nodes']) == len(NODES), 'GLB 节点数量无效')
    meshes = {}
    offset = 28 + length
    for name, node in zip(NODES, doc['nodes']):
        if 'mesh' not in node:
            continue
        arrays = []
        for dtype, stride in (('<f4', 12), ('<u4', 4)):
            n = doc['bufferViews'][2 * len(meshes) + len(arrays)]['byteLength']
            check(type(n) is int and n > 0 and n % stride == 0 and offset + n <= len(glb),
                  'GLB 数据块长度无效')
            arrays.append(np.frombuffer(glb, dtype=dtype, count=n//4, offset=offset))
            offset += n
        meshes[name] = arrays[0].reshape(-1, 3), arrays[1]
    check(make_glb(wheels, meshes) == glb, '仅接受本工具导出的完整自包含 GLB')


def _keys(obj, keys):
    check(type(obj) is dict and set(obj) == set(keys.split()), 'CAD 数据字段错误，应为 ' + keys)


def _number(v, low, high):
    check(type(v) in (float, int) and low <= v <= high, f'CAD 参数必须在 [{low}, {high}] 之间')
    return v


def _vector(v, n=3, low=-2, high=2):
    check(type(v) is list and len(v) == n, 'CAD 向量维数错误')
    return np.array([_number(x, low, high) for x in v], dtype=float)


def _inertia(data):
    rows = data['inertia_kg_m2']
    check(type(rows) is list and len(rows) == 3, '惯量张量维数错误')
    tensor = np.array([_vector(row, low=-50, high=50) for row in rows])
    eigen = np.linalg.eigvalsh(tensor)
    check(np.allclose(tensor, tensor.T, atol=1e-10) and eigen[0] > 1e-7
          and eigen[2] < eigen[0] + eigen[1], '惯量张量必须正定且满足三角不等式')
    return eigen.tolist()


def _box(box):
    center = _vector(box['center_m'])
    half = _vector(box['half_m'], low=1e-5, high=1)
    check(center[2] > half[2], '车体触地，请检查离地间隙')
    return center, half


def _validate(model, glb, controller):
    _keys(model, 'schema id name drive mass_kg com_m inertia_kg_m2 chassis wheels collision_boxes '
                 'armor sensors suspension vehicle sha256')
    check(model['schema'] == 'rm.cad.v1' and model['drive'] in DRIVES, '无效的 CAD 包或驱动类型')
    check_id(model['id'])
    cfg = parse_vehicle(model['vehicle'])
    check(cfg.name == model['name'] and model['vehicle'] == cfg.as_dict(), '底盘配置不完整')
    chassis = model['chassis']
    _keys(chassis, 'mass_kg com_m inertia_kg_m2')
    mass = _number(chassis['mass_kg'], 6, 30)
    check(mass == cfg.chassis_mass_kg, '簧载质量不匹配')
    _vector(chassis['com_m'])
    eigen = _inertia(model)
    _inertia(chassis)
    suspension = model['suspension']
    _keys(suspension, 'spring_n_per_m damping_ns_per_m travel_m preload_m')
    spring = _number(suspension['spring_n_per_m'], 1500, 8000)
    damping = _number(suspension['damping_ns_per_m'], 30, 400)
    check(spring == cfg.spring_n_per_m and damping == cfg.damping_ns_per_m, '悬挂参数与底盘不一致')
    travel = _number(suspension['travel_m'], .002, .15)
    preload = _number(suspension['preload_m'], 0, .1)
    sag = mass * 9.81 / (4 * spring) - preload
    check(abs(sag) < travel, '静载超出悬挂行程')
    boxes = model['collision_boxes']
    check(type(boxes) is list and 1 <= len(boxes) <= 24, '碰撞箱数量无效')
    bounds = []
    for box in boxes:
        _keys(box, 'center_m half_m')
        bounds.append(_box(box))
    clearance = min(c[2] - h[2] for c, h in bounds)
    check(clearance > max(0, sag), '静载下车体触地')
    plates = model['armor']
    check(type(plates) is list and len(plates) <= 4, '装甲板数量无效')
    sides = set()
    for plate in plates:
        _keys(plate, 'side center_m half_m')
        check(plate['side'] in SIDES and plate['side'] not in sides, '装甲板标注错误')
        sides.add(plate['side'])
        _box(plate)
    sensors = model['sensors']
    check(type(sensors) is dict and sensors.keys() <= {'CAMERA_MAIN', 'LIDAR_ODIN1'}, '传感器标注错误')
    for mount in sensors.values():
        _keys(mount, 'pos_m quat_wxyz')
        _vector(mount['pos_m'])
        check(abs(np.linalg.norm(_vector(mount['quat_wxyz'], n=4)) - 1) < 1e-6, '传感器四元数错误')

    wheels = model['wheels']
    check(type(wheels) is list and len(wheels) == 4, '需要四个轮组')
    gaps, contacts, hubs = [], [], []
    for corner, wheel in zip(CORNERS, wheels):
        _keys(wheel, 'corner hub_m radius_m width_m mass_kg spin_axis steer level_delta_m')
        _number(wheel['level_delta_m'], -.02, .02)
        check(wheel['corner'] == corner and type(wheel['steer']) is bool, '轮组顺序或舵轮标记错误')
        radius = _number(wheel['radius_m'], .015, .25)
        width = _number(wheel['width_m'], .001, .5)
        mass += _number(wheel['mass_kg'], .025, 6)
        hub = _vector(wheel['hub_m'])
        hubs.append(hub)
        check(hub[0] * (1 if corner[0] == 'F' else -1) > .02 and
              hub[1] * (1 if corner[1] == 'L' else -1) > .02, '轮组象限不符，请检查 FLU 坐标和角标')
        axis = _vector(wheel['spin_axis'])
        check(abs(np.linalg.norm(axis) - 1) < 1e-6 and abs(axis[2]) < 1e-7, '轮轴必须是水平单位向量')
        contacts.append(float(hub[2] - radius))
        extent = width/2 * np.abs(axis) + radius * np.sqrt(np.maximum(0, 1 - axis**2))
        gaps.append(min(float(np.max(np.abs(hub - c) - extent - h)) for c, h in bounds))
    check((model['drive'] == 'mixed_swerve') == any(w['steer'] for w in wheels), '舵轮与驱动拓扑不符')
    check(np.max(np.abs(contacts)) <= 1e-6, '轮组接地高度不一致')
    check(abs(_number(model['mass_kg'], 6, 54) - mass) < 1e-6, '总质量与部件质量不一致')
    com = _vector(model['com_m'])
    for i in range(4):
        a, b = hubs[i-1][:2] - com[:2], hubs[i][:2] - com[:2]
        check(a[0]*b[1] > a[1]*b[0], '质心投影必须在支承多边形内')
    sha = model['sha256']
    _keys(sha, 'source model.glb' + (' controller.rmcar.json' if controller is not None else ''))
    check(re.fullmatch('[0-9a-f]{64}', sha['source']) and sha['model.glb'] == digest(glb),
          'GLB 或来源校验失败')
    if controller is not None:
        from .flash import validate_bundle
        normalized = validate_bundle(controller)
        check(normalized == controller and controller['vehicle'] == cfg.as_dict()
              and sha['controller.rmcar.json'] == digest(canonical(normalized)), '控制器校验失败')
    _check_glb(wheels, glb)
    return dict(passed=True, mass_balance_error_kg=abs(model['mass_kg'] - mass),
                com_supported=True, ground_error_m=contacts, body_clearance_m=float(clearance),
                level_delta_m=[w['level_delta_m'] for w in wheels],
                static_sag_m=sag, wheel_body_aabb_gap_m=gaps, inertia_eigenvalues_kg_m2=eigen,
                inertia_positive_definite=True,
                warnings=['轮组与车架包围盒重叠，请复核实际旋转扫掠间隙'] if min(gaps) < 0 else [])


def validate_package(model, glb, controller=None):
    try:
        check(len(canonical(model)) <= 65536, 'CAD 元数据过大')
        return _validate(model, glb, controller)
    except (KeyError, IndexError, TypeError, OverflowError, RecursionError, np.linalg.LinAlgError) as exc:
        raise ValueError('CAD 包格式错误') from exc


def _read(folder, name, limit):
    path = folder / name
    check(not path.is_symlink() and path.is_file(), '缺少 CAD 资源 ' + name)
    with path.open('rb') as src:
        data = src.read(limit + 1)
    check(len(data) <= limit, 'CAD 资源过大')
    return data


def read_package(robot_id, *, root=None):
    base = ROOT if root is None else Path(root)
    folder = base / check_id(robot_id)
    check(not base.is_symlink() and not folder.is_symlink() and folder.is_dir(), '未安装此 CAD 车型')
    try:
        model = json.loads(_read(folder, 'model.json', 65536))
        check(type(model) is dict and model.get('id') == robot_id, '车型 ID 不一致')
        glb = _read(folder, 'model.glb', MAX_GLB)
        controller = None
        if (folder / 'controller.rmcar.json').exists():
            controller = json.loads(_read(folder, 'controller.rmcar.json', 524288))
        validate_package(model, glb, controller)
        return model, glb, controller
    except (OSError, RecursionError) as exc:
        raise ValueError('无法读取 CAD 包') from exc


def load(robot_id):
    return read_package(robot_id)[0]


def catalog():
    """Only complete validated packages can appear in the room selector."""
    if not ROOT.is_dir() or ROOT.is_symlink():
        return
    for folder in sorted(ROOT.iterdir()):
        try:
            yield load(folder.name)
        except ValueError:
            continue


def ids():
    return [spec['id'] for spec in catalog()]


def register(model, glb, controller=None, *, root=None):
    """Stage a complete directory on the target volume, then rename atomically."""
    report = validate_package(model, glb, controller)
    if controller is not None:
        controller = dict(controller, vehicle=parse_vehicle(controller['vehicle']).as_dict())
    base = ROOT if root is None else Path(root)
    check(not base.is_symlink(), '车型目录不可为符号链接')
    base.mkdir(exist_ok=True, parents=True)
    folder = base / model['id']
    if folder.exists() or folder.is_symlink():
        check(read_package(model['id'], root=base) == (model, glb, controller), '车型 ID 已占用，请更换版本 ID')
        return folder
    with TemporaryDirectory(dir=base, prefix='.import-') as temp:
        staged = Path(temp) / model['id']
        staged.mkdir()
        for name, data in [('model.json', model), ('validation.json', report),
                           ('controller.rmcar.json', controller)]:
            if data is not None:
                (staged / name).write_bytes(canonical(data))
        (staged / 'model.glb').write_bytes(glb)
        staged.rename(folder)
    return folder
