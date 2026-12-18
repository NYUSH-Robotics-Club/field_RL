"""Validated data and per-seat, bounded revision history for simulation only."""
import base64
from collections import deque
from dataclasses import dataclass, fields
from functools import lru_cache
from hashlib import sha256
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys

from . import cad_package
from .cart import CartProfile, drive_target, parse_vehicle
from .world import INSTALLED, profiles
from .drive_abi import validate_abi
from .debug_lock import model_key

ROOT = Path(__file__).resolve().parents[1]
MAX_WASM = 256 * 1024
MAX_REQUEST = 24 * 1024 * 1024
HISTORY = 12
TUNABLE = {f.name for f in fields(CartProfile)} - {'name'}


def _decode(text, limit):
    if type(text) is not str or len(text) > (limit + 2)//3 * 4:
        raise ValueError('文件编码或长度错误')
    blob = base64.b64decode(text, validate=True)
    if len(blob) > limit or base64.b64encode(blob).decode() != text:
        raise ValueError('无效的文件大小或 Base64')
    return blob


@lru_cache(maxsize=16)
def _probe(module, limits=None):
    """Use the exact Worker implementation in a time-bounded, import-free VM.

    Only integer byte values and validated numeric limits enter the script.
    There is no filesystem/host bridge for the uploaded WebAssembly.
    """
    if not module.startswith(b'\0asm\1\0\0\0') or not 8 < len(module) <= MAX_WASM:
        raise ValueError('需要 WebAssembly 1 模块，最大 256 KiB')
    validate_abi(module)
    worker = (ROOT / 'web/drive-worker.js').read_text(encoding='utf8')
    script = worker + '\nconst bytes=new Uint8Array(' + json.dumps(list(module)) + ').buffer;\n'
    if limits is None:
        script += 'load(bytes); const result={status:"valid"};'
    else:
        script += 'const result=check({module:bytes,limits:' + json.dumps(limits) + '}); delete result.samples;'
    node = os.environ.get('NODE') or shutil.which('node') or shutil.which('nodejs')
    if node:
        command = [node, '--wasm-max-mem-pages=256', '--max-old-space-size=64', '-']
        script += 'console.log(JSON.stringify(result));'
    elif sys.platform == 'darwin':
        command = ['/usr/bin/osascript', '-l', 'JavaScript', '-']
        script += 'JSON.stringify(result);'
    else:
        raise ValueError('WASM 校验需要 Node.js，请设置 NODE 路径，无需安装 npm 包')
    try:
        output = subprocess.run(command, input=script.encode(), timeout=4,
                                stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, check=True)
        return json.loads(output.stdout)
    except subprocess.TimeoutExpired as exc:
        raise ValueError('控制器运行超时') from exc
    except (OSError, subprocess.CalledProcessError, ValueError) as exc:
        raise ValueError('WASM 编译或 ABI 校验失败，请检查 drive.h 接口及外部依赖') from exc


def validate_bundle(raw):
    if (type(raw) is not dict or set(raw) != {'schema', 'vehicle', 'wasm'}
            or raw['schema'] != 'rm.car.v1'):
        raise ValueError('需要 rm.car.v1 组合包')
    vehicle = parse_vehicle(raw['vehicle']).as_dict()
    _probe(_decode(raw['wasm'], MAX_WASM))
    return dict(schema='rm.car.v1', vehicle=vehicle, wasm=raw['wasm'])


def check_drive(vehicle, wasm=None):
    """Test the requested controller, or the default normalized kinematic mapping."""
    cfg = parse_vehicle(vehicle)
    if wasm is not None:
        report = _probe(wasm, (cfg.max_linear_mps, cfg.max_angular_radps))
        if report['status'] != 'passed':
            raise ValueError(f"128 组控制器自检失败 {report['counts']}")
        return report
    for mask in range(128):
        keys = [(mask >> i) & 1 for i in range(7)]
        f, l, r = (keys[j]-keys[j+1] for j in (0, 2, 4))
        x, y, z = drive_target(f, l, r, keys[6], cfg)
        if not (x*x+y*y <= cfg.max_linear_mps**2+1e-6 and abs(z) <= cfg.max_angular_radps):
            raise ValueError('底盘速度映射越界')
    return dict(status='passed', combinations=128, mode='kinematics')


def _unique(pairs):
    values = dict(pairs)
    if len(pairs) != len(values):
        raise ValueError('JSON 字段重复')
    return values


def decode_object(blob):
    raw = json.loads(blob.decode('utf8'), object_pairs_hook=_unique)
    if type(raw) is not dict:
        raise ValueError('需要 JSON 对象')
    return raw


def decode_request(blob, rollback=False):
    raw = decode_object(blob)
    metadata = {k: raw.pop(k) for k in ('debugger_id', 'model_key') if k in raw}
    return dict(prepare(raw, rollback), **metadata)


def prepare(raw, rollback=False):
    """Run expensive validation outside the physics and HTTP event loops."""
    if type(raw) is not dict or type(raw.get('seat')) is not int or not 0 <= raw['seat'] < 10:
        raise ValueError('无效驾驶席')
    if rollback:
        if set(raw) != {'seat'}:
            raise ValueError('回滚仅接受 seat')
        return dict(seat=raw['seat'], action='rollback')
    if type(raw.get('run_check', False)) is not bool:
        raise ValueError('run_check 必须是布尔值')
    fields = raw.keys() - {'seat', 'run_check'}
    if len(fields) != 1:
        raise ValueError('请指定一种刷写内容')
    action, = fields
    data = raw[action]
    request = dict(seat=raw['seat'], action=action)
    controller = vehicle = None
    if action == 'robot':
        if (type(data) is not dict or set(data) not in ({'model', 'glb'}, {'model', 'glb', 'controller'})):
            raise ValueError('需要 CAD 模型和 GLB')
        model, controller = data['model'], data.get('controller')
        glb = _decode(data['glb'], cad_package.MAX_GLB)
        cad_package.validate_package(model, glb, controller)
        request.update(profile='custom:' + model['id'], package=(model, glb, controller))
        vehicle = model['vehicle']
    elif action == 'profile':
        if type(data) is not str:
            raise ValueError('无效车型')
        request['profile'] = data
        if data.startswith('custom:'):
            model, _, controller = cad_package.read_package(data[7:])
            vehicle = model['vehicle']
        elif data not in INSTALLED:
            raise ValueError('车型未安装')
    elif action == 'bundle':
        controller = validate_bundle(data)
        vehicle = controller['vehicle']
    elif action == 'vehicle':
        vehicle = parse_vehicle(data).as_dict()
    elif action == 'tune':
        if (type(data) is not dict or not data or not data.keys() <= TUNABLE
                or any(type(v) not in (float, int) or not math.isfinite(v) for v in data.values())):
            raise ValueError('调参仅接受数值字段')
        request['patch'] = data
    else:
        raise ValueError('未知刷写字段')
    if controller:
        request.update(wasm=_decode(controller['wasm'], MAX_WASM), name=controller['vehicle']['name'])
    if vehicle:
        request['vehicle'] = vehicle
    if raw.get('run_check'):
        if not vehicle:
            raise ValueError('预检需要完整底盘或控制包')
        request['report'] = check_drive(vehicle, request.get('wasm'))
    return request


@dataclass(frozen=True)
class Revision:
    profile: str
    override: dict | None
    wasm: bytes | None = None
    name: str | None = None


class Flash:
    """Mutations belong to the room thread. HTTP readers only see snapshots."""
    def __init__(self):
        self.snapshot = ({}, {}, {})
        self.catalog = ()
        self.revisions = {}
        self.history = {}
        self.current = {}

    def bind(self, world):
        self.catalog = profiles()
        self.original_preset = None if world.mixed else world.profile
        self.revisions.clear()
        self.current.clear()
        self.history.clear()
        for i, profile in enumerate(world.seat_profiles):
            bound = world.packages[profile][1] if profile in world.packages else None
            wasm = _decode(bound['wasm'], MAX_WASM) if bound else None
            self.current[i] = Revision(profile, None, wasm, bound['vehicle']['name'] if bound else None)
            self.history[i] = deque(maxlen=HISTORY)

    def refresh(self, room):
        seats, state, binaries = {}, {}, {}
        for i, entry in self.current.items():
            world = room.world
            config = world.tuning(i)
            cad = world.chassis_by_profile.get(entry.profile, {})
            revision = self.revisions.get(i, 0)
            name = entry.name or config.get('name') or cad.get('name') or entry.profile
            cad_hash = (world.configs[entry.profile][0]['hash'] if i in world.cad_defaults
                        else cad.get('sha256'))
            info = dict(profile=entry.profile, revision=revision, name=name,
                        controller=sha256(entry.wasm).hexdigest() if entry.wasm else None,
                        cad=cad_hash, limits=[config['max_linear_mps'], config['max_angular_radps']])
            seats[i] = dict(info, seat=i, tuning=config, rollback_depth=len(self.history[i]),
                            chassis=sha256(cad_package.canonical(config)).hexdigest(),
                            drive=cad.get('controller', cad.get('drive', type(world.carts[i]).__name__)))
            if revision or entry.profile in world.packages:
                state[i] = info
            if entry.wasm:
                binaries[i] = (revision, entry.wasm)
        self.snapshot = (dict(profile=room.profile, seats=list(seats.values())), state, binaries)

    def apply(self, room, request):
        seat = request['seat']
        if seat not in self.current:
            raise ValueError('无效驾驶席')
        target = request.get('profile', self.current[seat].profile)
        key = model_key(target)
        if request.get('model_key', key) != key:
            raise ValueError('目标车型已变更，请重新核对席位')
        restore = None
        if request['action'] == 'rollback' and self.history[seat]:
            restore = model_key(self.history[seat][-1].profile)
        actor = request.get('_actor', room.local_debugger)
        with room.debug_locks.editing(key, actor, room.room_id, restore=restore):
            return dict(self._apply(room, request), model_key=key)

    def _apply(self, room, request):
        seat, action = request['seat'], request['action']
        if (request.get('round', room.round_id) != room.round_id
                or request.get('expected', room.vehicle_rev.get(seat)) != room.vehicle_rev.get(seat)):
            raise ValueError('房间已换局或席位版本已更新，请核对后重试')
        recovering = action == 'rollback' and bool(room.fault)
        if (room.cursor is not None or room.pending or room.loading
                or (room.recording or room.fault) and not recovering):
            raise ValueError('请先结束录制、退出回放或等待房间就绪')
        world = room.world
        prev = self.current[seat]
        before = world.tuning(seat)
        history = self.history[seat]
        if action == 'rollback':
            if not history:
                raise ValueError('该席没有可回滚的版本')
            new = history[-1]
        elif action in ('profile', 'robot'):
            new = Revision(request['profile'], None, request.get('wasm'), request.get('name'))
        elif action == 'tune':
            new = Revision(prev.profile, {**before, **request['patch']}, prev.wasm, prev.name)
        elif action == 'bundle':
            # Built-in articulated CAD has a separate calibrated drivetrain.
            cfg = prev.override if seat in world.cad_defaults else request['vehicle']
            new = Revision(prev.profile, cfg, request['wasm'], request['name'])
        else:
            new = Revision(prev.profile, request['vehicle'], prev.wasm, prev.name)

        package = request.get('package')
        if package and (cad_package.ROOT / package[0]['id']).exists():
            # Registered CAD is immutable. A source-only save binds the new
            # controller on this seat without replacing the shared package.
            model, glb, _ = cad_package.read_package(package[0]['id'])

            def physical(spec):
                return {k: v for k, v in spec.items() if k not in ('vehicle', 'sha256')}

            if glb != package[1] or physical(model) != physical(package[0]):
                raise ValueError('车型 ID 已占用，几何或质量变更请使用新 ID')
            override = request['vehicle'] if request['vehicle'] != model['vehicle'] else None
            new = Revision(new.profile, override, new.wasm, new.name)
            package = None
        if new.profile != prev.profile or recovering:
            lineup = list(world.seat_profiles)
            lineup[seat] = new.profile
            candidate = room.build_lineup(lineup, seat, new.override, package)
            if package:
                cad_package.register(*package)
            if recovering:
                room.finish_record()
            room.replace_lineup(candidate)
        else:
            if package:
                cad_package.register(*package)
            if new.override != prev.override:
                world.apply_tuning(seat, new.override)
            if seat == 0:
                room.navigation.cancel()
            for uid, driven in room.members.items():
                if driven == seat:
                    room.clear_inputs(uid)
        if new.profile not in self.catalog:
            self.catalog += (new.profile,)
        if action == 'rollback':
            history.pop()
        else:
            history.append(prev)
        self.current[seat] = new
        room.serial += 1
        self.revisions[seat] = room.vehicle_rev[seat] = room.serial
        room.restore_archive()
        self.refresh(room)
        room.publish()
        result = self.snapshot[0]['seats'][seat]
        after = result['tuning']
        diff = {k: [before.get(k), after.get(k)] for k in sorted(before.keys() | after.keys())
                if before.get(k) != after.get(k)}
        return dict(result, ok=True, action=action, diff=diff, check=request.get('report'))
