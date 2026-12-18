#!/usr/bin/env python3
"""Local controller builds and authenticated RM Sim room operations."""
import argparse
import base64
import json
import re
import signal
import struct
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import webbrowser
from urllib.parse import urlencode

ROOT = Path(__file__).resolve().parents[1]
if __package__ in (None, ''):
    sys.path.insert(0, str(ROOT))

from arena import cad_package
from arena.cart import load_profile, parse_vehicle
from arena.flash import check_drive, validate_bundle
from tools.pack_vehicle import pack
from tools.quickstart import Client, RoomError, WatchLeases

SOURCES = ('.c', '.cpp', '.cc', '.cxx')
# Match the supplied Heavy program to its whole-robot mass and speed limits.
HEAVY_SOURCE = ROOT/'profiles/control/heavy_ethercat.cpp'
HEAVY_VEHICLE = ROOT/'profiles/heavy-ethercat.json'
TUNING = {'mass': 'chassis_mass_kg', 'spring': 'spring_n_per_m', 'damping': 'damping_ns_per_m',
          'max_linear': 'max_linear_mps', 'max_angular': 'max_angular_radps',
          'linear_accel': 'linear_accel_mps2', 'angular_accel': 'angular_accel_radps2',
          'wheel_torque': 'wheel_torque_nm'}


def build(path, vehicle=None, *, units=(), includes=()):
    """Compile only developer-specified local sources. Never accept sources over HTTP."""
    path = Path(path)
    if path.suffix == '.json':
        if vehicle is not None or units or includes:
            raise ValueError('JSON 已包含底盘参数')
        raw = json.loads(path.read_bytes())
        if path.name.endswith('.rmcar.json') or isinstance(raw, dict) and 'schema' in raw:
            return validate_bundle(raw)
        return parse_vehicle(raw).as_dict()
    if isinstance(vehicle, dict) and vehicle.get('schema') == 'rm.car.v1':
        # --vehicle supplies parameters only. Always compile the selected source.
        vehicle = parse_vehicle(vehicle.get('vehicle')).as_dict()
    if path.suffix in SOURCES:
        with tempfile.TemporaryDirectory() as tmp:
            output = Path(tmp) / 'drive.wasm'
            cmd = [sys.executable, '-m', 'tools.build_drive', str(path.resolve()), '--output', str(output)]
            for flag, items in [('--unit', units), ('-I', includes)]:
                for item in items:
                    cmd.extend((flag, str(item.resolve())))
            try:
                subprocess.run(cmd, cwd=ROOT, stdout=subprocess.DEVNULL, check=True, timeout=180)
            except (subprocess.CalledProcessError, subprocess.TimeoutExpired) as exc:
                raise ValueError('编译失败，请查看上方编译器诊断') from exc
            module = output.read_bytes()
    elif path.suffix == '.wasm':
        module = path.read_bytes()
    else:
        raise ValueError('需要 C/C++、WASM、.rmcar.json 或底盘 JSON 文件')
    if vehicle is None and path.resolve() == HEAVY_SOURCE:
        vehicle = json.loads(HEAVY_VEHICLE.read_bytes())
    if vehicle is None:
        vehicle = load_profile().as_dict()
        # Use the filename for the firmware badge if it is a valid display name.
        try:
            vehicle = parse_vehicle(dict(vehicle, name=path.name)).as_dict()
        except ValueError:
            pass
    return validate_bundle(pack(vehicle, module))


def write_build(path, output, data):
    suffix = '.rmcar.json' if 'wasm' in data else '.json'
    stem = path.name.removesuffix('.rmcar.json') if path.name.endswith('.rmcar.json') else path.stem
    dest = output or ROOT / 'results' / (stem + suffix)
    if dest.resolve() == path.resolve() or not dest.name.endswith(suffix):
        raise ValueError('请使用独立输出路径，后缀为 ' + suffix)
    dest.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(dir=dest.parent, delete=False) as file:
        file.write(cad_package.canonical(data))
    temp = Path(file.name)
    try:
        temp.replace(dest)
    finally:
        temp.unlink(missing_ok=True)
    return dest


def payload(source, args):
    if source.startswith('custom:'):
        return dict(profile=source)
    path = Path(source)
    if path.is_dir() or path.name == 'model.json':
        folder = path.parent if path.is_file() else path
        model, glb, controller = cad_package.read_package(folder.name, root=folder.parent)
        return dict(robot=dict(model=model, glb=base64.b64encode(glb).decode(), controller=controller))
    vehicle = getattr(args, 'vehicle', None)
    raw = build(path, json.loads(vehicle.read_bytes()) if vehicle else None,
                units=getattr(args, 'unit', ()), includes=getattr(args, 'include', ()))
    return {'bundle' if 'wasm' in raw else 'vehicle': raw}


def check(data):
    if 'robot' in data:
        robot = data['robot']
        bundle, vehicle = robot['controller'], robot['model']['vehicle']
    else:
        bundle = data.get('bundle')
        vehicle = bundle['vehicle'] if bundle else data.get('vehicle')
    if not vehicle:
        raise ValueError('请指定本地包')
    return check_drive(vehicle, base64.b64decode(bundle['wasm']) if bundle else None)


def show(data):
    print(json.dumps(data, ensure_ascii=False, allow_nan=False), flush=True)


def annotation(args):
    options = json.loads(args.manifest.read_bytes()) if args.manifest else {}
    if not isinstance(options, dict):
        raise ValueError('旁注需要 JSON 对象')
    if args.id:
        options['id'] = args.id
    source = args.source
    if 'controller' in options:
        name = options['controller']
        if not isinstance(name, str) or not name:
            raise ValueError('controller 需要文件名')
        source = source or args.manifest.parent/name
    return options, Path(source) if source else None


def compile_update(args, original=None):
    """Convert and validate CAD locally, compile trusted sources, then exercise the ABI."""
    if not args.cad:
        data = payload(args.source, args)
    else:
        from tools.import_cad_robot import bind, convert
        options, source = annotation(args)
        try:
            model, glb, bundle = convert(args.cad, options)
            # The initial CAD ID is immutable. Controller-only edits keep the same
            # model, but a change to the assembly gets its own reproducible ID.
            revision = cad_package.digest(cad_package.canonical(model))
            if original and revision != original:
                model['id'] = model['id'][:21] + '-' + revision[:10]
            if source:
                model, glb, bundle = bind(model, glb, source, units=args.unit, includes=args.include)
            validation = cad_package.validate_package(model, glb, bundle)
        except (KeyError, IndexError, TypeError, OverflowError, RecursionError,
                struct.error, re.error, RuntimeError) as exc:
            raise ValueError(f'CAD 导入失败 {exc}') from exc
        data = dict(robot=dict(model=model, glb=base64.b64encode(glb).decode(), controller=bundle))
    report = dict(check=check(data))
    if args.cad:
        report['validation'] = validation
        report['cad_revision'] = revision
    return data, report


def signature(args):
    paths = [*args.unit]
    source = args.source
    if args.cad:
        paths.append(args.cad)
        if args.manifest:
            paths.append(args.manifest)
            try:
                _, source = annotation(args)
            except (ValueError, OSError):
                pass  # compile_update reports the malformed file once per save.
        if args.cad.suffix.lower() == '.gltf':
            paths.extend(sorted(args.cad.parent.rglob('*.bin')))
    if source:
        path = Path(source)
        if path.name == 'model.json' or path.is_dir():
            folder = path.parent if path.name == 'model.json' else path
            paths.extend(folder/name for name in ('model.json', 'model.glb', 'controller.rmcar.json'))
        else:
            paths.append(path)
    if args.vehicle:
        paths.append(args.vehicle)
    elif source and Path(source).resolve() == HEAVY_SOURCE:
        paths.append(HEAVY_VEHICLE)
    suffixes = ('.h', '.hpp', '.hh')
    units = [p for p in paths if p.suffix in SOURCES]
    if units:
        paths.append(ROOT/'profiles/control/drive.h')
    for folder in sorted({p.parent for p in units}):
        paths.extend(sorted(p for p in folder.glob('*') if p.suffix in suffixes))
    for folder in args.include:
        paths.extend(sorted(p for p in folder.rglob('*') if p.suffix in suffixes))
    return [(p, p.stat().st_mtime_ns, p.stat().st_size) for p in paths if p.is_file()]


def run_live(args):
    if args.command == 'quickstart':
        if args.source and args.controller:
            raise ValueError('请只指定一个控制程序')
        args.source = args.controller or args.source
        if not args.cad:
            if args.manifest or args.id:
                raise ValueError('--manifest 和 --id 需要 --cad')
            if not args.source and args.vehicle:
                args.source, args.vehicle = str(args.vehicle), None
            args.source = args.source or str(ROOT/'profiles/control/comfort.cpp')
        elif args.vehicle:
            raise ValueError('CAD 机械参数请在旁注中填写')
    else:
        args.watch, args.cad, args.auto_start, args.open = True, None, False, False
    client = Client(args, args.watch)
    leases = WatchLeases(client)
    previous = signature(args) if args.watch else None
    data, report = compile_update(args)
    original = report.get('cad_revision')
    try:
        client.connect(args.auto_start)
        report.update(leases.flash(args.seat, data, watch=args.watch))
    except BaseException:
        leases.close()
        client.abort_start()
        raise
    try:
        show(dict(report, url=client.url, server_pid=client.child.pid if client.child else None))
        if args.open:
            webbrowser.open(client.url + ('#' + urlencode(dict(key=client.key)) if client.key else ''))
        while args.watch:
            if leases.error:
                raise leases.error
            time.sleep(.25)
            try:
                stamp = signature(args)
                if stamp == previous:
                    continue
                time.sleep(.18)
                if stamp != signature(args):
                    continue
                previous = stamp
                data, report = compile_update(args, original)
                if signature(args) == stamp:
                    show(dict(report, **leases.flash(args.seat, data, watch=True)))
            except (ValueError, OSError) as exc:
                if isinstance(exc, RoomError) and exc.code == 409:
                    raise
                print(f'rmsim: error: {exc}', file=sys.stderr, flush=True)
    finally:
        leases.close()


def rooms(client, args):
    name = args.id or args.room_id or args.room
    if args.action == 'list':
        return client.request('rooms')
    if args.action == 'create':
        fields = dict(id=name, field=args.field, profile=args.profile, seatProfiles=args.seat_profiles)
        return client.request('rooms', {k: v for k, v in fields.items() if v is not None})
    if not name or not re.fullmatch('[A-Za-z0-9_-]+', name):
        raise ValueError('请提供合法房间 ID')
    return client.request('rooms/' + name, method='DELETE')


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if argv[:1] == ['import-cad']:
        from tools.import_cad_robot import main as import_cad
        return import_cad(argv[1:])
    cli = argparse.ArgumentParser(description=__doc__)
    commands = cli.add_subparsers(dest='command', required=True)
    for cmd in ('quickstart', 'build', 'check', 'flash', 'watch', 'rollback', 'tune', 'status',
                'rooms', 'locks', 'lock', 'unlock', 'import-cad'):
        parser = commands.add_parser(cmd)
        if cmd in ('build', 'check', 'flash', 'watch'):
            parser.add_argument('source')
        if cmd in ('build', 'watch', 'quickstart'):
            parser.add_argument('--vehicle', type=Path)
            parser.add_argument('--unit', type=Path, action='append', default=[])
            parser.add_argument('-I', '--include', type=Path, action='append', default=[])
        if cmd not in ('build', 'check', 'import-cad'):
            parser.add_argument('--url', default='http://127.0.0.1:18765' if cmd == 'quickstart'
                                else 'http://127.0.0.1:8765')
            auth = parser.add_mutually_exclusive_group()
            auth.add_argument('--key')
            auth.add_argument('--key-file', type=Path, help='Read the room key from a local file')
            parser.add_argument('--seat', type=int, default=0)
            parser.add_argument('--room', help='Target room ID, default from URL or default')
            parser.add_argument('--debugger', help='CLI debugger ID, overrides RMSIM_DEBUGGER')
        if cmd == 'quickstart':
            parser.add_argument('source', nargs='?', help='C/C++, .wasm, .rmcar.json or chassis profile')
            parser.add_argument('--controller', help='Alternative to positional controller source')
            parser.add_argument('--cad', type=Path)
            parser.add_argument('--manifest', type=Path)
            parser.add_argument('--id', help='Custom CAD robot ID')
            parser.add_argument('--auto-start', action='store_true', help='Start only on refused local HTTP port')
            parser.add_argument('--watch', action='store_true')
            parser.add_argument('--open', action='store_true', help='Open the room in the default browser')
        elif cmd == 'rooms':
            parser.add_argument('action', choices=('list', 'create', 'delete'), nargs='?', default='list')
            parser.add_argument('room_id', nargs='?')
            parser.add_argument('--id')
            parser.add_argument('--field')
            parser.add_argument('--profile')
            parser.add_argument('--seat-profiles', nargs='+')
        elif cmd in ('lock', 'unlock'):
            parser.add_argument('model_key', nargs='?')
            parser.add_argument('--model', '--model-key')
        elif cmd == 'flash':
            parser.add_argument('--run-check', action='store_true')
        elif cmd == 'build':
            parser.add_argument('--output', type=Path)
        elif cmd == 'tune':
            for key in TUNING:
                parser.add_argument('--' + key.replace('_', '-'), type=float)
    args = cli.parse_args(argv)
    try:
        if getattr(args, 'key_file', None):
            args.key = args.key_file.expanduser().read_text(encoding='utf8').strip()
            if not args.key:
                raise ValueError('房间密钥文件为空')
        if args.command == 'build':
            data = payload(args.source, args)
            if not data.keys() <= {'bundle', 'vehicle'}:
                raise ValueError('请用 import-cad 构建 CAD 包')
            if args.output and args.vehicle and args.output.resolve() == args.vehicle.resolve():
                raise ValueError('输出路径不能覆盖输入底盘')
            dest = write_build(Path(args.source), args.output, next(iter(data.values())))
            print(dest)
        elif args.command == 'check':
            show(check(payload(args.source, args)))
        elif args.command in ('quickstart', 'watch'):
            run_live(args)
        else:
            client = Client(args)
            if args.command == 'rooms':
                show(rooms(client, args))
            elif args.command in ('lock', 'unlock'):
                model = args.model or args.model_key
                target = dict(model_key=model) if model else dict(seat=args.seat)
                show(client.request('debug-lock/' + ('release' if args.command == 'unlock' else 'acquire'), target))
            elif args.command in ('status', 'locks'):
                show(client.request('flash/status' if args.command == 'status' else 'debug-lock/status'))
            elif args.command == 'rollback':
                show(client.request('flash/rollback', dict(seat=args.seat)))
            elif args.command == 'tune':
                patch = {field: getattr(args, k) for k, field in TUNING.items() if getattr(args, k) is not None}
                if not patch:
                    raise ValueError('请提供至少一项调参值')
                show(client.request('flash', dict(tune=patch, seat=args.seat)))
            else:
                data = dict(payload(args.source, args), run_check=args.run_check, seat=args.seat)
                show(client.request('flash', data))
    except (ValueError, OSError) as exc:
        cli.exit(1, f'rmsim: error: {exc}\n')
    except KeyboardInterrupt:
        return


if __name__ == '__main__':
    def interrupt(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, interrupt)
    # The VS Code integrated terminal hangs up the PTY on Terminate Task.
    # Run the same lease cleanup as Ctrl+C before leaving the watcher.
    if hasattr(signal, 'SIGHUP'):
        signal.signal(signal.SIGHUP, interrupt)
    main()
