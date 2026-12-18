#!/usr/bin/env python3
"""Local controller builds and authenticated RM Sim room operations."""
import argparse
import base64
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time
from urllib.error import HTTPError, URLError
from urllib.parse import parse_qs, urlencode, urlsplit
from urllib.request import HTTPRedirectHandler, Request, build_opener

ROOT = Path(__file__).resolve().parents[1]
if __package__ in (None, ''):
    sys.path.insert(0, str(ROOT))

from arena import cad_package
from arena.cart import load_profile, parse_vehicle
from arena.flash import check_drive, validate_bundle
from tools.pack_vehicle import pack

SOURCES = ('.c', '.cpp', '.cc', '.cxx')
TUNING = {'mass': 'chassis_mass_kg', 'spring': 'spring_n_per_m', 'damping': 'damping_ns_per_m',
          'max_linear': 'max_linear_mps', 'max_angular': 'max_angular_radps'}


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


class NoRedirect(HTTPRedirectHandler):
    def redirect_request(self, *args):
        return None


def request(args, endpoint, data=None):
    url = urlsplit(args.url)
    if (url.scheme not in ('http', 'https') or not url.hostname or url.username is not None
            or url.path not in ('', '/') or url.port == 0):
        raise ValueError('请提供房间根地址 http(s)://host:port/')
    fragment = parse_qs(url.fragment).get('key', [''])[0] if '=' in url.fragment else url.fragment
    key = args.key or fragment or parse_qs(url.query).get('key', [''])[0] or os.getenv('RMSIM_KEY')
    query = '?' + urlencode({'key': key}) if key else ''
    address = f'{url.scheme}://{url.netloc}/api/{endpoint}{query}'
    blob = cad_package.canonical(dict(data, seat=args.seat)) if data is not None else None
    req = Request(address, data=blob, headers={'Content-Type': 'application/json'})
    try:
        with build_opener(NoRedirect).open(req, timeout=45) as response:
            return json.load(response)
    except HTTPError as exc:
        try:
            detail = json.load(exc)['reason']
        except (KeyError, ValueError, TypeError):
            detail = exc.reason
        raise ValueError(f'HTTP {exc.code} {detail}') from None
    except URLError as exc:
        raise ValueError(f'连接失败 {exc.reason}') from None


def show(data):
    print(json.dumps(data, ensure_ascii=False, allow_nan=False), flush=True)


def watch(args):
    files = [Path(args.source), *args.unit]
    if args.vehicle:
        files.append(args.vehicle)

    def signature():
        paths = []
        for item in files:
            paths.extend(sorted(item.glob('model.*')) + [item / 'controller.rmcar.json']
                         if item.is_dir() else [item])
        for source in files:
            if source.suffix in SOURCES:
                paths.extend(sorted(p for p in source.parent.iterdir() if p.suffix in ('.h', '.hpp', '.hh')))
        if files[0].suffix in SOURCES:
            paths.append(ROOT/'profiles/control/drive.h')
        for folder in args.include:
            paths.extend(sorted(p for p in folder.rglob('*') if p.suffix in ('.h', '.hpp', '.hh')))
        return [(p, p.stat().st_mtime_ns, p.stat().st_size) for p in paths if p.is_file()]

    previous = None
    while True:
        try:
            stamp = signature()
            if stamp != previous:
                time.sleep(.18)
                if stamp != signature():
                    continue
                previous = stamp
                data = payload(args.source, args)
                report = check(data)
                if signature() == stamp:
                    show(dict(check=report, flash=request(args, 'flash', data)))
        except (ValueError, OSError) as exc:
            print(f'rmsim: error: {exc}', file=sys.stderr, flush=True)
        time.sleep(.25)


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if argv[:1] == ['import-cad']:
        from tools.import_cad_robot import main as import_cad
        return import_cad(argv[1:])
    cli = argparse.ArgumentParser(description=__doc__)
    commands = cli.add_subparsers(dest='command', required=True)
    for cmd in ('build', 'check', 'flash', 'watch', 'rollback', 'tune', 'status', 'import-cad'):
        parser = commands.add_parser(cmd)
        if cmd in ('build', 'check', 'flash', 'watch'):
            parser.add_argument('source')
        if cmd in ('build', 'watch'):
            parser.add_argument('--vehicle', type=Path)
            parser.add_argument('--unit', type=Path, action='append', default=[])
            parser.add_argument('-I', '--include', type=Path, action='append', default=[])
        if cmd in ('flash', 'watch', 'rollback', 'tune', 'status'):
            parser.add_argument('--url', default='http://127.0.0.1:8765')
            parser.add_argument('--key')
            parser.add_argument('--seat', type=int, default=0)
        if cmd == 'flash':
            parser.add_argument('--run-check', action='store_true')
        if cmd == 'build':
            parser.add_argument('--output', type=Path)
        if cmd == 'tune':
            for key in TUNING:
                parser.add_argument('--' + key.replace('_', '-'), type=float)
    args = cli.parse_args(argv)
    try:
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
        elif args.command == 'watch':
            watch(args)
        elif args.command == 'status':
            show(request(args, 'flash/status'))
        elif args.command == 'rollback':
            show(request(args, 'flash/rollback', {}))
        elif args.command == 'tune':
            patch = {field: getattr(args, k) for k, field in TUNING.items() if getattr(args, k) is not None}
            if not patch:
                raise ValueError('请提供至少一项调参值')
            show(request(args, 'flash', dict(tune=patch)))
        else:
            show(request(args, 'flash', dict(payload(args.source, args), run_check=args.run_check)))
    except (ValueError, OSError) as exc:
        cli.exit(1, f'rmsim: error: {exc}\n')
    except KeyboardInterrupt:
        return


if __name__ == '__main__':
    main()
