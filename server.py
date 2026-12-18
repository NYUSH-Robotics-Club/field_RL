"""RM Sim practice room. Run from the repository root."""
import argparse
import asyncio
from collections import deque
from concurrent.futures import Future
import contextlib
import ipaddress
import json
import logging
from pathlib import Path
import queue
import re
import secrets
import shutil
import socket
import subprocess
import sys
import threading
import time
from urllib.parse import urlsplit
import webbrowser

from aiohttp import web, WSMsgType
from arena.session import Room, VERSION
from arena.world import FIELDS, INSTALLED, PROFILES, profiles
from arena import cad_package, flash
from arena.feeds import Feeds

ROOT = Path(__file__).resolve().parent
LOG = logging.getLogger("rm-sim")
ALLOWED = {"lineup", "vision", "armorVision", "armorAssist", "profile", "input", "seat", "field",
           "pause", "reset", "record", "replay", "seek", "timing", "practiceBall", "navigation",
           "vehicle", "relief", "targetMode", "revive", "heatMode", "exchange", "performance",
           "buyAmmo", "buyRevive", "ping"}


def allowed_host(value):
    """Validate one exact Host header, including any non-default port."""
    if not re.fullmatch(r'[a-zA-Z0-9.-]{1,253}(?::[0-9]{1,5})?', value):
        raise ValueError('Expected host[:port]')
    url = urlsplit('//' + value)
    if not all(re.fullmatch(r'[a-z0-9](?:[a-z0-9-]{0,61}[a-z0-9])?', part)
               for part in url.hostname.split('.')) or url.port == 0:
        raise ValueError('Invalid host')
    return url.hostname + (f':{url.port}' if url.port else '')


def https_origin(value):
    """Return a single canonical HTTPS origin. No userinfo, paths or wildcards."""
    if not value.startswith('https://'):
        raise ValueError('Expected https://host[:port]')
    host = allowed_host(value.removeprefix('https://').removesuffix('/'))
    return 'https://' + host.removesuffix(':443')


def read_key(path):
    key = path.read_text(encoding='ascii').strip()
    if not re.fullmatch(r'[A-Za-z0-9_-]{27,128}', key):
        raise ValueError('Invalid LAN key file')
    return key


def application(room, key="", open_url=None, peer=None, public_origin=None, allow_hosts=()):
    """Build an app without exposing user data, source or host files."""
    if (public_origin or allow_hosts) and (not key or peer is not None):
        raise ValueError('Named hosts require keyed mode')
    allow_hosts = {allowed_host(value) for value in allow_hosts}
    if public_origin:
        public_origin = https_origin(public_origin)
    clients = {}
    feeds = Feeds(room)
    engine = threading.Thread(target=room.run, daemon=True, name="physics")

    def denied(reason, status=403):
        return web.json_response(dict(ok=False, reason=reason), status=status,
                                 headers={'Cache-Control': 'no-store'})

    @web.middleware
    async def check(request, handler):
        if peer is not None and request.remote not in ("127.0.0.1", "::1", str(peer)):
            if request.path == '/':
                return web.Response(status=403, text='连接未获授权：此房间仅允许指定 IP，请联系房主。')
            return denied('peer_restricted')
        # Never infer the external authority or client IP from forwarded headers.
        hosts = request.headers.getall('Host', [])
        if len(hosts) != 1:
            return denied('invalid_host')
        host = hosts[0].lower()
        named = public_origin and 'https://' + host == public_origin
        if not named and host not in allow_hosts:
            try:
                if not re.fullmatch(r'(?:localhost|[0-9.]+|\[[0-9a-f:.]+\])(?::[0-9]{1,5})?', host):
                    return denied('invalid_host')
                url = urlsplit('http://' + host)
                if url.port == 0:
                    return denied('invalid_host')
                if url.hostname != 'localhost':
                    addr = ipaddress.ip_address(url.hostname)
                    if not key and not addr.is_loopback and not (peer and addr.is_private):
                        return denied('invalid_host')
            except ValueError:
                return denied('invalid_host')
        origins = request.headers.getall('Origin', [])
        expected = public_origin if named else request.scheme + '://' + host
        if origins and (len(origins) != 1 or origins[0].lower() != expected):
            return denied('invalid_origin')
        if (named or host in allow_hosts) and request.path in ('/ws', '/render') and not origins:
            return denied('invalid_origin')
        protected = request.path in ('/ws', '/render') or request.path.startswith(('/api/', '/local-models/'))
        if key and protected:
            supplied = request.query.get('key', '')
            if not supplied:
                return denied('missing_key')
            if not secrets.compare_digest(supplied.encode(), key.encode()):
                return denied('invalid_key')
        response = await handler(request)
        if not response.prepared:
            response.headers.setdefault('Cache-Control', 'no-store' if protected else 'no-cache')
            response.headers['X-Content-Type-Options'] = 'nosniff'
            response.headers['Referrer-Policy'] = 'no-referrer'
            response.headers['X-Frame-Options'] = 'DENY'
        return response

    app = web.Application(middlewares=[check])

    async def hello(uid):
        ws, _ = clients[uid]
        await ws.send_json(dict(type='hello', id=uid, version=VERSION, admin=next(iter(clients)) == uid))

    async def auth(request):
        if len(clients) >= 32:
            return denied('room_full', 503)
        return web.json_response(dict(ok=True, access='keyed' if key else 'peer' if peer else 'local',
                                      publicOrigin=public_origin))

    async def ws_connect(request):
        if len(clients) >= 32:
            return denied('room_full', 503)
        ws = web.WebSocketResponse(max_msg_size=2048, heartbeat=10, compress=True)
        await ws.prepare(request)
        uid = secrets.token_hex(5)
        # Keep the newest messages if a reader falls behind.
        updates = deque(maxlen=128)
        clients[uid] = ws, updates
        room.queue.put_nowait((uid,dict(type='_join'),time.monotonic()))
        stream = None
        try:
            await hello(uid)
            stream = asyncio.create_task(send_states(uid, ws, updates))
            start, commands, inputs = time.monotonic(), 0, 0
            async for msg in ws:
                if msg.type != WSMsgType.TEXT:
                    break
                now = time.monotonic()
                if now-start >= 1:
                    start, commands, inputs = now, 0, 0
                if commands > 160:
                    continue
                try:
                    payload = json.loads(msg.data)
                    if not isinstance(payload, dict) or payload.get('type') not in ALLOWED:
                        raise ValueError()
                    # A burst of buffered controls must not swallow seat changes
                    # or reset. Keep queue headroom for commands and joins/quits.
                    if payload['type'] in ('input', 'ping'):
                        inputs += 1
                        if inputs > 160 or room.queue.qsize() >= 3900:
                            continue
                    else:
                        commands += 1
                        if commands > 160 or room.queue.qsize() >= 4000:
                            await ws.send_json(dict(type='error', message='房间繁忙，请稍后重试'))
                            continue
                    if payload['type']=='ping':
                        if type(payload.get('nonce')) is int:
                            await ws.send_json(dict(type='pong', nonce=payload['nonce']))
                        continue
                    room.queue.put_nowait((uid, payload, now))
                except (TypeError, ValueError, RecursionError, queue.Full):
                    commands += 1
                    await ws.send_json({"type":"error", "message":"请求无效"})
        except (ConnectionError, RuntimeError):
            pass
        finally:
            was_host = uid == next(iter(clients), None)
            clients.pop(uid, None)
            room.queue.put_nowait((uid,dict(type='_quit'),time.monotonic()))
            if clients and was_host:
                with contextlib.suppress(ConnectionError, RuntimeError):
                    await hello(next(iter(clients)))
            if stream:
                # aiohttp shields in-flight compression. Let the bounded send
                # finish so a closing transport cannot orphan its exception.
                await stream
        return ws

    async def status(request):
        p = json.loads(room.packet)
        ok = engine.is_alive() and p["ready"] and not p["error"]
        return web.json_response(dict(ok=ok, version=VERSION, field=p["field"], profile=p["profile"], loading=p["loading"],
                                      seatProfiles=p["seatProfiles"], chassisByProfile=p["chassisByProfile"],
                                      powerRune=p.get("powerRune"), paused=p["paused"],
                                      clients=len(clients), cars=len(p["cars"]), chassis=p.get("chassis"), hz=p["hz"],
                                      free=p["free"],duration=p["duration"],t=p["t"], mode=p["mode"], error=p["error"]),status=200 if ok else 503)

    async def flash_status(request):
        status = room.flash.snapshot[0]
        if not status:
            return denied('room_loading', 503)
        packet = json.loads(room.packet)
        return web.json_response(dict(status, ok=True, loading=packet['loading'],
                                      paused=packet['paused'], error=packet['error']))

    # Limit concurrent decodes, Wasm probes and outstanding physics jobs.
    flash_gate = asyncio.Semaphore(2)
    rollback_gate = asyncio.Semaphore(1)

    async def flash_command(request):
        if request.content_type != 'application/json' or request.headers.get('Content-Encoding'):
            return denied('expected_uncompressed_json', 415)
        rollback = request.path == '/api/flash/rollback'
        gate = rollback_gate if rollback else flash_gate
        if gate.locked() or not engine.is_alive():
            return denied('room_busy', 503)
        packet = json.loads(room.packet)
        if not packet['ready'] or packet['loading']:
            return denied('room_loading', 503)
        limit = 128 if rollback else flash.MAX_REQUEST
        if request.content_length is not None and request.content_length > limit:
            return denied('payload_too_large', 413)
        async with gate:
            try:
                async with asyncio.timeout(3 if rollback else 30):
                    blob = await request.clone(client_max_size=limit).read()
                job = await asyncio.to_thread(flash.decode_request, blob, rollback)
                job['round'] = packet['roundId']
                job['expected'] = packet['vehicleRev'].get(str(job['seat']))
                result = Future()
                room.queue.put_nowait((None, dict(type='_flash', request=job, result=result), time.monotonic()))
                # Cancel only while queued. Once a topology swap begins, wait
                # for the authoritative response instead of reporting failure.
                pending = asyncio.wrap_future(result)
                if not (await asyncio.wait([pending], timeout=10))[0] and result.cancel():
                    return denied('room_busy', 503)
                return web.json_response(await pending)
            except web.HTTPRequestEntityTooLarge:
                return denied('payload_too_large', 413)
            except (queue.Full, TimeoutError):
                return denied('room_busy', 503)
            except (ValueError, OverflowError, RecursionError, TypeError) as exc:
                return denied(str(exc)[:240] if isinstance(exc, ValueError) else 'invalid_request', 400)
            except Exception:
                LOG.exception('Flash failed')
                return denied('flash_failed', 500)

    async def controller(request):
        seat = int(request.match_info['seat'])
        active = room.flash.snapshot[2].get(seat)
        if not active or request.query.get('revision') != str(active[0]):
            return denied('revision_unavailable', 404)
        return web.Response(body=active[1], content_type='application/wasm')

    async def robots(request):
        def catalog():
            names = dict(sample='标准样车', heavy='重载样车', cross='过洞步兵', sentry='哨兵')
            rows = [dict(profile=p, name=names[p]) for p in INSTALLED]
            for spec in cad_package.catalog():
                rows.append(dict(profile='custom:'+spec['id'], name=spec['name'], drive=spec['drive'],
                                 cad=spec['sha256']['model.glb']))
            return rows
        return web.json_response(dict(robots=await asyncio.to_thread(catalog)))

    async def custom_model(request):
        try:
            _, data, _ = await asyncio.to_thread(cad_package.read_package, request.match_info['id'])
        except (ValueError, OSError):
            raise web.HTTPNotFound() from None
        return web.Response(body=data, content_type='model/gltf-binary')

    async def replay(request):
        rec = room.archive
        if not rec:
            raise web.HTTPNotFound(text="No recorded session")
        filename = "RM-Sim-" + rec["field"] + ".json"
        blob = await asyncio.to_thread(json.dumps, rec, separators=(',',':'), allow_nan=False)
        return web.Response(text=blob,content_type="application/json",
                            headers={"Content-Disposition": 'attachment; filename="' + filename + '"'})

    async def file(request):
        name = request.match_info.get('name') or 'index.html'
        if name in ('local-models/sentry.glb', 'local-models/cross.glb', 'local-models/cross-turret-assembly.json'):
            path = ROOT / name
        elif name in ('profiles/import-example.json','profiles/demo.rmcar.json',
                    'profiles/ethercat.rmcar.json','profiles/cboard.rmcar.json'):
            path = ROOT / name
        elif name.startswith("fields/"):
            if name not in {f"fields/{field}.glb" for field in (*FIELDS,"uc-lite","uc-source")}:
                raise web.HTTPNotFound()
            path = ROOT / name
        else:
            if name not in ('index.html','match.js','navigation.js','app.js','arena.js','style.css','team-ui.js','operator.js','operator.css','cockpit.css','vehicles.js',
                          'lab.js','lab.css','cross.js','cross.css','cabin.js','comparison.js','drive-worker.js','camera.js','vendor/aruco/aruco.js','vendor/aruco/LICENSE.txt',
                          'rune.js','rune-view.js','rune.css','team.wasm','comfort.wasm',
                          'vendor/three.module.js','vendor/three.core.js',
                          'vendor/GLTFLoader.js','vendor/BufferGeometryUtils.js','vendor/LICENSE'):
                raise web.HTTPNotFound()
            path = ROOT / 'web' / name
        if not path.is_file():
            raise web.HTTPNotFound()
        response = web.FileResponse(path)
        if path.suffix == '.glb':
            response.content_type = 'model/gltf-binary'
        elif path.suffix == '.wasm':
            response.content_type = 'application/wasm'
        elif path.suffix == '.js':
            response.content_type = 'text/javascript'
        return response

    async def close_socket(ws, code=1000):
        with contextlib.suppress(ConnectionError, RuntimeError, TimeoutError):
            await asyncio.wait_for(ws.close(code=code), timeout=1.0)

    async def send(ws, message):
        try:
            # Per-client senders can ride out a short Wi-Fi stall independently.
            await asyncio.wait_for(ws.send_str(message), timeout=2)
        except (ConnectionError, RuntimeError, TimeoutError):
            await close_socket(ws)
            return False
        return True

    async def send_states(uid, ws, updates):
        # A slow reader skips stale snapshots without stalling other seats.
        last = None
        while uid in clients and not ws.closed:
            for _ in range(min(8, len(updates))):
                if not await send(ws, updates.popleft()):
                    return
            if uid not in clients:
                return
            packet = room.packet
            if packet is not last:
                if not await send(ws, packet):
                    return
                last = packet
            await asyncio.sleep(.004)

    async def send_updates():
        while True:
            if not engine.is_alive():
                LOG.error("Physics worker stopped")
                await asyncio.gather(*(close_socket(ws, 1011) for ws, _ in clients.values()))
                return
            while not room.notices.empty():
                notice = json.dumps({'type':'notice','message':room.notices.get_nowait()},ensure_ascii=False)
                for _, updates in clients.values():
                    updates.append(notice)
            while not room.errors.empty():
                target, message = room.errors.get_nowait()
                notice = json.dumps({'type':'error','message':message},ensure_ascii=False)
                for uid, (_, updates) in clients.items():
                    if target in (uid,None):
                        updates.append(notice)
            await asyncio.sleep(.004 if clients else .05)

    async def lifecycle(app):
        engine.start()
        job = asyncio.create_task(send_updates())
        if open_url:
            asyncio.get_running_loop().call_later(1.2, webbrowser.open, open_url)
        yield
        room.stop.set()
        job.cancel()
        with contextlib.suppress(asyncio.CancelledError):
            await job
        await asyncio.to_thread(engine.join, 4)

    async def close(app):
        sockets = [ws for ws, _ in clients.values()] + list(feeds.readers)
        await asyncio.gather(*(close_socket(ws, 1001) for ws in sockets))

    app.cleanup_ctx.append(lifecycle)
    app.on_shutdown.append(close)
    app.router.add_get('/api/lidar', feeds.scan)
    app.router.add_get('/api/depth', feeds.scan)
    app.router.add_get('/api/profiles', feeds.profiles)
    app.router.add_get('/api/camera-profile', feeds.camera_profile)
    app.router.add_get('/render', feeds.render)
    app.router.add_get('/ws', ws_connect)
    app.router.add_get('/api/auth', auth)
    app.router.add_get('/api/status', status)
    app.router.add_get('/api/flash/status', flash_status)
    app.router.add_get('/api/flash/controller/{seat:[0-9]}', controller)
    app.router.add_post('/api/flash', flash_command)
    app.router.add_post('/api/flash/rollback', flash_command)
    app.router.add_get('/api/robots', robots)
    app.router.add_get('/local-models/custom/{id:[a-z0-9_-]+}/model.glb', custom_model)
    app.router.add_get('/api/replay', replay)
    app.router.add_get('/{name:.*}', file)
    return app


@contextlib.contextmanager
def keep_awake():
    """Hold an idle-sleep assertion while the room runs.

    The desktop training room often runs unattended on a laptop, so macOS is
    asked not to sleep until the room is closed. Other platforms keep their
    own power settings.
    """
    if sys.platform != 'darwin':
        yield
        return
    tool = shutil.which('caffeinate')
    if not tool:
        yield
        return
    process = subprocess.Popen([tool, '-i'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        yield
    finally:
        process.terminate()
        with contextlib.suppress(Exception):
            process.wait(timeout=3)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--port', type=int, default=8765)
    initial = next(key for key in ('sentry', 'cross', 'sample') if key in PROFILES)
    cli.add_argument('--profile', choices=profiles(), default=initial)
    cli.add_argument('--field', choices=FIELDS, default="ul3")
    group = cli.add_mutually_exclusive_group()
    group.add_argument('--peer', type=ipaddress.IPv4Address, help='Allow just one additional private LAN address')
    group.add_argument('--key', help='Serve on LAN with an explicit room key (prefer --lan-key-file)')
    group.add_argument('--lan', action='store_true', help="Enable room on local network with a temporary join key")
    group.add_argument('--lan-key-file', type=Path, help="Serve on LAN using a private URL-safe key file")
    cli.add_argument('--public-origin', type=https_origin, help='Exact keyed HTTPS proxy origin')
    cli.add_argument('--allow-host', type=allowed_host, action='append', default=[],
                     help='Additional exact LAN host[:port] in keyed mode (repeatable)')
    cli.add_argument('--loopback-only', action='store_true', help='Bind a keyed proxy backend locally')
    cli.add_argument('--open',action='store_true', help="Open local client")
    cli.add_argument('--recordings',type=Path,default=ROOT/'recordings')
    args = cli.parse_args()
    logging.basicConfig(level=logging.INFO, format='%(asctime)s %(message)s')
    key = secrets.token_urlsafe(20) if args.lan else args.key or ''
    if args.key is not None and not re.fullmatch(r'[A-Za-z0-9_-]{1,128}', args.key):
        cli.error('Invalid room key')
    if args.lan_key_file:
        try:
            key = read_key(args.lan_key_file)
        except (ValueError, OSError):
            cli.error('Invalid or unreadable LAN key file')
    if (args.public_origin or args.allow_host or args.loopback_only) and not key:
        cli.error('--public-origin, --allow-host and --loopback-only require --lan or --lan-key-file')
    suffix = '/#key=' + key if key else '/'
    if args.peer and not args.peer.is_private:
        cli.error('Expected a private peer address')
    host = '0.0.0.0' if (key or args.peer) and not args.loopback_only else "127.0.0.1"
    url = f'http://127.0.0.1:{args.port}'+suffix
    print('RM SIM', VERSION, url.split('#')[0] if args.lan_key_file or args.key else url, flush=True)
    if args.lan and args.public_origin:
        print('HTTPS', args.public_origin + suffix, flush=True)
    if args.lan and not args.loopback_only:
        try:
            addresses = socket.gethostbyname_ex(socket.gethostname())[2]
        except OSError:
            addresses = []
        for a in [v for v in addresses if not v.startswith('127.')] or ['<LAN-IP>']:
            print(f'LAN  http://{a}:{args.port}'+suffix, flush=True)
    room = Room(args.field, args.recordings, profile=args.profile)
    with keep_awake():
        web.run_app(application(room, key, url if args.open else None, args.peer,
                                args.public_origin, args.allow_host), host=host,
                    port=args.port,access_log=None, print=None, shutdown_timeout=2)


if __name__ == '__main__':
    main()
