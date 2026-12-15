"""RM Sim practice room. Run from the repository root."""
import argparse
import asyncio
from collections import deque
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
from arena.world import FIELDS, PROFILES
from arena.feeds import Feeds

ROOT = Path(__file__).resolve().parent
LOG = logging.getLogger("rm-sim")
ALLOWED = {"lineup", "vision", "armorVision", "armorAssist", "profile", "input", "seat", "field",
           "pause", "reset", "record", "replay", "seek", "timing", "practiceBall", "navigation",
           "vehicle", "relief", "targetMode", "revive", "heatMode", "exchange", "performance", "ping"}


def application(room, key="", open_url=None, peer=None):
    """Build an app without exposing user data, source or host files."""
    clients = {}
    feeds = Feeds(room)
    engine = threading.Thread(target=room.run, daemon=True, name="physics")

    @web.middleware
    async def check(request, handler):
        if peer is not None and request.remote not in ("127.0.0.1", "::1", str(peer)):
            raise web.HTTPForbidden()
        # The default server is loopback-only. Reject arbitrary hostnames and
        # cross-site WebSockets; an optional room key is needed in LAN mode.
        try:
            hostname = request.url.host
            if hostname != "localhost":
                addr = ipaddress.ip_address(hostname)
                if not key and not addr.is_loopback and not (peer and addr.is_private):
                    raise web.HTTPForbidden()
        except (ValueError, TypeError):
            raise web.HTTPForbidden()
        origin = request.headers.get("Origin")
        if origin and urlsplit(origin).netloc.lower() != request.host.lower():
            raise web.HTTPForbidden()
        if (request.path in ('/ws', '/render') or request.path.startswith(('/api/','/local-models/'))) and key and not secrets.compare_digest(
                request.query.get('key','').encode(), key.encode()):
            raise web.HTTPForbidden(text="Room key required")
        response = await handler(request)
        if not response.prepared:
            response.headers.setdefault('Cache-Control', 'no-cache')
            response.headers['X-Content-Type-Options'] = 'nosniff'
            response.headers['Referrer-Policy'] = 'no-referrer'
            response.headers['X-Frame-Options'] = 'DENY'
        return response

    app = web.Application(middlewares=[check])

    async def hello(uid):
        ws, _ = clients[uid]
        await ws.send_json(dict(type='hello', id=uid, version=VERSION, admin=next(iter(clients)) == uid))

    async def ws_connect(request):
        if len(clients) >= 32:
            raise web.HTTPServiceUnavailable(text="Room full")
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
            stream = asyncio.create_task(send_states(ws, updates))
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
            if stream:
                stream.cancel()
                with contextlib.suppress(asyncio.CancelledError):
                    await stream
            if clients and was_host:
                with contextlib.suppress(ConnectionError, RuntimeError):
                    await hello(next(iter(clients)))
        return ws

    async def status(request):
        p = json.loads(room.packet)
        ok = engine.is_alive() and p["ready"] and not p["error"]
        return web.json_response(dict(ok=ok, version=VERSION, field=p["field"], profile=p["profile"], loading=p["loading"],
                                      seatProfiles=p["seatProfiles"], chassisByProfile=p["chassisByProfile"],
                                      powerRune=p.get("powerRune"), paused=p["paused"],
                                      clients=len(clients), cars=len(p["cars"]), chassis=p.get("chassis"), hz=p["hz"],
                                      free=p["free"],duration=p["duration"],t=p["t"], mode=p["mode"], error=p["error"]),status=200 if ok else 503)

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

    async def send_states(ws, updates):
        # A slow reader skips stale snapshots without stalling other seats.
        last = None
        while not ws.closed:
            while updates:
                if not await send(ws, updates.popleft()):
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
    app.router.add_get('/api/status', status)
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
    cli.add_argument('--profile', choices=PROFILES, default=initial)
    cli.add_argument('--field', choices=FIELDS, default="ul3")
    group = cli.add_mutually_exclusive_group()
    group.add_argument('--peer', type=ipaddress.IPv4Address, help='Allow just one additional private LAN address')
    group.add_argument('--lan', action='store_true', help="Enable room on local network with a temporary join key")
    group.add_argument('--lan-key-file', type=Path, help="Serve on LAN using a private URL-safe key file")
    cli.add_argument('--open',action='store_true', help="Open local client")
    cli.add_argument('--recordings',type=Path,default=ROOT/'recordings')
    args = cli.parse_args()
    logging.basicConfig(level=logging.INFO, format='%(asctime)s %(message)s')
    key = secrets.token_urlsafe(20) if args.lan else ''
    if args.lan_key_file:
        key = args.lan_key_file.read_text(encoding='ascii').strip()
        if not re.fullmatch(r'[A-Za-z0-9_-]{27,128}', key):
            cli.error('Invalid LAN key file')
    suffix = '/#key=' + key if key else '/'
    if args.peer and not args.peer.is_private:
        cli.error('Expected a private peer address')
    host = '0.0.0.0' if (key or args.peer) else "127.0.0.1"
    url = f'http://127.0.0.1:{args.port}'+suffix
    print('RM SIM', VERSION, url.split('#')[0] if args.lan_key_file else url, flush=True)
    if args.lan:
        try:
            addresses = socket.gethostbyname_ex(socket.gethostname())[2]
        except OSError:
            addresses = []
        for a in [v for v in addresses if not v.startswith('127.')] or ['<LAN-IP>']:
            print(f'LAN  http://{a}:{args.port}'+suffix, flush=True)
    room = Room(args.field, args.recordings, profile=args.profile)
    with keep_awake():
        web.run_app(application(room,key,url if args.open else None,args.peer),host=host,
                    port=args.port,access_log=None, print=None, shutdown_timeout=2)


if __name__ == '__main__':
    main()
