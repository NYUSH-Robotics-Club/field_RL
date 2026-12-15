"""Versioned render snapshots and a single bounded off-thread lidar sampler."""
import asyncio
from functools import lru_cache
import json
from aiohttp import web


def scene(packet):
    state = json.loads(packet)
    field = state['field']
    return dict(schema='rm.scene.v1', frame=state['seq'], time_s=state['t'],
                ready=state['ready'] and not state['loading'], mode=state['mode'],
                field=field, asset=f'/fields/{field}.glb', profile=state['profile'],
                space='RH_Z_UP_m', orientation='wxyz', axes='forward_left_up',
                vehicles=[{k:car[k] for k in ('i','team','p','q','v','w')} for car in state['cars']],
                zones=[], controlZones=state['zones'], scores=state['scores'],
                duration=state['duration'], free=state['free'], ended=state['ended'],
                heldSeconds=state.get('heldSeconds',{}), winner=state.get('winner'),
                relief=state.get('relief',False),
                motion=state.get('vehicles',{}),ball=state.get('ball'))


class Feeds:
    def __init__(self, room):
        self.room = room
        self.gate = asyncio.Semaphore(1)
        self.inflight = 0
        self.readers = set()
        self.sampler = lru_cache(6)(self._make)

    @staticmethod
    def _make(field, profile, native, vehicle):
        from .lidar import Scanner
        return Scanner(field, profile, native=native, accelerated=native, vehicle=vehicle)

    async def profiles(self, request):
        from .lidar import profiles
        state = json.loads(self.room.packet)
        return web.json_response(profiles((state.get('seatProfiles') or [state['profile']])[0]))

    async def camera_profile(self, request):
        """Calibration-board preview only. Never publish paths or file metadata."""
        from .camera_config import load_camera_config
        state = json.loads(self.room.packet)
        profiles = state.get('seatProfiles') or [state['profile']]
        try:
            seat = int(request.query.get('seat', 0))
        except ValueError:
            raise web.HTTPBadRequest(text='无效驾驶席')
        if not 0 <= seat < len(profiles):
            raise web.HTTPBadRequest(text='无效驾驶席')
        profile = profiles[seat]
        if profile not in ('cross', 'sentry'):
            return web.json_response(None)
        try:
            config = await asyncio.to_thread(load_camera_config, profile=profile)
        except (ValueError, OSError):
            return web.json_response(None)
        width, height = config['width'], config['height']
        scale = next(n for n in (8, 6, 5, 4, 3, 2, 1)
                     if width % n == height % n == 0 and (width // n >= 320 or n == 1))
        mount = config['mount']
        return web.json_response(dict(
            id='hikvision', name='Hikvision · 外部配置', width=width, height=height,
            fps=config['fps'], scale=scale, mono=False,
            K=[config['intrinsics'][k] for k in ('fx', 'fy', 'cx', 'cy')],
            D=[config['distortion'][k] for k in ('k1', 'k2', 'p1', 'p2', 'k3')],
            mount={key: mount[key] for key in ('translation_m', 'rpy_deg')}),
            headers={'Cache-Control': 'no-store'})

    async def scan(self, request):
        from .lidar import profiles
        name = request.query.get('profile','odin1')
        native = request.path == '/api/depth'
        if name not in {p['id'] for p in profiles() if not native or p['native_grid']}:
            raise web.HTTPBadRequest(text='未知雷达配置')
        if self.inflight >= 12:
            raise web.HTTPTooManyRequests()
        self.inflight += 1
        try:
            async with self.gate:
                # Use a single immutable packet. Never touch live MuJoCo data here.
                s = json.loads(self.room.packet)
                if not s['ready'] or s['loading']:
                    raise web.HTTPServiceUnavailable()
                try:
                    i = int(request.query.get('seat', '0'))
                    if i < 0:
                        raise ValueError()
                    car = s['cars'][i]
                except (IndexError, ValueError):
                    raise web.HTTPBadRequest(text='驾驶席无效') from None

                def sample():
                    sensor = self.sampler(s['field'], name, native, car.get('profile', s['profile']))
                    sample = sensor.scan_pose(i, s['t'], car['p'], car['q'], binary=native)
                    cloud, raster = sample if native else (sample, None)
                    cloud.update(schema='rm.depth.v1' if native else 'rm.cloud.v1',
                                 field=s['field'], seq=s['seq'], truth={'p':car['p'],'q':car['q']},
                                 imu=car.get('imu'))
                    return json.dumps(cloud, separators=(',', ':'), allow_nan=False), raster
                blob, raster = await asyncio.to_thread(sample)
            if native:
                return web.Response(body=raster,content_type='application/octet-stream',
                                    headers={'Cache-Control':'no-store','X-RM-Depth':blob})
            return web.Response(text=blob, content_type='application/json', headers={'Cache-Control':'no-store'})
        finally:
            self.inflight -= 1

    async def render(self, request):
        if len(self.readers) >= 10:
            raise web.HTTPServiceUnavailable()
        ws = web.WebSocketResponse(max_msg_size=256, heartbeat=12, compress=False)
        await ws.prepare(request)
        self.readers.add(ws)

        async def pump():
            last = None
            try:
                while not ws.closed:
                    msg = self.room.packet
                    if msg is not last:
                        await asyncio.wait_for(ws.send_json(scene(msg)), .5)
                        last = msg
                    await asyncio.sleep(.016)
            except (ConnectionError, RuntimeError, TimeoutError):
                await ws.close()

        sender = asyncio.create_task(pump())
        try:
            async for msg in ws:
                await ws.close(code=1008, message=b"Read only")
        finally:
            sender.cancel()
            await asyncio.gather(sender, return_exceptions=True)
            self.readers.discard(ws)
        return ws
