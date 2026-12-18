import asyncio
import ipaddress
import tempfile
import unittest
import json
import math
from aiohttp.test_utils import TestClient, TestServer
from server import application, Room


async def receive(ws, key):
    async with asyncio.timeout(6):
        while True:
            event = await ws.receive_json()
            if key(event):
                return event


class Sensors(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.room = Room('ul3', self.tmp.name)
        self.c = TestClient(TestServer(application(self.room, peer=ipaddress.IPv4Address('10.0.0.8'))))
        await self.c.start_server()
        await self.ready()

    async def ready(self):
        async with asyncio.timeout(6):
            while not (await (await self.c.get('/api/status')).json())['ok']:
                await asyncio.sleep(.05)

    async def asyncTearDown(self):
        await self.c.close()
        self.tmp.cleanup()

    async def test_snapshot_routing_and_accel(self):
        packs = await (await self.c.get('/api/profiles')).json()
        self.assertEqual(len(packs),3)
        for p in packs:
            r=await self.c.get('/api/lidar',params={'seat':1,'profile':p['id']})
            s=await r.json()
            self.assertEqual(s['seat'],1)
            self.assertEqual(len(s['xyz']),3*s['count'])
            self.assertEqual(s['rays'],p['rays'])
            self.assertAlmostEqual(math.hypot(*s['imu']['accel']),9.81,delta=.03)
            self.assertEqual(s['t'],0)
            self.assertEqual(s['schema'],'rm.cloud.v1')
        for qp in ('seat=-1','seat=no','seat=6','profile=missing'):
            self.assertEqual((await self.c.get('/api/lidar?'+qp)).status,400)

    async def test_native(self):
        r=await self.c.get('/api/depth?seat=1&profile=odin1')
        m=json.loads(r.headers['X-RM-Depth'])
        self.assertEqual(m['schema'],'rm.depth.v1')
        self.assertEqual((m['width'],m['height'],m['seat']),(240,180,1))
        self.assertEqual(len(await r.read()),2*m['rays'])
        self.assertEqual((await self.c.get('/api/depth?profile=mid360')).status,400)

    async def test_viewer_is_read_only(self):
        w=await self.c.ws_connect('/render')
        scene=await w.receive_json()
        self.assertEqual(scene['schema'],'rm.scene.v1')
        self.assertNotIn('driver',scene['vehicles'][0])
        self.assertEqual((await (await self.c.get('/api/status')).json())['clients'],0)
        await w.send_json({'type':'seat','i':0})
        async with asyncio.timeout(3):
            while not w.closed:
                await w.receive()
        self.assertEqual(w.close_code,1008)
        self.assertEqual(self.room.world.tick,0)

    async def test_lan_auth(self):
        self.assertEqual((await self.c.post('/api/invite')).status,405)
        with tempfile.TemporaryDirectory() as folder:
            async with TestClient(TestServer(application(Room('ul1',folder),key='abcdef'))) as c:
                for path in ('/render','/api/profiles','/api/status','/ws','/api/depth','/api/lidar','/api/replay'):
                    self.assertEqual((await c.get(path)).status,403)
                self.assertEqual((await c.get('/api/profiles?key=abcdef')).status,200)

    async def test_read_only_control_scores_and_replay(self):
        async with self.c.ws_connect('/ws') as host, self.c.ws_connect('/ws') as guest:
            self.assertTrue((await host.receive_json())['admin'])
            self.assertFalse((await guest.receive_json())['admin'])
            await host.send_json({'type':'record','value':True})
            await host.send_json({'type':'seat','i':0})
            live=await receive(host,lambda v:v.get('mode')=='record' and v['t']>.1)
            self.assertEqual(live['duration'],300)
            self.assertEqual(live['scores'],[600,600])
            self.assertEqual([z['id'] for z in live['zones']],['red_high','center','blue_high'])
            self.assertTrue(all(z['owner'] is None for z in live['zones']))
            for ws in (host,guest):
                await ws.send_json({'type':'adjust','team':0,'delta':-1})
                await receive(ws,lambda v:v.get('type')=='error')
            await host.send_json({'type':'record','value':False})
            end=await receive(host,lambda v:v.get('hasReplay'))
            self.assertEqual(end['scores'],live['scores'])
            rec=await (await self.c.get('/api/replay')).json()
            self.assertNotIn('adjustments',rec)
            self.assertFalse(rec['free'])
            self.assertEqual(rec['duration'],300)
            self.assertGreater(len(rec['frames']),1)
            for frame in rec['frames']:
                self.assertEqual(frame['scores'],live['scores'])
                self.assertEqual(frame['zones'],live['zones'])
            await host.send_json({'type':'replay','value':True})
            replay=await receive(host,lambda v:v.get('mode')=='replay')
            self.assertEqual(replay['zones'],live['zones'])
            self.assertEqual(replay['scores'],live['scores'])
            await host.send_json({'type':'adjust','team':0,'delta':1})
            await receive(host,lambda v:v.get('type')=='error')

    async def test_anyone_can_change_timing_and_preserve_seat(self):
        async with self.c.ws_connect('/ws') as host, self.c.ws_connect('/ws') as guest:
            uid=(await host.receive_json())['id']
            await host.send_json({'type':'seat','i':0})
            await receive(host,lambda v:v.get('t',0)>.05)
            for ws,timing in ((guest,'invalid'),(host,'invalid')):
                await ws.send_json({'type':'timing','timing':timing})
                await receive(ws,lambda v:v.get('type')=='error')
            status=await (await self.c.get('/api/status')).json()
            self.assertEqual((status['free'],status['duration']),(False,300))
            await guest.send_json({'type':'timing','timing':'free'})
            free=await receive(guest,lambda v:v.get('free'))
            self.assertIsNone(free['duration'])
            self.assertEqual(free['scores'],[None,None])
            self.assertEqual(free['heldSeconds'],{'red':0,'blue':0})
            self.assertEqual(free['cars'][0]['driver'],uid)
            await host.send_json({'type':'timing','timing':'match'})
            match=await receive(guest,lambda v:v.get('free') is False)
            self.assertEqual(match['duration'],300)
            self.assertEqual(match['scores'],[600,600])
            self.assertEqual(match['heldSeconds'],{})
            self.assertEqual(match['cars'][0]['driver'],uid)

    async def test_delivery(self):
        for path in ('lab.css','comparison.js','camera.js','drive-worker.js','lab.js','vendor/aruco/aruco.js',
                     'team.wasm','comfort.wasm'):
            r=await self.c.get('/'+path)
            self.assertEqual(r.status,200,path)
            if path.endswith('wasm'):
                self.assertEqual(r.content_type,'application/wasm')
                self.assertTrue((await r.read()).startswith(b'\0asm'))
            else:
                await r.read()
        self.assertEqual((await self.c.get('/profiles/control/team.cpp')).status,404)
