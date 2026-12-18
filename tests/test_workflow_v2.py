"""Room isolation and process-wide debugging, exercised only over loopback."""
import asyncio
import base64
import gc
import json
from pathlib import Path
import tempfile
import threading
import unittest
from unittest.mock import patch
import weakref

from aiohttp.test_utils import TestClient, TestServer

from arena import cad_package
from arena.debug_lock import Conflict, Debugger, DebugLocks
from arena.rooms import RoomManager
from arena.session import Room
from server import application, MANAGER
from tests.test_cad_import_pipeline import write_fixture
from tools.import_cad_robot import convert


KEY = 'room-api-test'
ACQUIRE = '/api/debug-lock/acquire'
RELEASE = '/api/debug-lock/release'
STATUS = '/api/debug-lock/status'
SAMPLE = {'model_key': 'profile:sample'}
TUNE = {'seat': 0, 'tune': {'chassis_mass_kg': 17}}


def identity(name):
    return {'X-Debugger-Id': name, 'X-Debugger-Token': name[0]*32}


class Coordination(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.tmp = Path(self.enterContext(tempfile.TemporaryDirectory()))
        self.enterContext(patch.object(cad_package, 'ROOT', self.tmp/'custom'))
        self.default = Room('ul1', self.tmp/'records')
        app = application(self.default, key=KEY, max_rooms=3)
        self.manager = app[MANAGER]
        self.client = await self.enterAsyncContext(TestClient(TestServer(app)))
        async with asyncio.timeout(6):
            while self.default.loading:
                await asyncio.sleep(.01)

    async def call(self, path, data=None, *, method=None, room=None, who='Alice', status=200):
        query = {'key': KEY}
        if room:
            query['room'] = room
        async with self.client.request(method or ('POST' if data is not None else 'GET'), path,
                                       params=query, json=data,
                                       headers=identity(who) if isinstance(who, str) else who) as response:
            self.assertEqual(response.status, status, await response.text())
            self.assertEqual(response.headers['Cache-Control'], 'no-store')
            return await response.json()

    async def socket(self, room='default'):
        ws = await self.client.ws_connect('/ws', params=dict(key=KEY, room=room))
        self.addAsyncCleanup(ws.close)
        hello = await ws.receive_json()
        self.assertEqual(hello['room'], room)
        return ws, hello

    async def frame(self, ws, predicate):
        async with asyncio.timeout(8):
            while True:
                msg = await ws.receive_json()
                self.assertNotEqual(msg['type'], 'error', msg)
                if msg['type'] == 'state' and predicate(msg):
                    return msg

    async def test_cap_race_isolation_replay_idle_and_reclamation(self):
        listing = await self.call('/api/rooms')
        self.assertEqual((listing['count'], listing['max_rooms'], listing['rooms'][0]['id']), (1, 3, 'default'))
        await self.call('/api/rooms', dict(id='lab', field='ul1', seatProfiles=['sample', 'heavy']), status=201)
        # Only one of eight concurrent applicants can consume the last slot.
        async def compete(i):
            async with self.client.post('/api/rooms?key='+KEY, json=dict(id='team'+str(i))) as response:
                return response.status, await response.json()
        results = await asyncio.gather(*(compete(i) for i in range(8)))
        self.assertEqual(sorted(s for s, data in results), [201] + [429]*7)
        for status, data in results:
            if status == 429:
                self.assertEqual(data['reason'], '已达到房间数上限 (3/3)，请加入现有房间或关闭空闲房间')
        self.assertTrue((await self.call('/api/rooms'))['full'])
        await self.call('/api/rooms/default', method='DELETE', status=400)
        lab = self.manager.slots['lab']
        ref = weakref.ref(lab.room.world)
        self.assertIsNot(lab.room.world.model, self.default.world.model)
        self.assertNotEqual(lab.room.file(), self.default.file())
        for url in ('/api/status', '/api/flash/status'):
            self.assertTrue((await self.call(url, room='lab'))['paused'])
        ws, _ = await self.socket('lab')
        await ws.send_json(dict(type='seat', i=0))
        await ws.send_json(dict(type='record', value=True))
        await self.frame(ws, lambda s:s['mode']=='record' and s['t']>.12)
        await ws.send_json(dict(type='record', value=False))
        await self.frame(ws, lambda s:s['hasReplay'])
        archive = await self.call('/api/replay', room='lab')
        self.assertEqual(archive['seatProfiles'], ['sample','heavy'])
        self.assertEqual((await self.client.get('/api/replay?key='+KEY)).status, 404)
        self.assertEqual((await self.call('/api/status'))['t'], 0)
        render = await self.client.ws_connect('/render?key='+KEY+'&room=lab')
        self.assertEqual((await render.receive_json())['profile'], 'mixed')
        await render.close()
        await ws.close()
        async with asyncio.timeout(5):
            while lab.room.members or lab.clients:
                await asyncio.sleep(.01)
        await asyncio.sleep(.12)
        idle = lab.room.packet
        await asyncio.sleep(.15)
        self.assertIs(lab.room.packet, idle)
        # A queued HTTP request also wakes the sleeping worker.
        tuned = await self.call('/api/flash', TUNE, room='lab')
        self.assertEqual(tuned['revision'], 1)
        self.assertEqual((await self.call('/api/flash/status'))['seats'][0]['revision'], 0)
        await self.call('/api/rooms/lab', method='DELETE')
        self.assertFalse(lab.engine.is_alive())
        self.assertNotIn(lab.engine, threading.enumerate())
        self.assertIsNone(lab.room.world)
        gc.collect()
        self.assertIsNone(ref())
        await self.call('/api/status', room='lab', status=404)
        await self.call('/api/rooms', {'id':'reused'}, status=201)
        self.assertEqual((await self.call('/api/rooms'))['count'], 3)

    async def test_key_origin_schema_and_unknown_room_fail_closed(self):
        for path, method in [('/api/rooms','GET'),('/api/rooms','POST'),('/api/rooms/default','DELETE'),
                             (STATUS,'GET'),(ACQUIRE,'POST'),(RELEASE,'POST')]:
            self.assertEqual((await self.client.request(method, path)).status, 403)
            denied = await self.client.request(method, path+'?key='+KEY,
                                               headers={'Origin':'https://example.invalid'})
            self.assertEqual(denied.status, 403)
        for data in [dict(id='../bad'),dict(id='a/b'),dict(field='bad'),dict(profile='custom:missing'),
                     dict(seatProfiles=None),dict(seatProfiles=['sample']),dict(id='default'),dict(raw='<xml/>')]:
            await self.call('/api/rooms', data, status=400)
        for data in [dict(model_key='custom:../x'),dict(model_key='profile:mixed'),dict(seat=True),
                     dict(seat=-1),dict(seat=0, renew='no'),dict(SAMPLE, seat=0),dict(SAMPLE, ttl=999)]:
            await self.call(ACQUIRE, data, status=400)
        await self.call('/api/flash',dict(TUNE, model_key='profile:heavy'),status=400)
        await self.call('/api/flash',dict(TUNE, tune=dict(chassis_mass_kg=400)),status=400)
        self.assertEqual((await self.call(STATUS))['locks'], [])
        for path in ['/ws','/render','/api/auth','/api/profiles','/api/camera-profile','/api/lidar',
                     '/api/depth','/api/flash/status','/api/status','/api/robots','/api/replay']:
            await self.call(path, room='unknown', status=404)
        self.assertEqual((await self.client.get('/api/status?key='+KEY+'&room=a&room=b')).status, 400)

    async def test_cross_room_conflict_different_model_release_and_expiry(self):
        await self.call('/api/rooms', dict(id='two', seatProfiles=['sample','heavy']), status=201)
        got = await self.call(ACQUIRE, SAMPLE)
        self.assertTrue(got['acquired'])
        self.assertEqual((got['remaining_s'], got['debugger_id']), (120,'Alice'))
        for room in ('default', 'two'):
            for path,data in [(ACQUIRE,SAMPLE), (RELEASE,SAMPLE), ('/api/flash',TUNE),
                              ('/api/flash',dict(seat=1, profile='sample')),('/api/flash/rollback',dict(seat=0))]:
                response = await self.call(path, data, who='Bob', room=room, status=409)
                self.assertRegex(response['reason'], r'profile:sample.*Alice.*剩余 \d+ 秒')
        # A display name copied from the status response grants no capability.
        impostor = {**identity('Bob'), 'X-Debugger-Id':'Alice'}
        await self.call(RELEASE, SAMPLE, who=impostor, status=409)
        a,b = await asyncio.gather(self.call('/api/flash',TUNE),
                                   self.call('/api/flash',dict(TUNE, seat=1),room='two',who='Bob'))
        self.assertEqual((a['model_key'], b['model_key']), ('profile:sample','profile:heavy'))
        locks = (await self.call(STATUS))['locks']
        self.assertEqual({x['debugger_id'] for x in locks}, {'Alice','Bob'})
        self.assertNotIn('A'*32,json.dumps(locks))
        await self.call(RELEASE, SAMPLE)
        await self.call('/api/flash',TUNE,room='two',who='Bob')
        await self.call(RELEASE,SAMPLE,room='two',who='Bob')
        self.manager.locks.ttl = .45
        await self.call(ACQUIRE, SAMPLE)
        await asyncio.sleep(.27)
        self.assertFalse((await self.call(ACQUIRE, dict(SAMPLE,renew=True)))['acquired'])
        await asyncio.sleep(.24)
        await self.call(ACQUIRE,SAMPLE,who='Bob',status=409)
        await asyncio.sleep(.27)
        self.assertTrue((await self.call(ACQUIRE,SAMPLE,who='Bob'))['acquired'])

    async def test_guest_debug_and_websocket_ownership(self):
        host, first = await self.socket()
        guest, second = await self.socket()
        self.assertTrue(first['admin'])
        self.assertFalse(second['admin'])
        auth = {'X-Debugger-Id':second['id'], 'X-Debugger-Token':second['debugToken']}
        await guest.send_json(dict(type='pause',value=True))
        paused = await self.frame(host, lambda s:s['paused'])
        await guest.send_json(dict(type='reset'))
        await self.frame(host, lambda s:s['roundId']>paused['roundId'] and not s['paused'])
        await guest.send_json(dict(type='lineup',seatProfiles=['heavy','sample']))
        await self.frame(host,lambda s:s['seatProfiles']==['heavy','sample'])
        await guest.send_json(dict(type='profile',profile='sample'))
        await self.frame(guest,lambda s:s['profile']=='sample' and s['roundId']>=paused['roundId']+3)
        await guest.send_json(dict(type='seat',i=1))
        await self.frame(host,lambda s:s['cars'][1]['driver']==second['id'])
        await self.call('/api/flash', TUNE, who=auth)
        live = await self.frame(host,lambda s:s['debugLocks'])
        self.assertEqual(live['debugLocks'][0]['debugger_id'],second['id'])
        self.assertNotIn(second['debugToken'],json.dumps(live))
        await host.send_json(dict(type='seat',i=0))
        await host.send_json(dict(type='vehicle',seat=0,definition=None))
        async with asyncio.timeout(5):
            while (msg:=await host.receive_json())['type']!='error':
                pass
        self.assertIn(second['id'],msg['message'])
        await self.call('/api/flash/rollback',dict(seat=0),who=auth)
        await guest.close()
        await self.frame(host,lambda s:not s['debugLocks'])
        await self.call(ACQUIRE,SAMPLE,who=auth,status=400)
        await host.send_json(dict(type='vehicle',seat=0,definition=None))
        await self.frame(host,lambda s:s['debugLocks'] and s['debugLocks'][0]['debugger_id']==first['id'])
        await self.call('/api/flash',TUNE,who='Bob',status=409)

    async def test_custom_upload_cannot_steal_lease_or_overwrite_model(self):
        await self.call('/api/rooms',dict(id='two'),status=201)
        src=write_fixture(self.tmp)
        def upload(mass):
            model, glb, _=convert(src,dict(id='team',mass_kg=mass))
            return dict(seat=0,robot=dict(model=model,glb=base64.b64encode(glb).decode()))
        await self.call('/api/flash',upload(16))
        await self.call('/api/flash',upload(16),room='two',who='Bob',status=409)
        await self.call('/api/flash',upload(17),room='two',who='Bob',status=409)
        await self.call(RELEASE,dict(model_key='custom:team'))
        await self.call('/api/flash',upload(17),room='two',who='Bob',status=400)
        self.assertAlmostEqual(cad_package.load('team')['mass_kg'],16,places=10)
        await self.call('/api/flash',upload(16),room='two',who='Bob')
        await self.call('/api/flash/rollback',{'seat':0},status=409)
        self.assertEqual(self.default.world.profile,'custom:team')

    async def test_idle_reaper_does_not_remove_default_or_connected_rooms(self):
        self.manager.idle_timeout = .2
        reaper = asyncio.create_task(self.manager.reap())
        try:
            await self.call('/api/rooms',dict(id='busy'),status=201)
            ws,_ = await self.socket('busy')
            await self.call('/api/rooms',dict(id='empty'),status=201)
            async with asyncio.timeout(5):
                while 'empty' in self.manager.slots:
                    await asyncio.sleep(.05)
            self.assertEqual(set(self.manager.slots),{'default','busy'})
            await ws.close()
            async with asyncio.timeout(5):
                while 'busy' in self.manager.slots:
                    await asyncio.sleep(.05)
        finally:
            reaper.cancel()
            await asyncio.gather(reaper,return_exceptions=True)


class Leases(unittest.TestCase):
    def test_room_limit_and_atomic_pins(self):
        for cap in (0,17,1.5,True):
            with self.assertRaises(ValueError):
                RoomManager(cap)
        clock = [0.]
        table = DebugLocks(1,clock=lambda:clock[0])
        a,b = Debugger('A','a'), Debugger('B','b')
        with table.editing('profile:sample',a,'default',restore='profile:heavy'):
            clock[0] += 5
            for key in ('profile:sample','profile:heavy'):
                with self.assertRaises(Conflict):
                    table.acquire(key,b,'two')
            table.acquire('profile:cross',b,'two')
        table.acquire('profile:heavy',b,'two')
        with self.assertRaises(Conflict):
            table.acquire('profile:sample',b,'two')
        with self.assertRaises(RuntimeError):
            with table.editing('profile:sentry',a,'default'):
                raise RuntimeError('reject transaction')
        self.assertTrue(table.acquire('profile:sentry',b,'two')['acquired'])
