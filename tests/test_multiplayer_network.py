"""Ephemeral loopback rooms. Model FIFO message delays, never shape host traffic."""
import asyncio
import json
import math
from pathlib import Path
import random
import secrets
import tempfile
import time
import unittest

from aiohttp import WSServerHandshakeError
from aiohttp.test_utils import TestClient, TestServer

from arena.session import Room
from arena.world import World
from server import application, https_origin, read_key


async def state(ws, predicate):
    async with asyncio.timeout(6):
        while True:
            event = await ws.receive_json()
            if event['type'] == 'error' or event.get('error'):
                raise AssertionError(event)
            if event['type'] == 'state' and predicate(event):
                return event


class Access(unittest.IsolatedAsyncioTestCase):
    async def test_exact_lan_hosts(self):
        hosts = ['Room.local:8765', 'second.local:8765']
        with self.assertRaises(ValueError):
            application(None, allow_hosts=hosts)
        for bad in ['*.local', 'room.local:65536', 'user@room.local', 'room.local/']:
            with self.assertRaises(ValueError):
                application(None, key='test', allow_hosts=[bad])
        with tempfile.TemporaryDirectory() as folder:
            app = application(Room('ul1', folder), key='test', allow_hosts=hosts)
            async with TestClient(TestServer(app)) as client:
                for host in ['room.local:8765', 'second.local:8765']:
                    headers = {'Host': host, 'Origin': 'http://' + host}
                    self.assertEqual((await client.get('/api/auth', headers=headers)).status, 403)
                    async with client.ws_connect('/ws?key=test', headers=headers) as ws:
                        self.assertEqual((await ws.receive_json())['type'], 'hello')
                for bad in [dict(Host='room.local'), dict(Host='x.room.local:8765'),
                            dict(Host=hosts[0], Origin='http://second.local:8765'), dict(Host=hosts[0])]:
                    with self.assertRaises(WSServerHandshakeError) as error:
                        await client.ws_connect('/ws?key=test', headers=bad)
                    self.assertEqual(error.exception.status, 403)

    async def test_key_file_and_proxy(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'room.key'
            path.write_text(secrets.token_urlsafe(32) + '\n')
            key = read_key(path)
            origin = 'https://room.example.org:9443'
            headers = {'Host': 'room.example.org:9443', 'Origin': origin}
            app = application(Room('ul1', folder), key=key, public_origin=origin)
            async with TestClient(TestServer(app)) as client:
                for query, reason in [('', 'missing_key'), ('?key=wrong', 'invalid_key')]:
                    r = await client.get('/api/auth'+query)
                    self.assertEqual((r.status, (await r.json())['reason']), (403, reason))
                    with self.assertRaises(WSServerHandshakeError) as error:
                        await client.ws_connect('/ws'+query)
                    self.assertEqual(error.exception.status, 403)
                query = '?key='+key
                for bad in [dict(Host='other.example.org'), dict(Host='room.example.org'),
                            dict(Origin='http://room.example.org:9443'), dict(Origin='null'),
                            dict(Origin=origin+'/path'), dict(Origin='https://room.example.org')]:
                    r = await client.get('/api/auth'+query, headers=headers | bad)
                    self.assertEqual(r.status, 403)
                with self.assertRaises(WSServerHandshakeError) as error:
                    await client.ws_connect('/ws'+query, headers={'Host': headers['Host']})
                self.assertEqual(error.exception.status, 403)
                r = await client.get('/api/auth'+query, headers=headers)
                self.assertEqual(await r.json(), dict(ok=True, access='keyed', publicOrigin=origin))
                self.assertEqual(r.headers['Cache-Control'], 'no-store')
                async with client.ws_connect('/ws'+query, headers=headers) as one, client.ws_connect('/ws'+query) as two:
                    a, b = await one.receive_json(), await two.receive_json()
                    self.assertNotEqual(a['id'], b['id'])
                    self.assertTrue(a['admin'] and not b['admin'])
                    await state(one, lambda s: s['ready'])
                    self.assertEqual((await (await client.get('/api/status'+query)).json())['clients'], 2)

    async def test_full_room(self):
        with tempfile.TemporaryDirectory() as folder:
            async with TestClient(TestServer(application(Room('ul1', folder)))) as client:
                sockets = [await client.ws_connect('/ws') for _ in range(32)]
                r = await client.get('/api/auth')
                self.assertEqual((r.status, (await r.json())['reason']), (503, 'room_full'))
                await asyncio.gather(*(ws.close() for ws in sockets))

    def test_no_unkeyed_proxy(self):
        for origin in ('http://room.test', 'https://*.test', 'https://a@b', 'https://a:99999',
                       'https://a/path', 'https://a?key=x', 'https://a#b'):
            with self.assertRaises(ValueError):
                https_origin(origin)
        with self.assertRaises(ValueError):
            application(None, public_origin='https://room.test')


class ProbeWorld(World):
    """Count actual transitions into STOP after a driver's first live input."""

    def __init__(self, *args, **kwargs):
        self.braking = [True]*6
        self.expiries = []
        super().__init__(*args, **kwargs)

    def step(self, controls):
        for seat, move in enumerate(controls):
            if move[4] and not self.braking[seat]:
                self.expiries.append(seat)
            self.braking[seat] = move[4]
        super().step(controls)


class ProbeRoom(Room):
    def publish(self):
        super().publish()
        if self.world:
            self.sample = time.monotonic(), self.world.tick, self.seq


class Sparring(unittest.TestCase):
    def test_ack_requires_applied_control(self):
        with tempfile.TemporaryDirectory() as folder:
            room = Room('ul1', folder)
            room.load()
            room.command('a', dict(type='_join'), 0)
            room.command('a', dict(type='seat', i=0), 0)
            room.command('a', dict(type='input', inSeq=1), 0)
            room.publish()
            self.assertIsNone(json.loads(room.packet)['cars'][0]['inputSeq'])
            room.advance(.01, 1)
            room.command('a', dict(type='input', inSeq=2), .02)
            room.advance(.3, 1)
            room.publish()
            self.assertEqual(json.loads(room.packet)['cars'][0]['inputSeq'], 1)
            for invalid in (-1, True, 2**53, '3'):
                with self.assertRaises(ValueError):
                    room.command('a', dict(type='input', inSeq=invalid), .31)
            room.command('a', dict(type='seat', i=1), .4)
            room.publish()
            self.assertEqual([c['inputSeq'] for c in json.loads(room.packet)['cars']], [None, None])

    def test_manual_ul3(self):
        # Use the normal event loop as in production. Asyncio debug stack
        # collection on every callback skews the publication benchmark.
        for drivers, rtt, jitter in [(6, 0, 0), (2, 40, 10), (2, 120, 30), (6, 40, 10), (6, 120, 30)]:
            with self.subTest(drivers=drivers, rtt=rtt), tempfile.TemporaryDirectory() as folder:
                asyncio.run(self.spar(folder, drivers, rtt, jitter))

    async def spar(self, folder, drivers, rtt, jitter):
        room = ProbeRoom('ul3', folder, factory=ProbeWorld, profile='sentry')
        seats = [0, 3] if drivers == 2 else list(range(6))
        async with TestClient(TestServer(application(room, key='test'))) as client:
            sockets = [await client.ws_connect('/ws?key=test', compress=15) for _ in seats]
            for ws, seat in zip(sockets, seats):
                await state(ws, lambda s: s['ready'])
                await ws.send_json(dict(type='seat', i=seat))
            await state(sockets[0], lambda s: all(s['cars'][i]['driver'] for i in seats))
            start = time.monotonic()
            outage = start + (7 if not rtt else 2.5)
            end = outage + .85
            latest = {}
            counts = [0]*6

            async def drive(ws, seat):
                rng = random.Random(100*seat + rtt)
                due = start + seat*.002
                seq = 0
                while due < end:
                    if seat == 0 and outage <= due < outage + .350:
                        due = outage + .350
                    # Waiting serially preserves FIFO when a later sample has less delay.
                    await asyncio.sleep(due + (rtt+rng.uniform(-jitter, jitter))/2000 - time.monotonic())
                    seq += 1
                    await ws.send_json(dict(type='input', inSeq=seq, f=.35, r=.12))
                    due += .016
                latest[seat] = seq

            async def receive(ws, seat):
                rng = random.Random(1000+seat)
                pending = asyncio.Queue()

                async def read():
                    while True:
                        msg = await state(ws, lambda s: True)
                        delay = (rtt+rng.uniform(-jitter, jitter))/2000
                        pending.put_nowait((time.monotonic()+delay, msg))

                reader = asyncio.create_task(read())
                previous = 0
                try:
                    while True:
                        due, s = await pending.get()
                        await asyncio.sleep(max(0, due-time.monotonic()))
                        ack = s['cars'][seat]['inputSeq']
                        if ack is not None:
                            self.assertGreaterEqual(ack, previous)
                            previous = ack
                            counts[seat] += 1
                            if ack == latest.get(seat):
                                return
                finally:
                    reader.cancel()
                    await asyncio.gather(reader, return_exceptions=True)

            async def measure():
                await asyncio.sleep(.5)
                t0, tick0, seq0 = room.sample
                await asyncio.sleep(outage - time.monotonic())
                t1, tick1, seq1 = room.sample
                self.assertEqual(room.world.expiries, [])
                hz, rate = (tick1-tick0)/(t1-t0), (seq1-seq0)/(t1-t0)
                print(f'\nUL3 Sentry {drivers} drivers {rtt}±{jitter} ms: {hz:.1f} Hz, {rate:.2f} states/s', flush=True)
                if drivers == 6:
                    self.assertGreaterEqual(hz, 420)
                    self.assertGreaterEqual(rate, 45)

            async with asyncio.timeout(15), asyncio.TaskGroup() as group:
                group.create_task(measure())
                for ws, seat in zip(sockets, seats):
                    group.create_task(drive(ws, seat))
                    group.create_task(receive(ws, seat))
            self.assertTrue(all(counts[i] > 50 for i in seats))
            self.assertEqual(room.world.expiries, [0])
            self.assertFalse(any(room.world.braking[i] for i in seats))
            self.assertEqual(room.navigation.tracker.scans, 0)

    def test_late_navigation(self):
        for profile in ('sentry', 'sample'):
            with self.subTest(profile=profile), tempfile.TemporaryDirectory() as folder:
                asyncio.run(self.activate(folder, profile))

    async def activate(self, folder, profile):
        room = Room('ul3', folder, profile=profile)
        async with TestClient(TestServer(application(room))) as client, client.ws_connect('/ws') as ws:
            first = await state(ws, lambda s: s['ready'])
            await ws.send_json(dict(type='seat', i=0))
            for i in range(25):
                await ws.send_json(dict(type='input', f=.45, inSeq=i+1))
                await asyncio.sleep(.03)
            await ws.send_json(dict(type='input', inSeq=26))
            before = await state(ws, lambda s: s['cars'][0]['inputSeq'] == 26)
            nav = before['navigation']
            self.assertEqual((nav['scans'], nav['seen']), (0, 0))
            self.assertGreater(math.dist(nav['pose'][:2], first['cars'][0]['p'][:2]), .05)
            self.assertLess(math.dist(nav['pose'][:2], before['cars'][0]['p'][:2]), .08)
            await ws.send_json(dict(type='navigation', seat=0, enabled=True, mode='patrol'))
            after = await state(ws, lambda s: s['navigation']['matches'] > 0)
            self.assertTrue(after['navigation']['enabled'])
            self.assertGreater(after['navigation']['seen'], 0)
            self.assertEqual(first['roundId'], after['roundId'])
