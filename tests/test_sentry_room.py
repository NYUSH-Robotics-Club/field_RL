"""UL3 host navigation, independent manual seats and reset recovery."""
import asyncio
import json
import math
import tempfile
import unittest
from unittest.mock import patch

from aiohttp.test_utils import TestClient, TestServer

from arena.session import Room
from arena.world import World
from server import application

ON = dict(type='navigation', enabled=True, seat=0, mode='autonomous')
OFF = dict(type='navigation', enabled=False, seat=0)


class SentryRoom(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.room = Room('ul3', folder.name, profile='sentry')
        # In-process rooms have no worker loop to release the renderer at exit.
        self.addCleanup(self.room.close_vision)
        self.room.load()
        self.host('_join')
        self.host('seat', i=0)
        self.slot = self.room.navigation

    def host(self, type, **fields):
        self.room.command('host', dict(type=type, **fields), self.room.world.tick / 500)

    def step(self, steps):
        r = self.room
        r.advance(r.world.tick / 500, steps)
        self.assertEqual(self.slot.next_tick, r.world.tick)

    def test_blue_manual_then_red_takeover_and_restart(self):
        w, slot = self.room.world, self.slot
        tracker, sensors = slot.tracker, slot.sensors
        self.host(**ON)
        driver = slot.driver
        self.step(50)
        before = w.frame()['cars']
        self.host('seat', i=3)
        for _ in range(8):
            self.host('input', f=1)
            self.step(50)
            self.assertIs(slot.driver, driver)
        cars = w.frame()['cars']
        self.assertGreater(math.dist(before[3]['p'], cars[3]['p']), .15)
        # The host still drives Blue while Red clears its bay straight ahead.
        self.assertGreater(math.dist(before[0]['p'][:2], cars[0]['p'][:2]), .35)
        self.assertLess(math.dist(before[0]['q'], cars[0]['q']), .05)
        self.assertEqual(slot.status()['mode'], 'autonomous')
        self.host('seat', i=0)
        self.host('input')
        self.assertIs(slot.driver, driver)
        self.host('input', f=1)
        self.assertIsNone(slot.driver)
        self.step(110)
        self.assertGreater(w.carts[0].vx, .25)
        self.host('input')
        self.host(**ON)
        self.step(25)
        self.assertEqual(slot.status()['mode'], 'autonomous')
        self.assertIs(slot.tracker, tracker)
        self.assertIs(slot.sensors, sensors)
        # Tick zero is sampled. The last input to physics is tick - 1.
        self.assertEqual(tracker.scans, 1 + (w.tick - 1) * 15 // 500)

    def test_spectating_pause_and_remote_mode_changes(self):
        r, slot = self.room, self.slot
        self.host(**ON)
        self.host('seat', i=-1)
        self.step(200)
        self.assertEqual(r.world.tick, 200)
        self.host('pause', value=True)
        self.step(100)
        self.assertEqual(r.world.tick, 200)
        self.host('pause', value=False)
        self.host(**dict(ON, mode='patrol'))
        self.step(50)
        self.assertEqual(r.world.tick, 250)
        self.assertEqual(slot.status()['mode'], 'patrol')
        self.host(**OFF)
        self.step(100)
        self.assertEqual(r.world.tick, 250)
        self.host('seat', i=3)
        self.host('input', f=1, yaw_step=.1)
        self.host(**ON)
        self.host(**OFF)
        self.assertEqual(r.controls['host'][1][0], 1)
        self.assertIn('host', r.step_deltas)
        self.host(**ON)
        self.host('_quit')
        self.assertIsNone(slot.driver)

    def test_guest_red_has_priority_and_seat_bound_lease(self):
        r = self.room
        self.host(**ON)
        self.host('seat', i=3)
        r.command('guest', dict(type='_join'), 0)
        for msg in (ON, OFF, dict(type='reset')):
            with self.assertRaises(ValueError):
                r.command('guest', msg, 0)
        r.command('guest', dict(type='seat', i=0), 0)
        r.command('guest', dict(type='input'), .5)
        r.advance(1., 10)
        self.assertTrue(self.slot.status()['hosted'])
        r.command('guest', dict(type='input', brake=True), 1.)
        self.assertIsNone(self.slot.driver)
        r.command('host', OFF, 1.)
        self.assertTrue(r.controls['guest'][1][4])
        with self.assertRaises(ValueError):
            r.command('host', ON, 1.01)
        r.command('guest', dict(type='input'), 1.02)
        r.command('guest', ON, 1.03)
        r.advance(1.3, 10)
        self.assertIsNone(self.slot.driver)
        r.command('guest', ON, 1.31)
        r.command('guest', dict(type='seat', i=-1), 1.32)
        self.assertIsNone(self.slot.driver)

    def test_failed_in_place_reset_rebuilds_same_training_configuration(self):
        r = self.room
        self.host('timing', timing='free')
        self.host('targetMode', value='spin')
        self.host('heatMode', value='practice')
        self.host(**ON)
        self.step(15)
        old = r.world
        with patch.object(old, 'reset', side_effect=RuntimeError('bad state')), self.assertLogs('room'):
            self.host('reset')
        self.assertIsNot(r.world, old)
        self.assertTrue(r.world.free)
        self.assertEqual((r.world.target_mode, r.world.referee.heat_mode), ('spin', 'practice'))
        self.assertEqual((r.world.tick, self.slot.next_tick), (0, 0))
        self.assertIsNone(self.slot.driver)
        self.host(**ON)
        self.step(1)

    def test_reset_all_states(self):
        r, slot = self.room, self.slot
        spawn = [c['p'] for c in r.world.frame()['cars']]
        for state in ('active', 'switched', 'paused', 'ended', 'replay', 'fault', 'spin', 'patrol'):
            with self.subTest(state=state):
                if state in ('spin', 'patrol'):
                    self.host('timing', timing='free')
                    self.host('targetMode', value=state)
                self.host(**ON)
                if state == 'switched':
                    self.host('seat', i=3)
                if state in ('replay', 'fault'):
                    r.start_record()
                self.step(35)
                if state == 'paused':
                    self.host('pause', value=True)
                elif state == 'ended':
                    r.world.league.finished = True
                    self.step(1)
                elif state == 'fault':
                    r.fault = 'failed solve'
                    r.paused = True
                    r.world.data.qpos[0] = float('nan')
                    r.publish()
                elif state == 'replay':
                    r.replay(True)
                seats = r.members.copy()
                tracker, sensors, policy = slot.tracker, slot.sensors, slot.engagement_policy
                self.host('reset')
                r.publish()
                frame = json.loads(r.packet)
                self.assertEqual((frame['t'], r.world.tick, slot.next_tick), (0, 0, 0))
                self.assertFalse(frame['ended'] or frame['paused'] or frame['error'])
                self.assertEqual(frame['mode'], 'drive')
                self.assertEqual([c['p'] for c in frame['cars']], spawn)
                self.assertEqual(r.members, seats)
                self.assertFalse(r.controls or r.step_deltas or slot.driver)
                self.assertIsNot(slot.tracker, tracker)
                self.assertIsNot(slot.sensors, sensors)
                self.assertIsNot(slot.engagement_policy, policy)
                self.assertFalse(policy.status()['ready'])
                self.assertEqual(slot.tracker.scans, 0)
                self.host(**ON)
                self.step(1)
                self.assertEqual(slot.tracker.scans, 1)


class WorkerRecovery(unittest.IsolatedAsyncioTestCase):
    def test_retry_initial_load_when_no_world_is_ready(self):
        def unavailable(*args, **kwargs):
            raise RuntimeError('initial load failed')

        with tempfile.TemporaryDirectory() as folder:
            room = Room('ul3', folder, factory=unavailable, profile='sentry')
            with self.assertLogs('room', level='ERROR'):
                room.load()
            failed = json.loads(room.packet)
            self.assertFalse(failed['ready'] or failed['loading'])
            self.assertTrue(failed['error'])
            room.factory = World
            room.command('host', dict(type='_join'), 0)
            room.command('host', dict(type='reset'), 0)
            self.assertEqual(room.pending, 'ul3')
            room.load()
            self.assertFalse(room.fault)
            self.assertEqual(room.world.tick, 0)

    async def test_reset_still_reaches_worker_after_step_or_snapshot_failure(self):
        class FailingWorld(World):
            failure = None

            def step(self, controls):
                if self.failure == 'step':
                    self.failure = None
                    raise ArithmeticError('injected solve failure')
                super().step(controls)

            def frame(self):
                packet = super().frame()
                if self.failure == 'snapshot':
                    self.failure = None
                    packet['cars'][0]['v'] = float('nan')
                return packet

        with tempfile.TemporaryDirectory() as folder:
            room = Room('ul3', folder, factory=FailingWorld, profile='sentry')
            async with TestClient(TestServer(application(room))) as client, client.ws_connect('/ws') as ws:
                async def wait_for(predicate):
                    async with asyncio.timeout(10):
                        while True:
                            state = await ws.receive_json()
                            if state['type'] == 'state' and predicate(state):
                                return state

                await wait_for(lambda s: s['ready'])
                await ws.send_json(dict(type='seat', i=0))
                for failure in ('step', 'snapshot'):
                    await ws.send_json(ON)
                    await wait_for(lambda s: s['navigation']['enabled'])
                    with self.assertLogs('room', level='ERROR'):
                        room.world.failure = failure
                        fault = await wait_for(lambda s: s['error'])
                    self.assertTrue(fault['paused'])
                    for _ in range(180):
                        await ws.send_json(dict(type='input'))
                    await ws.send_json(dict(type='reset'))
                    fresh = await wait_for(lambda s: s['roundId'] > fault['roundId'])
                    self.assertFalse(fresh['error'] or fresh['paused'] or fresh['navigation']['enabled'])
                    self.assertLess(fresh['t'], .2)
                    self.assertTrue((await client.get('/api/status')).ok)
