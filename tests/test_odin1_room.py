"""Ownership, dead man switch, lifecycle and local WebSocket contract."""
import asyncio
import json
import math
import tempfile
import unittest

from aiohttp.test_utils import TestClient, TestServer

from arena.cart import load_profile
from arena.nav_adapter import NavigationSensors
from arena.session import Room
from arena.world import World
from server import application


ON = dict(type='navigation', seat=0, enabled=True, mode='patrol')
OFF = dict(type='navigation', seat=0, enabled=False)


class NavigationRoom(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        r = self.room = Room('ul3', tmp.name)
        r.load()
        for uid in ('host', 'driver', 'observer'):
            r.command(uid, dict(type='_join'), 0.)
        r.command('host', dict(type='seat', i=1), 0.)
        r.command('driver', dict(type='seat', i=0), 0.)

    def status(self):
        self.room.publish()
        return json.loads(self.room.packet).get('navigation')

    def test_driver_only_and_explicit_switch(self):
        r = self.room
        for uid, msg in [('host', ON), ('observer', ON), ('driver', ON | dict(seat=False)),
                         ('driver', ON | dict(enabled=1)), ('driver', ON | dict(mode='unknown'))]:
            with self.assertRaises(ValueError):
                r.command(uid, msg, 0.)
        r.command('driver', ON, 0.)
        with self.assertRaises(ValueError):
            r.command('host', OFF, 0.)
        r.command('host', dict(type='input', brake=True), 0.)
        r.command('observer', dict(type='_quit'), 0.)
        r.advance(.1, 50)
        self.assertEqual(self.status()['state'], 'scanning')
        r.command('driver', ON | dict(mode='hold'), .1)
        self.assertEqual(self.status()['mode'], 'center')
        r.command('driver', OFF, .2)
        r.advance(.4, 300)
        self.assertFalse(self.status()['enabled'])
        self.assertLess(math.hypot(*r.world.data.qvel[:2]), .01)
        for message in (dict(type='seat', i=-1), dict(type='_quit')):
            r.command('driver', ON, .5)
            r.command('driver', message, .6)
            self.assertFalse(self.status()['enabled'])
            if message['type'] == 'seat':
                r.command('driver', dict(type='seat', i=0), .7)

    def test_neutral_lease_brake_and_manual_takeover(self):
        r = self.room
        r.command('driver', ON, 0.)
        for step in range(1, 9):
            r.command('driver', dict(type='input'), step*.1)
            r.advance(step*.1, 50)
        self.assertTrue(self.status()['enabled'])
        self.assertGreater(abs(r.world.data.qvel[5]), .3)
        r.advance(1.06, 250)
        self.assertFalse(self.status()['enabled'])
        self.assertLess(math.hypot(*r.world.data.qvel[:2]), .01)
        for t, controls in enumerate((dict(brake=True), dict(f=1), dict(l=-1), dict(r=.5), dict(boost=True)), 2):
            r.command('driver', ON, t)
            r.command('driver', dict(type='input', **controls), t+.1)
            self.assertFalse(self.status()['enabled'])
            with self.assertRaises(ValueError):
                r.command('driver', ON, t+.11)
        r.command('driver', ON, 8.)
        r.command('driver', dict(type='input'), 8.3)
        self.assertFalse(self.status()['enabled'])

    def test_delay_takeover_reenable_and_reset_track_one_round(self):
        r = self.room
        tracker = r.navigation.tracker
        sensor = r.navigation.sensors
        for i in range(18):
            t = .1*i
            r.command('driver', dict(type='input', f=1., r=.25), t)
            r.advance(t, 50)
        r.command('driver', dict(type='input'), 1.8)
        r.advance(1.8, 80)
        self.assertIsNone(r.navigation.driver)
        self.assertGreater(math.dist(tracker.home, tracker.pose.xy), .6)
        self.assertLess(math.dist(tracker.pose.xy, r.world.data.qpos[:2]), .02)
        self.assertGreater(tracker.pose.matches, 20)
        seen = tracker.grid.seen.sum()
        for i, mode in enumerate(('auto', 'center', 'patrol', 'supply')):
            t = 2. + i*.1
            before = tracker.pose.xy
            r.command('driver', ON | dict(mode=mode), t)
            self.assertIs(r.navigation.driver, tracker)
            self.assertEqual(tracker.pose.xy, before)
            r.advance(t, 50)
            self.assertLess(math.dist(tracker.pose.xy, r.world.data.qpos[:2]), .02)
        r.command('driver', dict(type='input', f=.8), 2.4)
        self.assertIsNone(r.navigation.driver)
        before = tracker.pose.xy
        for i in range(10):
            t = 2.4+i*.1
            r.command('driver', dict(type='input', f=.8), t)
            r.advance(t, 50)
        r.command('driver', dict(type='input'), 3.4)
        self.assertGreater(math.dist(before, tracker.pose.xy), .2)
        self.assertGreater(tracker.grid.seen.sum(), seen)
        self.assertLess(math.dist(tracker.pose.xy, r.world.data.qpos[:2]), .02)
        r.command('driver', dict(type='navigation', enabled=True, seat=0), 3.4)
        self.assertIs(r.navigation.driver, tracker)
        self.assertIs(r.navigation.sensors, sensor)
        self.assertEqual(self.status()['mode'], 'auto')
        self.assertEqual(tracker.scans, math.ceil(r.world.tick*15/500))
        r.command('host', dict(type='reset'), 3.5)
        self.assertIsNot(r.navigation.tracker, tracker)
        self.assertEqual(self.status()['seen'], 0)

    def test_missing_encoder_history_disables_only_navigation(self):
        r = self.room
        for steps in (0, 50):
            with self.subTest(observed_steps=steps):
                r.command('host', dict(type='reset'), 0.)
                r.command('driver', ON, 0.)
                if steps:
                    r.advance(.05, steps)
                r.world.tick += 100
                r.advance(.1, 5)
                self.assertIsNone(r.navigation.tracker)
                self.assertFalse(self.status()['enabled'])
                with self.assertRaisesRegex(ValueError, '开局传感器'):
                    r.command('driver', ON, .11)
                r.command('driver', dict(type='input', f=.6), .12)
                r.advance(.15, 50)
                self.assertGreater(math.hypot(*r.world.data.qvel[:2]), .05)
                r.command('host', dict(type='reset'), .2)
                r.command('driver', ON, .21)
                r.advance(.22, 1)
                self.assertTrue(self.status()['enabled'])
                self.assertEqual(r.navigation.tracker.scans, 1)

    def test_pause_reset_replay_reload_and_end(self):
        r = self.room
        for msg in (dict(type='pause', value=True), dict(type='reset'),
                    dict(type='timing', timing='free'), dict(type='timing', timing='match')):
            r.command('driver', ON, 0.)
            r.command('host', msg, .1)
            self.assertFalse(self.status()['enabled'])
            if r.paused:
                with self.assertRaises(ValueError):
                    r.command('driver', ON, .2)
                r.command('host', dict(type='pause', value=False), .3)
        r.command('driver', ON, 1.)
        r.start_record()
        r.advance(1.1, 50)
        r.replay(True)
        with self.assertRaises(ValueError):
            r.command('driver', ON, 1.2)
        r.replay(False)
        self.assertFalse(self.status()['enabled'])
        r.command('driver', ON, 2.)
        r.world.tick = r.world.duration * 500 - 1
        r.advance(2.01, 10)
        self.assertTrue(r.paused)
        self.assertFalse(self.status()['enabled'])
        r.command('host', dict(type='reset'), 3.)
        r.command('driver', ON, 3.)
        r.command('host', dict(type='relief', value=True), 3.1)
        self.assertFalse(self.status()['enabled'])
        with self.assertRaises(ValueError):
            r.command('driver', ON, 3.2)
        r.load()
        self.assertFalse(self.status()['enabled'])
        self.assertEqual(r.members['driver'], -1)

    def test_unsupported_chassis_and_field(self):
        r = self.room
        r.command('driver', ON, 0.)
        r.command('driver', dict(type='vehicle', seat=0, definition=load_profile().as_dict()), .1)
        self.assertIsNone(self.status())
        self.assertIsNone(r.navigation.driver)
        with self.assertRaises(ValueError):
            r.command('driver', ON, .2)
        for world in (World('ul1'), World('ul3', profile='heavy')):
            with self.assertRaises(ValueError):
                NavigationSensors(world)


class NavigationSocket(unittest.IsolatedAsyncioTestCase):
    async def test_local_ui_and_api(self):
        with tempfile.TemporaryDirectory() as folder:
            room = Room('ul3', folder)
            async with TestClient(TestServer(application(room))) as client:
                script = await client.get('/navigation.js')
                self.assertEqual(script.status, 200)
                self.assertIn('mountNavigation', await script.text())
                async with client.ws_connect('/ws') as ws:
                    async def receive(predicate):
                        async with asyncio.timeout(6):
                            while True:
                                event = await ws.receive_json()
                                self.assertNotEqual(event['type'], 'error', event)
                                if predicate(event):
                                    return event
                    await receive(lambda e: e.get('navigation', {}).get('state') == 'off')
                    await ws.send_json(dict(type='seat', i=0))
                    await ws.send_json(dict(type='navigation', seat=0, enabled=True))
                    state = await receive(lambda e: e.get('navigation', {}).get('state') == 'scanning')
                    self.assertGreater(state['navigation']['returns'], 0)
                    self.assertEqual(state['navigation']['mode'], 'auto')
                    self.assertEqual(state['navigation']['fsm'], 'explore')
                    self.assertGreater(state['navigation']['seen'], 0)
                    self.assertEqual(len(state['navigation']['pose']), 3)
                    await ws.send_json(OFF)
                    await receive(lambda e: e.get('navigation', {}).get('state') == 'off')
