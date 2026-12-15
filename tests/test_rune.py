"""Passive UC display tests. Real UC worlds use the local reference cache."""
import asyncio
import json
import tempfile
import unittest

from aiohttp.test_utils import TestClient, TestServer

from arena.rune import rune_display
from arena.session import Room
from server import application
from tools.scene import PROJECT, REVISION

cached = unittest.skipUnless((PROJECT / '.cache' / (REVISION + '.zip')).is_file(),
                             'UC reference not cached')


class DisplayTest(unittest.TestCase):
    def test_sequence_and_scope(self):
        first = rune_display('uc', 'sample', 0)
        self.assertEqual(first, rune_display('uc', 'heavy', 1.498))
        self.assertNotEqual(first, rune_display('uc', 'sample', 1.5))
        self.assertEqual(first, rune_display('uc', 'sample', 12))
        self.assertIsNone(rune_display('ul3', 'sample', 0))
        self.assertIsNone(rune_display('uc', 'unknown', 0))
        for i in range(8):
            display = rune_display('uc', 'sample', i * 1.5)
            self.assertEqual(set(display), {'panels'})
            self.assertEqual(len(display['panels']), 5)
            self.assertTrue(all(type(on) is bool for on in display['panels']))

    @cached
    def test_pause_replay_reset_and_field_change(self):
        with tempfile.TemporaryDirectory() as tmp:
            room = Room('uc', tmp, profile='sample')
            self.assertIsNone(json.loads(room.packet).get('powerRune'))
            room.load()

            def command(op, **data):
                room.command('host', dict(type=op, **data), 0.)

            def frame():
                room.publish()
                return json.loads(room.packet)

            command('_join')
            command('seat', i=0)
            initial = frame()
            room.start_record()
            room.advance(1.6, 800)
            command('pause', value=True)
            before = room.world.frame()
            lit = frame()
            self.assertEqual(room.world.frame(), before)
            self.assertNotEqual(lit['powerRune'], initial['powerRune'])
            room.advance(3.2, 800)
            self.assertEqual(frame()['t'], lit['t'])
            self.assertEqual(frame()['powerRune'], lit['powerRune'])

            room.replay(True)
            self.assertEqual(frame()['powerRune'], initial['powerRune'])
            command('seek', t=lit['t'])
            self.assertEqual(frame()['powerRune'], lit['powerRune'])
            command('seek', t=0.)
            self.assertEqual(frame()['powerRune'], initial['powerRune'])
            self.assertNotIn('powerRune', room.archive['frames'][0])
            room.replay(False)
            command('reset')
            reset = frame()
            self.assertEqual(reset['t'], 0.)
            self.assertEqual(reset['powerRune'], initial['powerRune'])
            command('field', field='ul1')
            room.load()
            self.assertIsNone(frame()['powerRune'])


@cached
class DisplayNetworkTest(unittest.IsolatedAsyncioTestCase):
    async def test_live_status_matches_websocket(self):
        with tempfile.TemporaryDirectory() as tmp:
            room = Room('uc', tmp, profile='sample')
            async with TestClient(TestServer(application(room))) as client:
                ws = await client.ws_connect('/ws')

                async def expect(predicate):
                    async with asyncio.timeout(45):
                        while True:
                            msg = await ws.receive_json()
                            if msg['type'] == 'state' and msg['ready'] and predicate(msg):
                                return msg

                start = await expect(lambda s: s['field'] == 'uc')
                await ws.send_json(dict(type='seat', i=0))
                await expect(lambda s: s['powerRune'] != start['powerRune'])
                await ws.send_json(dict(type='pause', value=True))
                paused = await expect(lambda s: s['paused'])
                status = await (await client.get('/api/status')).json()
                for key in ('t', 'powerRune', 'paused'):
                    self.assertEqual(paused[key], status[key])
                self.assertEqual(status['powerRune'], rune_display('uc', 'sample', status['t']))
                await ws.send_json(dict(type='field', field='ul1'))
                await expect(lambda s: s['field'] == 'ul1' and not s['loading'])
                status = await (await client.get('/api/status')).json()
                self.assertIsNone(status['powerRune'])

                # The same client can switch between the two field-specific features.
                await ws.send_json(dict(type='field', field='ul3'))
                ul = await expect(lambda s: s['field'] == 'ul3' and not s['loading'])
                self.assertIsNone(ul['powerRune'])
                self.assertFalse(ul['navigation']['enabled'])
                await ws.send_json(dict(type='seat', i=0))
                await ws.send_json(dict(type='navigation', seat=0, enabled=True, mode='patrol'))
                await expect(lambda s: s.get('navigation', {}).get('enabled'))
                await ws.send_json(dict(type='field', field='uc'))
                uc = await expect(lambda s: s['field'] == 'uc' and not s['loading'])
                self.assertNotIn('navigation', uc)
                self.assertEqual(uc['powerRune'], rune_display('uc', 'sample', uc['t']))
                await ws.close()
