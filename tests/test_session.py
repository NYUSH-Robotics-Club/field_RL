import asyncio
import json
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import patch

from aiohttp import web
from aiohttp.test_utils import TestClient, TestServer
from server import Room, application


class RoomTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.r = Room("ul1",tmp.name)
        self.r.load()
        self.r.command("first", dict(type="_join"), 0)
        self.r.command("first", dict(type="seat", i=0), 0)

    def test_pending_steps_discarded(self):
        r = self.r
        for action in ('pause', 'reset', 'expiry', 'replay'):
            with self.subTest(action=action):
                if action == 'replay':
                    r.start_record()
                    r.advance(0., 1)
                r.command('first', dict(type='input', yaw_step=.1, pitch_step=-.2), 0.)
                self.assertEqual(r.step_deltas['first'], (.1, -.2))
                if action == 'expiry':
                    r.advance(.25, 1)
                else:
                    r.command('first', dict(type=action, value=True), .1)
                self.assertNotIn('first', r.step_deltas)
                if action == 'pause':
                    r.command('first', dict(type='pause', value=False), .2)

    def test_invalid_pitch_step_preserves_input(self):
        r = self.r
        r.command('first', dict(type='input', f=1, yaw_step=.1), 0.)
        previous = r.controls['first']
        with self.assertRaises(ValueError):
            r.command('first', dict(type='input', f=-1, yaw_step=.3, pitch_step='bad'), .1)
        self.assertEqual(r.controls['first'], previous)
        self.assertEqual(r.step_deltas['first'], (.1, 0.))

    def test_match_restores_standard_heat(self):
        r = self.r
        r.command('first', dict(type='profile', profile='cross'), 0.)
        r.load()
        r.command('first', dict(type='timing', timing='free'), 0.)
        r.command('first', dict(type='heatMode', value='practice'), 0.)
        self.assertEqual(r.world.frame()['heatMode'], 'practice')
        r.command('first', dict(type='timing', timing='match'), 1.)
        self.assertEqual(r.world.frame()['heatMode'], 'standard')

    def test_input_expiry_and_disconnect(self):
        r = self.r
        r.command('first',dict(type='input',f=1,boost=True), 0.)
        r.advance(.24,120)
        self.assertGreater(r.world.frame()['cars'][0]['v'],.3)
        r.advance(.3,500)
        self.assertLess(r.world.frame()['cars'][0]['v'],.01)
        r.command("first",dict(type="_quit"),1.)
        r.advance(2.,100)
        self.assertEqual(r.world.tick,620)

    def test_ul1_clock_without_control_zones(self):
        r = self.r
        r.advance(1.,500)
        r.publish()
        state = json.loads(r.packet)
        self.assertEqual((state['t'],state['duration'],state['free']), (1.,120,False))
        self.assertEqual(state['zones'],[])
        self.assertEqual(state['scores'],[None,None])
        self.assertIsNone(state['winner'])

    def test_free_training_pause_and_record_limit(self):
        r = self.r
        r.command('first',dict(type='timing',timing='free'),0.)
        r.start_record()
        # Skip to the last 2 ms of the recording window. Only recording should stop.
        r.world.tick = 420*500-1
        r.advance(420.,10)
        self.assertFalse(r.recording)
        self.assertEqual(r.archive['frames'][-1]['t'],420.)
        self.assertTrue(r.archive['free'])
        self.assertIsNone(r.archive['duration'])
        self.assertFalse(r.paused)
        self.assertFalse(r.world.ended)
        t = r.world.tick
        self.assertGreater(t,420*500)
        r.command('first',dict(type='pause',value=True),421.)
        r.advance(422.,10)
        self.assertEqual(r.world.tick,t)
        r.command('first',dict(type='pause',value=False),422.)
        r.advance(423.,10)
        self.assertEqual(r.world.tick,t+10)
        r.command('first',dict(type='timing',timing='match'),424.)
        self.assertEqual((r.world.tick,r.world.duration,r.members['first']),(0,120,0))
        self.assertIsNone(r.archive)
        r.command('first',dict(type='timing',timing='free'),425.)
        self.assertTrue(r.archive['free'])

    def test_previous_release_keeps_control_zones(self):
        r = self.r
        r.start_record()
        r.advance(.1, 10)
        r.finish_record()
        self.assertEqual(r.archive["version"], "1.3.0")
        current = r.archive
        for version in ("0.4.0", "0.5.0", "1.1.0", "1.2.0", "1.3.0"):
            with self.subTest(version=version):
                previous = dict(current, version=version)
                r.file().write_text(json.dumps(previous))
                r.restore_archive()
                self.assertEqual(r.archive, previous)
                r.replay(True)
                r.publish()
                state = json.loads(r.packet)
                self.assertFalse(state["legacy"])
                self.assertEqual(state["scores"], previous["frames"][0]["scores"])
                r.replay(False)

    def test_replay_returns_live(self):
        r = self.r
        r.start_record()
        r.command('first',dict(type='input',l=1),0.)
        r.advance(.1,100)
        live = r.world.frame()
        r.replay(True)
        self.assertTrue(r.file().exists())
        r.advance(.2,500)
        self.assertTrue(r.paused)
        r.command('first',dict(type='seek',t=0.),1.)
        r.publish()
        self.assertEqual(json.loads(r.packet)['t'],0.)
        r.replay(False)
        self.assertEqual(live,r.world.frame())
        self.assertFalse(r.paused)
        r.command('first',dict(type='profile',profile='heavy'),1.)
        r.load()
        self.assertEqual(r.members['first'],-1)
        self.assertEqual(r.profile,'heavy')
        self.assertIsNone(r.archive)
        r.command('first',dict(type='profile',profile='sample'),1.)
        r.load()
        self.assertEqual(r.archive['frames'][-1],live)

    def test_round_end(self):
        r=self.r
        r.world.tick=59997
        r.advance(.1,10)
        self.assertEqual(r.world.tick,60000)
        self.assertTrue(r.world.ended)
        self.assertTrue(r.paused)
        r.command('first',dict(type='reset'),1.)
        self.assertEqual(r.world.tick,0)
        self.assertFalse(r.paused)


async def expect(ws, predicate, timeout=8):
    async with asyncio.timeout(timeout):
        while True:
            msg=await ws.receive_json()
            if predicate(msg):
                return msg


class NetworkTest(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.tmp=tempfile.TemporaryDirectory()
        self.room=Room('ul3',self.tmp.name)
        self.client=TestClient(TestServer(application(self.room)))
        await self.client.start_server()

    async def asyncTearDown(self):
        await self.client.close()
        self.tmp.cleanup()

    async def test_slow_reader_does_not_block_other_seats(self):
        stalled, release = asyncio.Event(), asyncio.Event()
        original = web.WebSocketResponse.send_str
        slow = None

        async def delayed(ws, message, *args, **kwargs):
            nonlocal slow
            if slow is None:
                slow = ws
            if ws is slow and json.loads(message).get('type') in ('state', 'notice', 'error'):
                stalled.set()
                await release.wait()
            return await original(ws, message, *args, **kwargs)

        with patch.object(web.WebSocketResponse, 'send_str', delayed):
            one = await self.client.ws_connect('/ws', compress=15)
            self.assertTrue(one.compress)
            await asyncio.wait_for(stalled.wait(), 2)
            try:
                two = await self.client.ws_connect('/ws')
                states = [await expect(two, lambda s: s['type']=='state') for _ in range(3)]
                self.room.notices.put('first notice')
                self.room.errors.put((None, 'shared error'))
                for kind in ('notice', 'error'):
                    await expect(two, lambda s: s['type'] == kind, timeout=1)
                await asyncio.sleep(.3)
                self.assertFalse(slow.closed)
                self.assertGreater(states[-1]['seq'], states[0]['seq'])
            finally:
                release.set()
            await expect(one, lambda s: s['type']=='state')
            await one.close()
            await two.close()

    async def test_lobby(self):
        c=self.client
        one=await c.ws_connect('/ws')
        a=await one.receive_json()
        self.assertTrue(a['admin'])
        await expect(one,lambda m:m.get('ready'))
        two=await c.ws_connect('/ws')
        b=await two.receive_json()
        self.assertFalse(b['admin'])
        await one.send_json(dict(type='seat',i=0))
        await expect(two,lambda m:m.get('cars') and m['cars'][0]['driver']==a['id'])
        await two.send_json(dict(type='seat',i=0))
        await expect(two,lambda m:m['type']=='error')
        previous = self.room.round_id
        await two.send_json(dict(type='reset'))
        await expect(two,lambda m:m.get('roundId',0)>previous)
        await two.send_json(dict(type='seat',i=3))
        await expect(one,lambda m:m['cars'][3]['driver']==b['id'])
        await one.send_json(dict(type='record',value=True))
        # Match the desktop polling interval over the same 480 ms drive.
        for _ in range(30):
            for ws in (one,two):
                await ws.send_json(dict(type='input',f=1,boost=True))
            await asyncio.sleep(.016)
        await one.send_json(dict(type='record',value=False))
        s=await expect(one,lambda m:m.get('hasReplay'))
        self.assertGreater(s['cars'][0]['v'],.5)
        self.assertGreater(s['cars'][3]['v'],.5)
        rec=await (await c.get('/api/replay')).json()
        self.assertGreater(len(rec['frames']),6)
        await one.close()
        hello=await expect(two,lambda m:m['type']=='hello')
        self.assertTrue(hello['admin'])
        await two.send_json(dict(type='field',field='ul1'))
        await expect(two,lambda m:m.get('field')=='ul1' and len(m['cars'])==2)
        await two.close()

    async def test_static_and_origin(self):
        for url in ('/','/app.js','/team-ui.js','/vendor/GLTFLoader.js','/fields/ul3.glb'):
            response=await self.client.get(url)
            self.assertEqual(response.status,200,url)
            await response.read()
        for url in ('/server.py','/recordings/ul1-latest.json'):
            self.assertEqual((await self.client.get(url)).status,404)
        self.assertEqual((await self.client.get('/ws',headers={'Origin':'https://example.org'})).status,403)
