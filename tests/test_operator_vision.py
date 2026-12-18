"""Operator camera integration. Only test fixtures position or inspect other vehicles."""
from contextlib import closing
import json
from math import pi
import os
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import mujoco as mj
import numpy as np

from arena import terrain
from arena.camera_config import load_camera_config
from arena.fiducials import led_geom_ids
from arena.session import Room
from arena.world import NEUTRAL, PERIOD, STOP, World

PROFILES = ('sentry', 'cross', 'sample', 'heavy')
MIXED = ('sentry', 'cross', 'sample', 'heavy', 'sample', 'cross')


def lanes(field, **options):
    """Three opposing pairs in an open strip of the real UL3 field."""
    poses = [(x, sign*1.55, 0., -sign*pi/2) for sign in (-1, 1) for x in (-.94, 0., .94)]
    return World(field, SimpleNamespace(build=terrain.build, spawns=lambda _: poses), **options)


class HudAssertions:
    def check_hud(self, hud, profile, team):
        meta = hud['meta']
        self.assertTrue(meta['enabled'] and meta['ready'] and meta['renderer_ok'])
        self.assertEqual(meta['profile'], profile)
        self.assertEqual(meta['fps'], 30)
        self.assertEqual(meta['latency_ms'], 33)
        self.assertTrue(meta['weights_loaded'])
        self.assertEqual(meta['weights_name'], 'armor-detector-weights.npz')
        self.assertIn('MV-CA016', meta['camera_model'])
        self.assertNotIn('weights_path', meta)
        self.assertEqual(len(meta['eye']), 12)
        self.assertTrue(1 <= len(hud['detections']) <= 4)
        for d in hud['detections']:
            u, v = d['center']
            x0, y0, x1, y1 = d['box']
            self.assertTrue(0 <= x0 < u < x1 <= 1 and 0 <= y0 < v < y1 <= 1)
            self.assertTrue(0 < d['half_h_rad'] < d['half_w_rad'])
            self.assertEqual(d['color'], 'red' if team else 'blue')
            self.assertTrue(.5 <= d['confidence'] <= 1)
            self.assertAlmostEqual(np.linalg.norm(d['pos_cam']), d['distance_m'])
        t = hud['track']
        self.assertTrue(t['valid'])
        self.assertGreater(t['distance_m'], 1.)
        self.assertGreaterEqual(t['confidence'], .5)
        self.assertGreaterEqual(t['age_s'], .033-1e-9)
        self.assertGreaterEqual(t['speed_mps'], 0.)
        self.assertLess(t['pos_cam'][2], 0.)
        for key in ('u', 'v', 'pred_u', 'pred_v'):
            self.assertTrue(0 < t[key] < 1)
        self.assertNotIn('pos_world', t)
        json.dumps(hud, allow_nan=False)


class OperatorCameras(HudAssertions, unittest.TestCase):
    def test_real_rgb_loses_unlit_vehicle_then_reacquires_on_revive_and_reset(self):
        poses = [(0., -1.55, 0., pi/2), (0., 1.55, 0., -pi/2)]
        field = SimpleNamespace(build=terrain.build, spawns=lambda _: poses)
        for profile in PROFILES:
            for target in (0, 1):
                with self.subTest(profile=profile, target=target):
                    seats = ['sentry', 'sentry']
                    seats[target] = profile
                    w = World('ul3', field, seat_profiles=seats, free=True)
                    m, observer = w.model, 1-target
                    ids = led_geom_ids(m, target)
                    self.assertEqual(len(set(ids)), 8)
                    lit = m.geom_rgba.copy()
                    materials = m.geom_matid.copy()
                    dark = lit.copy()
                    dark[ids] = [.12, .13, .15, 1.]
                    with closing(w.carts[observer].armor_vision(
                            w.teams[observer], camera_config={'latency_ms': 0})) as camera:
                        self.assertEqual(camera.update(w.data, 0.).raw_detections, 1)
                        self.assertTrue(camera.last_track.valid)
                        w.referee.hp[target] = 0.
                        w.step([STOP, STOP])
                        self.assertFalse(w.alive(target))
                        np.testing.assert_array_equal(m.geom_rgba, dark)
                        np.testing.assert_array_equal(m.mat_emission[m.geom_matid[ids]], 0.)
                        # Keep the same observer, scene, renderer and filter.
                        coast = camera.update(w.data, .04)
                        self.assertEqual(coast.raw_detections, 0)
                        self.assertEqual(camera.hud_snapshot()['detections'], [])
                        self.assertTrue(coast.valid)
                        end = camera.kalman.max_coast_s + .08
                        self.assertFalse(camera.update(w.data, end).valid)
                        self.assertFalse(camera.hud_snapshot()['detections'])
                        w.revive()
                        np.testing.assert_array_equal(m.geom_rgba, lit)
                        np.testing.assert_array_equal(m.geom_matid, materials)
                        track = camera.update(w.data, end + .04)
                        self.assertTrue(track.valid)
                        self.assertEqual(track.raw_detections, 1)
                        w.carts[target].disable(w.data)
                        np.testing.assert_array_equal(m.geom_rgba, dark)
                        w.reset()
                        np.testing.assert_array_equal(m.geom_rgba, lit)
                        np.testing.assert_array_equal(m.geom_matid, materials)
                        self.assertEqual(camera.update(w.data, 0.).raw_detections, 1)

    def test_leds_follow_respawn_and_disabled_mixed_seats(self):
        w = lanes('ul3', seat_profiles=MIXED, free=True)
        lit = w.model.geom_rgba.copy()
        w.referee.respawn_delay_s = 2*PERIOD
        for i in (2, 3):
            w.referee.hp[i] = 0.
        w.step([STOP]*6)
        for i in (2, 3):
            self.assertFalse(w.alive(i))
            ids = led_geom_ids(w.model, i)
            np.testing.assert_allclose(w.model.geom_rgba[ids], [[.12, .13, .15, 1.]] * 8)
        w.set_vehicle(3, None)
        w.step([STOP]*6)
        self.assertTrue(w.alive(2) and w.alive(3))
        np.testing.assert_array_equal(w.model.geom_rgba, lit)

    def test_match_disables_bars_even_when_offline_seat_has_hp(self):
        w = lanes('ul3', seat_profiles=MIXED)
        ids = led_geom_ids(w.model, 3)
        lit = w.model.geom_rgba[ids].copy()
        w.match.modules(3, offline=True)
        w.step([STOP]*6)
        self.assertGreater(w.referee.hp[3], 0)
        self.assertFalse(w.alive(3))
        np.testing.assert_allclose(w.model.geom_rgba[ids], [[.12, .13, .15, 1.]] * 8)
        w.match.modules(3, offline=False)
        w.step([STOP]*6)
        np.testing.assert_array_equal(w.model.geom_rgba[ids], lit)

    def test_sample_and_heavy_physics_unchanged(self):
        for profile in ('sample', 'heavy'):
            with self.subTest(profile=profile):
                with patch('arena.cart.cart_markers', return_value=''):
                    before = World('ul3', profile=profile)
                w = World('ul3', profile=profile)
                m = w.model
                self.assertEqual(mj.mj_getTotalmass(m), mj.mj_getTotalmass(before.model))
                for i, team in enumerate(w.teams):
                    prefix = f'cart_{i}'
                    for name in [prefix, *(f'{prefix}_wheel{k}' for k in range(4))]:
                        a, b = m.body(name), before.model.body(name)
                        np.testing.assert_array_equal(a.mass, b.mass)
                        np.testing.assert_array_equal(a.inertia, b.inertia)
                    marker = m.body(prefix+'_markers')
                    np.testing.assert_array_equal(marker.mass, 0.)
                    np.testing.assert_array_equal(marker.inertia, 0.)
                    mask = m.geom_bodyid == marker.id
                    self.assertEqual(mask.sum(), 16)
                    for values in (m.geom_group, m.geom_contype, m.geom_conaffinity):
                        np.testing.assert_array_equal(values[mask], 0)
                    for j, face in enumerate(w.carts[i].armor_world(w.data)):
                        bars = [m.geom(f'{prefix}_marker{j}_{side}') for side in ('left', 'right')]
                        for bar in bars:
                            np.testing.assert_allclose(bar.rgba, ([1,.04,.04,1], [.04,.32,1,1])[team])
                        mid = np.mean([w.data.geom_xpos[b.id] for b in bars], axis=0)
                        np.testing.assert_allclose(mid, face['face']+.0047*face['normal'], atol=1e-9)
                for _ in range(30):
                    self.assertEqual(w.data.ncon, before.data.ncon)
                    # Separate floor-staged modules also have support contacts.
                    support = [p for p in w.data.contact if any(
                        m.geom(j).name.endswith('_headBase') for j in p.geom)]
                    for pair in support:
                        self.assertTrue(any(m.geom(j).name in ('red_pad', 'blue_pad') for j in pair.geom))
                        self.assertAlmostEqual(pair.dist, 0., places=8)
                    self.assertEqual(w.data.ncon-len(support), 4*len(w.carts))
                    np.testing.assert_array_equal(w.data.M, before.data.M)
                    np.testing.assert_array_equal(w.data.qpos, before.data.qpos)
                    for scene in (w, before):
                        scene.step([(.4, .1, 0., False, False)]*len(scene.carts))

    def test_uniform_profiles_both_colors_and_delayed_boxes(self):
        for profile in PROFILES:
            cfg = load_camera_config(profile=profile)
            self.assertEqual(cfg['mount'], dict(translation_m=[0]*3, rpy_deg=[0]*3))
            w = lanes('ul3', profile=profile)
            for seat in (1, 4):
                with self.subTest(profile=profile, seat=seat), closing(
                        w.carts[seat].armor_vision(w.teams[seat])) as camera:
                    camera.update(w.data, 0.)
                    camera.update(w.data, .032)
                    self.assertFalse(camera.hud_snapshot()['detections'])
                    camera.update(w.data, .033)
                    hud = camera.hud_snapshot()
                    self.check_hud(hud, profile, w.teams[seat])
                    self.assertEqual(hud['meta']['frame_count'], 1)
                    t = hud['track']
                    np.testing.assert_allclose([t['u'], t['v']], hud['detections'][0]['center'])
                    np.testing.assert_allclose(t['pos_cam'], t['pred_cam'])

    def test_moving_prediction_and_empty_frame_coast(self):
        w = lanes('ul3', profile='heavy')
        adr = w.carts[4].qpos_adr
        with closing(w.carts[1].armor_vision(0)) as camera:
            for k in range(20):
                w.data.qpos[adr] = .5*(k/30 - .3)
                mj.mj_forward(w.model, w.data)
                camera.update(w.data, k/30)
            t = camera.hud_snapshot()['track']
            self.assertAlmostEqual(t['speed_mps'], .5, delta=.08)
            self.assertGreater(t['pred_u'], t['u'])
            self.assertAlmostEqual(np.linalg.norm(np.subtract(t['pred_cam'], t['pos_cam'])),
                                   .2*t['speed_mps'])
            for c in w.carts[3:]:
                w.data.qpos[c.qpos_adr] += 5.
            mj.mj_forward(w.model, w.data)
            camera.update(w.data, .7)
            camera.update(w.data, .75)
            hud = camera.hud_snapshot()
            self.assertFalse(hud['detections'])
            self.assertTrue(hud['track']['valid'])
            camera.update(w.data, 1.3)
            self.assertFalse(camera.hud_snapshot()['track']['valid'])


class OperatorRoom(HudAssertions, unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.room = Room('ul3', tmp.name, factory=lanes, seat_profiles=MIXED)
        self.addCleanup(self.room.close_vision)
        self.room.load()
        self.send('_join')
        self.send('seat', i=0)

    def send(self, op, uid='driver', **params):
        self.room.command(uid, dict(type=op, **params), self.room.world.tick*PERIOD)

    def cars(self):
        self.room.publish()
        return json.loads(self.room.packet)['cars']

    def test_every_mixed_seat_and_independent_viewers(self):
        r = self.room
        self.send('_join', 'watch')
        self.send('armorVision', enabled=True)
        for i in range(len(MIXED)):
            self.send('armorVision', 'watch', enabled=True, seat=i)
        self.assertFalse(r.armor_visions)
        r.advance(0., 51)
        for i, car in enumerate(self.cars()):
            with self.subTest(seat=i):
                hud = car['armorVision']
                self.check_hud(hud, MIXED[i], car['team'])
                self.assertFalse(hud['assist'])
                self.assertEqual(hud['meta']['frame_count'], 4)
        shared, other = r.armor_visions[0], r.armor_visions[5]
        self.send('armorVision', enabled=False)
        self.assertIs(r.armor_visions[0], shared)
        self.send('_quit', 'watch')
        self.assertFalse(r.armor_visions)
        self.assertFalse(shared.status()['renderer_ok'] or other.status()['renderer_ok'])
        self.assertNotIn('armorVision', self.cars()[0])

    def test_spectator_only_room_delivers_still_without_advancing_physics(self):
        r = self.room
        self.send('seat', i=-1)
        self.send('armorVision', enabled=True, seat=5)
        r.advance(1., 10)
        self.assertFalse(self.cars()[5]['armorVision']['detections'])
        r.advance(1.04, 10)
        hud = self.cars()[5]['armorVision']
        self.assertTrue(hud['track']['valid'] and hud['detections'])
        self.assertEqual(hud['meta']['frame_count'], 1)
        self.assertEqual(r.world.tick, 0)

    def test_autonomous_camera_reused_in_either_order(self):
        r = self.room
        for first in ('navigation', 'armorVision'):
            with self.subTest(first=first):
                self.send('reset')
                self.send(first, seat=0, enabled=True, mode='autonomous')
                r.advance(0., 5)
                policy = r.navigation.engagement_policy
                live = policy._vision
                self.assertIsNotNone(live)
                second = 'navigation' if first == 'armorVision' else 'armorVision'
                self.send(second, seat=0, enabled=True, mode='autonomous')
                r.advance(.01, 46)
                self.assertIs(r.navigation.driver.policy._vision, live)
                self.assertIs(r.armor_visions[0], live)
                self.assertEqual(self.cars()[0]['armorVision']['meta']['frame_count'], 4)
                self.send('armorVision', enabled=False)
                self.assertTrue(live.status()['renderer_ok'])
                r.advance(.102, 20)
                self.assertGreater(live.frame_count, 4)
                self.send('reset')
                self.assertFalse(live.status()['renderer_ok'])

    def test_operator_does_not_capture_when_autonomous_policy_skips_a_tick(self):
        r = self.room
        self.send('navigation', seat=0, enabled=True, mode='autonomous')
        r.advance(0., 20)
        policy = r.navigation.driver.policy
        camera = policy._vision
        before = camera.hud_snapshot()
        self.send('armorVision', enabled=True)
        with patch.object(policy, 'evaluate', return_value={'active': False}):
            r.advance(.04, 50)
        self.assertIs(r.armor_visions[0], camera)
        self.assertEqual(self.cars()[0]['armorVision'], dict(before, assist=False))
        self.send('navigation', seat=0, enabled=False)
        r.advance(.14, 1)
        self.assertEqual(camera.frame_count, before['meta']['frame_count'] + 1)

    def test_assist_ownership_noop_hook_and_lifetime(self):
        r = self.room
        for seat in (0, 1, 5):
            self.send('seat', i=seat)
            self.send('armorAssist', enabled=True)
            self.assertEqual(r.armor_assist_seats, {seat})
            r.advance(0., 1)
            self.assertTrue(self.cars()[seat]['armorVision']['assist'])
        from arena.sentry_engage import universal_armor_assist
        self.assertIs(r.assist_hook, universal_armor_assist)
        calls = []

        def observe(world, seat, vision_system, control_tuple, now_s):
            calls.append((world, seat, vision_system, control_tuple, now_s))
            return NEUTRAL

        r.assist_hook = observe
        with patch.object(r.world, 'step', wraps=r.world.step) as step:
            r.advance(0., 3)
            for call in step.call_args_list:
                self.assertEqual(call.args[0], [STOP]*5 + [NEUTRAL])
        live = r.armor_visions[5]
        self.assertEqual(calls, [(r.world, 5, live, STOP, i*PERIOD) for i in range(3, 6)])
        self.send('armorAssist', enabled=False)
        r.advance(0., 1)
        self.assertEqual(len(calls), 3)
        self.assertFalse(live.status()['renderer_ok'])
        for op, args in [('seat', dict(i=-1)), ('reset', {}), ('_quit', {})]:
            self.send('seat', i=1)
            self.send('armorAssist', enabled=True)
            r.advance(0., 1)
            live = r.armor_visions[1]
            self.send(op, **args)
            self.assertFalse(r.armor_assist_seats)
            self.assertFalse(live.status()['renderer_ok'])

    def test_bad_commands_reload_and_renderer_failure(self):
        r = self.room
        for i in (False, -1, 6, '0'):
            with self.assertRaises(ValueError):
                self.send('armorVision', seat=i, enabled=True)
        for op in ('armorAssist', 'armorVision'):
            with self.assertRaises(ValueError):
                self.send(op, enabled=1)
        with self.assertRaises(ValueError):
            self.send('armorAssist', seat=1, enabled=True)
        for i in (-1, 2, 3, 4):
            self.send('seat', i=i)
            with self.assertRaises(ValueError):
                self.send('armorAssist', enabled=True)
        with patch.dict(os.environ, RM_ARMOR_MODEL='nonexistent.npz'), self.assertLogs('room', 'ERROR'):
            self.send('armorVision', enabled=True)
            r.advance(0., 2)
            self.assertTrue(self.cars()[4]['armorVision']['meta']['failed'])
        self.send('armorVision', enabled=False)
        self.send('armorVision', enabled=True)
        r.advance(0., 1)
        camera = r.armor_visions[4]
        self.send('field', field='ul3')
        r.load()
        self.assertFalse(camera.status()['renderer_ok'])
        self.assertFalse(r.armor_subscribers)


def serve_browser_fixture():
    """Run the real server in isolated lanes until the browser test closes stdin."""
    import asyncio
    import sys
    from aiohttp.test_utils import TestServer
    from server import application

    def open_lane(field, **options):
        # Leave Blue 01 room to drive across the frame.
        poses = [(x, sign*y, 0., -sign*pi/2) for sign in (-1, 1)
                 for x, y in ((0., 1.1), (1., 1.9), (-4., 1.9))]
        return World(field, SimpleNamespace(build=terrain.build, spawns=lambda _: poses), **options)

    async def run():
        with TemporaryDirectory() as folder:
            room = Room('ul3', folder, factory=open_lane, profile='mixed')
            async with TestServer(application(room)) as server:
                print(server.make_url('/'), flush=True)
                await asyncio.to_thread(sys.stdin.read, 1)

    asyncio.run(run())
