"""Seat order, game scoring and room lifecycle across different chassis."""
import json
import tempfile
import unittest

import numpy as np

from arena import cross, cross_gimbal, sentry
from arena.cart import Cart, load_profile
from arena.nav_adapter import available
from arena.session import Room
from arena.world import PROFILES, STOP, World
from tests.test_cross_combat import incoming, SPIN, FIRE

TEAM = ('sentry', 'cross', 'heavy')
CUSTOM = ('sentry', 'cross', 'sample', 'heavy', 'sentry', 'cross')


class MixedFleet(unittest.TestCase):
    def room(self, **kwargs):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        room = Room('ul3', folder.name, profile='mixed', **kwargs)
        room.load()
        self.assertIsNone(room.fault)
        room.command('host', dict(type='_join'), 0)
        return room

    def test_preset_and_unique_model(self):
        self.assertIn('mixed', PROFILES)
        w = World('ul3', profile='mixed')
        self.assertEqual(w.seat_profiles, TEAM * 2)
        self.assertEqual([type(c) for c in w.carts], [sentry.SentryCart, cross.CrossCart, Cart] * 2)
        m = w.model
        self.assertEqual(sum(m.mesh(i).name == 'cross_guard' for i in range(m.nmesh)), 1)
        for items in ([m.actuator(i).name for i in range(m.nu)],
                      [m.joint(i).name for i in range(m.njnt) if m.joint(i).name]):
            self.assertEqual(len(items), len(set(items)))
        for _ in range(125):
            w.step([STOP]*6)
        self.assertTrue(np.isfinite(w.data.qpos).all() and np.isfinite(w.data.qvel).all())
        self.assertFalse(any(warning.number for warning in w.data.warning))
        self.assertEqual(w.power_limit_w, [100, 45, 80]*2)
        self.assertEqual(w.power_buffer_max_j, [60]*6)
        cars = w.frame()['cars']
        self.assertEqual([c['profile'] for c in cars], list(TEAM)*2)
        self.assertEqual([c['power_limit_w'] for c in cars], w.power_limit_w)
        for key, expected in [('max', [400, 200, 300]), ('ammo_max', [750, 200, 0]),
                              ('heat_max', [240, 40, 0]), ('heat_cooling_per_s', [40, 12, 0])]:
            self.assertEqual([c['referee'][key] for c in cars], expected*2)
        w.referee.heat.update({0: 10., 1: 10.})
        w.referee.tick(300)
        self.assertEqual((w.referee.heat[0], w.referee.heat[1]), (6., 8.8))

    def test_custom_and_reconfigure(self):
        r = self.room(seat_profiles=list(CUSTOM))
        state = json.loads(r.packet)
        self.assertEqual(state['seatProfiles'], list(CUSTOM))
        self.assertEqual(set(state['chassisByProfile']), {'cross', 'sentry'})
        self.assertEqual(state['chassis'], state['chassisByProfile']['sentry'])
        w = r.world
        for seat in (0, 1, 4, 5):
            with self.assertRaises(ValueError):
                w.set_vehicle(seat, None)
        for seat in (2, 3):
            w.set_vehicle(seat, load_profile('sample'))
            w.set_vehicle(seat, None)
            self.assertEqual(w.carts[seat].profile, CUSTOM[seat])
            self.assertIs(w.carts[seat].referee, w.referee)
            self.assertEqual(w.carts[seat].config, load_profile(CUSTOM[seat]))
            self.assertEqual(len(w.carts[seat].armor_world(w.data)), 4)
        w.step([STOP]*6)
        self.assertEqual(w.referee.team_hp(w.teams), [800, 900])
        r.command('host', dict(type='timing', timing='free'), 0)
        r.command('host', dict(type='practiceBall', value=True), 0)
        self.assertEqual(r.world.seat_profiles, CUSTOM)
        self.assertEqual(r.world.referee.ammo, dict(enumerate([750, 500, 0, 0, 750, 500])))

    def test_game_impacts_and_revive(self):
        w = World('ul3', profile='mixed', free=True)
        for target in (4, 5):
            incoming(w, 0, target)
            w.step([STOP]*6)
            self.assertEqual(w.referee.hits[-1]['target'], target)
            self.assertEqual(w.referee.hp[target], w.referee.max[target] - 20)
        w.referee.hp[5] = 0
        w.step([STOP]*6)
        self.assertTrue(w.carts[5].disabled)
        w.revive()
        self.assertFalse(w.carts[5].disabled)
        self.assertEqual((w.referee.hp[5], w.referee.ammo[5]), (300, 0))

    def test_independent_game_controls(self):
        w = World('ul1', seat_profiles=('sentry', 'cross'))
        for _ in range(500):
            w.step([SPIN, SPIN])
        for _ in range(150):
            w.step([FIRE, FIRE])
        self.assertLess(w.referee.ammo[0], 750)
        self.assertLess(w.referee.ammo[1], 200)
        for posture, wanted in [('retract', cross_gimbal.RETRACTED), ('extend', cross_gimbal.EXTENDED)]:
            for _ in range(4000):
                w.step([STOP, (*STOP, False, False, 0., 0., posture)])
                if w.carts[1].gimbal.state()['posture'] == wanted:
                    break
            self.assertEqual(w.carts[1].gimbal.state()['posture'], wanted)

    def test_host_lineup_validation_and_replay(self):
        r = self.room()
        r.command('guest', dict(type='_join'), 0)
        with self.assertRaises(ValueError):
            r.command('guest', dict(type='lineup', teamProfiles=TEAM), 0)
        for bad in (dict(teamProfiles=['mixed']*3), dict(seatProfiles=['cross']*3),
                    dict(teamProfiles='abc'), dict(teamProfiles=TEAM, seatProfiles=CUSTOM),
                    dict(seatProfiles=['missing']*6), {}):
            with self.assertRaises(ValueError):
                r.command('host', dict(type='lineup', **bad), 0)
            self.assertIsNone(r.pending)
        r.command('host', dict(type='seat', i=1), 0)
        r.start_record()
        r.advance(0, 20)
        original = r.file()
        r.command('host', dict(type='lineup', seatProfiles=CUSTOM), 0)
        r.load()
        self.assertEqual(r.world.seat_profiles, CUSTOM)
        self.assertIsNone(r.archive)
        self.assertNotEqual(original, r.file())
        self.assertTrue(original.is_file())
        self.assertEqual(r.members['host'], -1)
        r.command('host', dict(type='profile', teamProfiles=TEAM), 0)
        r.load()
        self.assertEqual(r.archive['seatProfiles'], list(TEAM)*2)
        r.command('host', dict(type='profile', profile='sample'), 0)
        r.load()
        self.assertEqual(r.world.seat_profiles, ('sample',)*6)

    def test_navigation_lease_and_manual_takeover(self):
        r = self.room()
        def host(op, **kwargs):
            r.command('host', dict(type=op, **kwargs), r.world.tick / 500)

        host('seat', i=0)
        host('navigation', seat=0, enabled=True, mode='autonomous')
        driver = r.navigation.driver
        for seat in (1, 3, 5):
            host('seat', i=seat)
            host('input', f=1)
            r.advance(r.world.tick / 500, 100)
            self.assertGreater(r.world.frame()['cars'][seat]['v'], .05)
            self.assertIs(r.navigation.driver, driver)
            self.assertEqual(r.navigation.status()['mode'], 'autonomous')
        host('seat', i=0)
        host('input', f=1)
        self.assertIsNone(r.navigation.driver)
        host('reset')
        self.assertEqual(r.world.tick, 0)
        self.assertTrue(available(r.world))
        self.assertIsNone(r.navigation.driver)

    def test_primary_seat_only(self):
        for profile in ('sample', 'heavy', 'cross'):
            w = World('ul3', seat_profiles=(profile, 'sentry', 'sample')*2)
            self.assertEqual(available(w), profile == 'sample')
            if profile != 'cross':
                self.assertIsNone(w.chassis)
            self.assertIsNotNone(w.referee)
            self.assertIn('drive', w.frame()['cars'][1])
        w = World('ul1', seat_profiles=('heavy', 'sample'))
        self.assertIsNone(w.referee)
        self.assertFalse(w.has_cad)
