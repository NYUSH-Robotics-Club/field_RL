"""End-to-end tests for Sentry 2-axis gimbal, 17 mm launcher and referee."""
from math import pi
from types import SimpleNamespace
import unittest

import numpy as np

from arena import sentry, terrain
from arena.world import STOP, World


def duel_world(distance=2.0, free=True):
    """Two Sentry carts facing each other on open flat UL3 floor."""
    spawns = [
        (-4.5, -2.5, 0.010, 0.0),
        (-4.5 + distance, -2.5, 0.010, pi),
    ]
    field = SimpleNamespace(build=terrain.build, spawns=lambda *a, **k: list(spawns))
    return World('ul3', field, profile='sentry', free=free)


@unittest.skipUnless(sentry.INSTALLED and sentry.SHOOTER_INSTALLED, 'Sentry or shooter assets missing')
class SentryUpperTests(unittest.TestCase):
    def test_systems_active_and_specs(self):
        w = World('ul3', profile='sentry')
        self.assertIsNotNone(w.shooter)
        self.assertIsNotNone(w.gimbal)
        self.assertIsNotNone(w.referee)
        self.assertEqual(w.referee.hp[0], 400.0)
        self.assertEqual(w.referee.ammo[0], 750)
        self.assertEqual(w.power_limit_w, 100.0)
        frame = w.frame()
        self.assertIsNotNone(frame['referee'])
        car0 = frame['cars'][0]
        self.assertEqual(car0['referee']['hp'], 400.0)
        self.assertIn('launcher', car0['drive'])
        self.assertIn('gimbal', car0['drive'])
        self.assertIn('yaw', car0['drive']['gimbal']['joints'])
        self.assertIn('pitch', car0['drive']['gimbal']['joints'])

    def test_gimbal_yaw_pitch_and_limits(self):
        w = duel_world()
        # Command positive yaw and positive pitch (raise muzzle).
        cmd = (0., 0., 0., False, False, False, False, 1.0, 1.0, None)
        for _ in range(300):
            w.step([cmd, STOP])
        joints = w.frame()['cars'][0]['drive']['gimbal']['joints']
        self.assertGreater(joints['yaw'], 0.8)
        self.assertGreater(joints['pitch'], 0.30)
        self.assertLessEqual(joints['pitch'], 0.45)

        # Drive pitch hard downward and verify lower mechanical bound.
        down = (0., 0., 0., False, False, False, False, 0.0, -1.0, None)
        for _ in range(450):
            w.step([down, STOP])
        joints = w.frame()['cars'][0]['drive']['gimbal']['joints']
        self.assertLess(joints['pitch'], -0.25)
        self.assertGreaterEqual(joints['pitch'], -0.38)

    def test_launch_armor_hit_heat_and_revive(self):
        w = duel_world(distance=2.0, free=True)
        # Aim down from muzzle (z≈0.40 m) toward opponent's front armor plate (z≈0.165 m, ~1.57 m away).
        aim_down = (0., 0., 0., False, True, False, True, 0., 0., None, 0., -0.145, 'chassis', False)
        for _ in range(150):
            w.step([aim_down if _ == 0 else (0., 0., 0., False, True, False, True, 0., 0., None), STOP])
        fire_cmd = (0., 0., 0., False, True, True, True, 0., 0., None)
        hits_seen = 0
        for _ in range(700):
            w.step([fire_cmd, STOP])
            if w.referee.hits:
                hits_seen = len(w.referee.hits)
                if hits_seen >= 2:
                    break
        self.assertGreaterEqual(hits_seen, 1, f'Expected armor hits; ammo={w.referee.ammo[0]}, speed={w.carts[0].launch_speed}')
        self.assertLess(w.referee.ammo[0], 750)
        self.assertGreater(w.carts[0].launch_speed, 18.0)
        self.assertLessEqual(w.carts[0].launch_speed, 25.0)
        self.assertLess(w.referee.hp[1], 400.0)
        self.assertGreater(w.referee.heat[0], 0.0)

        # Verify death disables opponent and revive restores full HP & ammo.
        w.referee.hp[1] = 0.0
        w.step([STOP, STOP])
        self.assertTrue(w.carts[1].disabled)
        w.revive()
        self.assertFalse(w.carts[1].disabled)
        self.assertEqual(w.referee.hp[1], 400.0)
        self.assertEqual(w.referee.ammo[0], 750)

    def test_five_tuple_nav_input_compat(self):
        w = World('ul3', profile='sentry')
        # Navigation driver sends 5-tuple controls; verify zero error & smooth motion.
        for _ in range(100):
            w.step([(0.6, 0.0, 0.2, False, False)] + [STOP] * (len(w.carts) - 1))
        self.assertTrue(np.isfinite(w.data.qpos).all())


if __name__ == '__main__':
    unittest.main()
