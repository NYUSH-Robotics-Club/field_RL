"""End-to-end tests for Heavy head-gated 2-axis gimbal and 42 mm modular launcher."""
from math import pi
from types import SimpleNamespace
import unittest

from arena import heavy, terrain
from arena.world import STOP, World


def duel_heavy_world(distance=2.2, free=True):
    spawns = [
        (-4.5, -2.5, 0.010, 0.0),
        (-4.5 + distance, -2.5, 0.010, pi),
    ]
    field = SimpleNamespace(build=terrain.build, spawns=lambda *a, **k: list(spawns))
    return World('ul3', field, profile='heavy', free=free)


@unittest.skipUnless(heavy.INSTALLED and heavy.SHOOTER_INSTALLED, 'Heavy or shooter assets missing')
class Heavy42mmLauncherTests(unittest.TestCase):
    def test_head_mounted_gate_and_42mm_hit_damage(self):
        w = duel_heavy_world(distance=2.2, free=True)
        car0 = w.carts[0]
        self.assertEqual(car0.projectile_type, 'large')
        self.assertEqual(w.referee.hp[0], 400.0)
        self.assertEqual(w.referee.hp[1], 400.0)
        self.assertEqual(w.referee.ammo[0], 200)  # free training ammo_free

        # 1. While head is STOWED (not mounted), firing and aiming must stay locked.
        self.assertFalse(car0.head_mounted)
        fire_cmd = (0., 0., 0., False, True, True, True, 1.0, 1.0, None)
        for _ in range(250):
            w.step([fire_cmd, STOP])
        self.assertEqual(w.referee.ammo[0], 200)
        self.assertEqual(w.referee.heat[0], 0.0)
        self.assertEqual(w.referee.hp[1], 400.0)
        t0 = w.frame()['cars'][0]['drive']
        self.assertFalse(t0['gimbal']['shooter_allowed'])
        self.assertLess(abs(t0['gimbal']['joints']['yaw']), 0.05)

        # 2. Mount the detachable head via robotic arm (H sequence).
        self.assertTrue(car0.heavy_head('mount'))
        for _ in range(heavy.DURATION + 20):
            w.step([STOP, STOP])
        self.assertTrue(car0.head_mounted)

        # 3. Verify gimbal responds cleanly once mounted.
        aim_up = (0., 0., 0., False, True, False, False, 0.8, 0.8, None)
        for _ in range(180):
            w.step([aim_up, STOP])
        joints = w.frame()['cars'][0]['drive']['gimbal']['joints']
        self.assertGreater(joints['yaw'], 0.35)
        self.assertGreater(joints['pitch'], 0.15)

        # 4. Aim back at opponent front armor plate and fire 42 mm large projectile.
        # Muzzle at -0.06 rad lands right on opponent front armor center (z≈0.139 m at x≈-2.586 m).
        car0.gimbal.target['yaw'] = 0.0
        car0.gimbal.target['pitch'] = -0.06
        for _ in range(150):
            w.step([(0., 0., 0., False, True, False, True, 0., 0., None), STOP])
        fire_level = (0., 0., 0., False, True, True, True, 0., 0., None)
        for _ in range(700):
            w.step([fire_level, STOP])
            if w.referee.hp[1] < 400.0:
                break
        self.assertLess(w.referee.ammo[0], 200)
        self.assertGreater(car0.launch_speed, 13.0)
        self.assertLessEqual(car0.launch_speed, 16.5)
        self.assertLessEqual(w.referee.hp[1], 200.0, f'Expected 200 HP 42mm hit; hp1={w.referee.hp[1]}, speed={car0.launch_speed}')
        self.assertGreater(w.referee.heat[0], 0.0)
        self.assertEqual(w.referee.hits[-1]['projectile'], 'large')
        self.assertEqual(w.referee.hits[-1]['damage'], 200.0)

        # 5. Detach head via arm and confirm firing locks again.
        self.assertTrue(car0.heavy_head('detach'))
        for _ in range(heavy.DURATION + 20):
            w.step([STOP, STOP])
        self.assertFalse(car0.head_mounted)
        ammo_after_detach = w.referee.ammo[0]
        for _ in range(250):
            w.step([fire_level, STOP])
        self.assertEqual(w.referee.ammo[0], ammo_after_detach)


if __name__ == '__main__':
    unittest.main()
