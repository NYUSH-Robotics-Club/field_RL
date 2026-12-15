"""Tests for universal zero-truth armor aim assist and all-vehicle UC Power Rune vision."""
from math import pi
from types import SimpleNamespace
import unittest

from arena import cross, sentry, terrain
from arena.armor_vision import ArmorVisionSystem
from arena.sentry_engage import universal_armor_assist
from arena.world import PERIOD, STOP, World


@unittest.skipUnless(
    sentry.INSTALLED and cross.INSTALLED and cross.SHOOTER_INSTALLED and cross.GIMBAL_INSTALLED,
    'Local sentry/cross assets missing',
)
class UniversalAimAndRuneTests(unittest.TestCase):
    def _run_armor_assist_duel(self, shooter_profile):
        spawns = [
            (-4.6, -2.5, 0.010, 0.0),
            (-2.4, -2.5, 0.010, pi),
        ]
        field = SimpleNamespace(build=terrain.build, spawns=lambda *a, **k: list(spawns))
        w = World('ul3', field, profile='mixed', free=True, seat_profiles=[shooter_profile, 'sentry'])
        vision = ArmorVisionSystem(w.model, 0, w.teams[0], profile=shooter_profile)
        try:
            start_hp = w.referee.hp[1]
            # Operator holds fire+feed with armorAssist active; assist aims via RGB+Kalman only.
            base_cmd = (0., 0., 0., False, True, True, True, 0., 0., None, 0., 0., 'chassis', False)
            hit = False
            for _ in range(700):
                now_s = w.tick * PERIOD
                vision.update(w.data, now_s)
                cmd = universal_armor_assist(w, 0, vision, base_cmd, now_s)
                w.step([cmd, STOP])
                if w.referee.hp[1] < start_hp:
                    hit = True
                    break
            self.assertTrue(hit, f'{shooter_profile} assist failed to score hit; hp={w.referee.hp[1]}')

            # Once enemy is dead (LEDs off), vision loses track after coast-down and assist stops steering.
            w.referee.hp[1] = 0.0
            for _ in range(300):
                now_s = w.tick * PERIOD
                vision.update(w.data, now_s)
                w.step([STOP, STOP])
            self.assertFalse(vision.last_track.valid)
            neutral = universal_armor_assist(w, 0, vision, base_cmd, w.tick * PERIOD)
            self.assertEqual(neutral, base_cmd)
        finally:
            vision.close()

    def test_universal_armor_assist_works_on_sentry(self):
        self._run_armor_assist_duel('sentry')

    def test_universal_armor_assist_works_on_cross(self):
        self._run_armor_assist_duel('cross')

    def test_sentry_uc_power_rune_auto_hit(self):
        # Place Sentry in front of the real UC Big Power Rune face, matching test_cross_rune_vision.
        from math import cos, sin
        import mujoco as mj
        from arena.rune import AXIS
        from tools.scene import PROJECT, REVISION
        if not (PROJECT / '.cache' / (REVISION + '.zip')).is_file():
            self.skipTest('UC reference not cached')
        w = World('uc', profile='sentry', free=True)
        w.reset()
        cart = w.carts[0]
        pos = -AXIS * 7.2
        q = cart.qpos_adr
        w.data.qpos[q:q + 3] = [pos[0], pos[1], 0.35]
        yaw = -pi / 4.0
        w.data.qpos[q + 3:q + 7] = [cos(yaw / 2.0), 0.0, 0.0, sin(yaw / 2.0)]
        w.data.qvel[cart.qvel_adr:cart.qvel_adr + 6] = 0.0
        mj.mj_forward(w.model, w.data)
        self.assertIsNotNone(w.rune)
        self.assertIsNotNone(cart.vision)

        vision_cmd = (0., 0., 0., False, True, False, False, 0., 0., None, 0., 0., 'chassis', True)
        idle_cmd = (0., 0., 0., False, True, False, False, 0., 0., None, 0., 0., 'chassis', False)
        others = [idle_cmd] * (len(w.carts) - 1)
        for _ in range(1800):
            w.step([vision_cmd] + others)
            if w.rune.state(1)['totalHits'] >= 1:
                break
        self.assertGreaterEqual(
            w.rune.state(1)['totalHits'], 1,
            f'Expected Sentry UC Power Rune hit; state={cart.vision.snapshot()} ammo={w.referee.ammo[0]}'
        )


if __name__ == '__main__':
    unittest.main()
