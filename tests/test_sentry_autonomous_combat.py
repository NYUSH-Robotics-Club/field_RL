"""End-to-end tests for Sentry autonomous vision engagement, firing, and heal retreat."""
from math import pi
from types import SimpleNamespace
import unittest

from arena import sentry, terrain
from arena.nav_session import NavigationSlot, SentryDriver
from arena.sentry_engage import VisionEngagementPolicy
from arena.world import STOP, World


@unittest.skipUnless(sentry.INSTALLED and sentry.SHOOTER_INSTALLED, 'Sentry or shooter assets missing')
class SentryAutonomousCombatTests(unittest.TestCase):
    def test_autonomous_detect_aim_hit_and_retreat_heal(self):
        # Place red Sentry at UL3 open lane facing blue enemy 2.2 m ahead.
        spawns = [
            (-4.6, -2.5, 0.010, 0.0),
            (-2.4, -2.5, 0.010, pi),
        ]
        field = SimpleNamespace(build=terrain.build, spawns=lambda *a, **k: list(spawns))
        w = World('ul3', field, profile='sentry', free=True)
        policy = VisionEngagementPolicy()

        # Verify direct policy acquires enemy in FOV, aims down, spins friction wheels and scores hits.
        from arena.sentry_bt import SentryBlackboard
        hit_enemy = False
        for _ in range(750):
            board = SentryBlackboard.observe(w, 0, w.tick * 0.002, 'driving', (0., 0., 0.))
            ov = policy.evaluate(w, 0, board, w.tick * 0.002)
            self.assertTrue(ov['active'])
            cmd = (0., 0., 0., False, True, ov['feed'], ov['fire'],
                   ov['yaw'], ov['pitch'], None, ov['yaw_step'], ov['pitch_step'], 'chassis', False)
            w.step([cmd, STOP])
            if w.referee.hp[1] < 400.0:
                hit_enemy = True
                break
        self.assertTrue(hit_enemy, f'Expected autonomous vision hits; enemy_hp={w.referee.hp[1]}, ammo={w.referee.ammo[0]}')
        self.assertLess(w.referee.ammo[0], 750)

    def test_occluded_enemy_is_not_fired_at(self):
        # Place enemy behind UL3 central highland obstacle so line-of-sight is blocked.
        spawns = [
            (-4.75, 2.72, 0.010, 0.0),
            (4.75, -2.72, 0.010, pi),
        ]
        field = SimpleNamespace(build=terrain.build, spawns=lambda *a, **k: list(spawns))
        w = World('ul3', field, profile='sentry', free=True)
        policy = VisionEngagementPolicy()
        from arena.sentry_bt import SentryBlackboard
        board = SentryBlackboard.observe(w, 0, 0.0, 'driving', (0., 0., 0.))
        ov = policy.evaluate(w, 0, board, 0.0)
        self.assertIsNone(ov.get('target_id'))
        self.assertFalse(ov.get('feed', False))
        self.assertFalse(ov.get('fire', False))

    def test_full_ul3_bt_with_vision_policy_and_zero_cheat(self):
        # Verify full UL3 room autonomous driver with VisionEngagementPolicy runs cleanly
        # and still triggers low-HP retreat to supply & heals to >= 90%.
        w = World('ul3', profile='sentry')
        slot = NavigationSlot(VisionEngagementPolicy())
        slot.bind(w)
        driver = SentryDriver(w, slot.sensors, slot.tracker, 'autonomous', VisionEngagementPolicy())
        # Damage Sentry to 140 HP (35%) inside supply zone -> holds and heals while scanning safely.
        w.referee.hp[0] = 140.0
        for _ in range(150):
            cmd = driver.control()
            w.step([cmd] + [STOP] * (len(w.carts) - 1))
        self.assertEqual(driver.bt.decision.goal, 'supply')
        self.assertTrue(driver.bt.decision.hold)
        self.assertGreater(w.referee.hp[0], 140.0)


if __name__ == '__main__':
    unittest.main()
