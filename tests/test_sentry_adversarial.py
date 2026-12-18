"""UL3 autonomous simulator regressions. Run the longer sweep separately."""
import math
import tempfile
import unittest

from arena.nav_motion import ProgressWatch
from arena.world import STOP
from tools.train_sentry_adversarial import Trial, forbidden, run, setup


class AdversarialTests(unittest.TestCase):
    def test_wrapped_rotation_and_progress(self):
        watch = ProgressWatch()
        for i in range(5):
            self.assertFalse(watch.update(i/5, (.01*i, 0.), math.remainder(3+i, math.tau), 4.2))
        self.assertTrue(watch.update(1., (.02, 0.), 8.-math.tau, 4.2))
        self.assertFalse(watch.update(1.1, (.15, 0.), 1., 4.2))
        self.assertTrue(watch.update(4.2, (.16, 0.), 1., 4.2))

    def test_both_swept_exclusions(self):
        for sign in (-1, 1):
            for y in (.8, 3.46):
                self.assertTrue(forbidden(-3.8*sign, sign*y, .36))
                self.assertFalse(forbidden(-4.*sign, sign*y, .36))

    def test_policy_cannot_steer_departure(self):
        with tempfile.TemporaryDirectory() as folder:
            for profile in ('mixed', 'sentry'):
                room = setup(folder, Trial('breakout', 1, profile=profile))
                driver = room.navigation.driver
                driver.policy.evaluate = lambda *_: dict(active=True, spin_evade=True)
                for _ in range(100):
                    command = driver.control()
                    self.assertEqual(command[:5], driver.tracker.move)
                    self.assertFalse(driver.status()['spin_evade'])
                    room.world.step([command] + [STOP]*5)
                self.assertGreater(math.dist(driver.tracker.pose.xy, driver.tracker.home), .03)

    def test_stall_replans_without_yaw(self):
        with tempfile.TemporaryDirectory() as folder:
            room = setup(folder, Trial('breakout', 1))
            driver = room.navigation.driver
            driver.control()
            nav = driver.tracker
            nav.escape = None
            nav.watch.rotation = math.tau
            nav.initial_heading = nav.pose.yaw
            nav.path = [nav.home]
            nav.mode = 'patrol'  # Away from the automatic opening branch.
            move = nav._follow(driver.sensors.read(room.world))
            self.assertEqual(nav.fsm, 'recovery')
            self.assertEqual(nav.path, [])
            self.assertEqual(move[2], 0.)
            self.assertGreater(math.hypot(*move[:2]), 0.)

    def test_clearance_gate(self):
        with tempfile.TemporaryDirectory() as folder:
            # The mixed lineup leaves a wider lane for the workbench.
            # Use the tightly spaced all-sentry grid for the blocked scan.
            room = setup(folder, Trial('breakout', 1, profile='sentry'))
            nav = room.navigation.tracker
            room.navigation.driver.control()
            grid = nav.grid
            self.assertFalse(grid.clear_to_spin(nav.pose.xy, nav.spin_margin))
            grid.nearby = grid.nearby[:0]
            grid.cost.fill(1.)
            grid.clearance = 2.
            self.assertTrue(grid.clear_to_spin(nav.pose.xy, nav.spin_margin))
            grid.clearance = .6
            self.assertFalse(grid.clear_to_spin(nav.pose.xy, nav.spin_margin))

    def test_mixed_workbench_lane_clearance(self):
        with tempfile.TemporaryDirectory() as folder:
            room = setup(folder, Trial('breakout', 1, profile='mixed'))
            nav = room.navigation.tracker
            room.navigation.driver.control()
            grid = nav.grid
            radius = grid.radius + nav.spin_margin
            self.assertGreater(grid.clearance, radius)
            self.assertGreater(min(math.dist(p, nav.pose.xy) for p in grid.nearby), radius)
            self.assertTrue(grid.clear_to_spin(nav.pose.xy, nav.spin_margin))
            grid.clearance = radius
            self.assertFalse(grid.clear_to_spin(nav.pose.xy, nav.spin_margin))

    def test_mixed_fleet(self):
        for relief in (False, True):
            with self.subTest(relief=relief):
                result = run(Trial('breakout', 18, relief=relief))
                self.assertLessEqual(result['exit'] or math.inf, 6, result)
                self.assertLessEqual(result['center'] or math.inf, 18, result)
                for metric in ('stalls', 'violations', 'collisions'):
                    self.assertEqual(result[metric], 0, result)

    def test_contested_hold(self):
        result = run(Trial('rush', 45))
        self.assertEqual(set(result['blue_entries']), {3, 4}, result)
        self.assertGreater(result['contest'], 0, result)
        self.assertGreater(result['control'], 0, result)
        self.assertGreater(result['presence'], 23, result)
        for metric in ('stalls', 'violations', 'collisions'):
            self.assertEqual(result[metric], 0, result)

    def test_retreat_heal_recapture(self):
        result = run(Trial('heal', 75))
        times = [result[key] for key in ('center', 'damage', 'supply', 'healed', 'reexit', 'recapture')]
        self.assertNotIn(None, times, result)
        self.assertTrue(all(a < b for a, b in zip(times, times[1:])), result)
        self.assertLessEqual(times[4]-times[3], 6., result)
        for metric in ('stalls', 'violations', 'collisions'):
            self.assertEqual(result[metric], 0, result)

    def test_corridor_blocker(self):
        for seed in (7, 19):
            with self.subTest(seed=seed):
                result = run(Trial('blocker', 25, seed))
                self.assertEqual(result['blue_entries'], [3], result)
                self.assertGreater(result['presence'], 10., result)
                for metric in ('stalls', 'violations', 'collisions'):
                    self.assertEqual(result[metric], 0, result)
