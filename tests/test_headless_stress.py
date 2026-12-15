"""Run with MUJOCO_GL=disable python -m unittest tests.test_headless_stress."""
import json
import math
import unittest

import numpy as np

from arena.world import PERIOD, STOP, World


class HeadlessStressTest(unittest.TestCase):
    def _start(self, field, *, relief=False):
        self.world = World(field, profile='sample', relief=relief)
        self.assertEqual(len(self.world.carts), {'ul1': 2, 'ul3': 6}[field])
        # MuJoCo advances while the chassis settles, before the round clock starts.
        self.settled_time = self.world.data.time
        return self._check_state(0)

    def _check_state(self, tick):
        data = self.world.data
        self.assertEqual(self.world.tick, tick)
        self.assertAlmostEqual(data.time, self.settled_time + tick * PERIOD, delta=1e-10)
        self.assertFalse(any(w.number for w in data.warning), f'warning at tick {tick}')
        for key in ('qpos', 'qvel', 'qacc'):
            self.assertTrue(np.isfinite(getattr(data, key)).all(), f'{key} at tick {tick}')

        frame = self.world.frame()
        self.assertEqual(frame['t'], round(tick * PERIOD, 3))
        self.assertFalse(frame['ended'])
        json.dumps(frame, allow_nan=False)
        for cart, car in zip(self.world.carts, frame['cars'], strict=True):
            start = cart.qpos_adr + 3
            self.assertAlmostEqual(math.hypot(*data.qpos[start:start+4]), 1., delta=1e-10)
            # Each of the four published components is rounded to six decimals.
            self.assertEqual(len(car['q']), 4)
            self.assertAlmostEqual(math.hypot(*car['q']), 1., delta=1.1e-6)
        return frame

    def _drive(self, command, ticks=1):
        controls = [command] * len(self.world.carts)
        start = self.world.tick
        for tick in range(start + 1, start + ticks + 1):
            self.world.step(controls)
            frame = self._check_state(tick)
        return frame['cars']

    def test_combined_motion_reversal_and_hard_brake(self):
        self._start('ul1')
        data = self.world.data
        for sign, ticks in ((1, 450), (-1, 550)):
            moving = self._drive((sign, .55 * sign, .65 * sign, True, False), ticks)
            for cart, car in zip(self.world.carts, moving, strict=True):
                # The two spawns face opposite ways. Check motion in each chassis frame.
                rotation = data.xmat[cart.body_id].reshape(3, 3)
                start = cart.qvel_adr
                forward, lateral, _ = rotation.T @ data.qvel[start:start+3]
                self.assertGreater(sign * forward, .5)
                self.assertGreater(sign * lateral, .15)
                self.assertGreater(sign * car['w'], .5)

        braking = self._drive(STOP, 125)
        stopped = self._drive(STOP, 225)
        for before, during, after in zip(moving, braking, stopped, strict=True):
            self.assertLess(during['v'], .25 * before['v'])
            self.assertLess(abs(during['w']), .05)
            self.assertLess(after['v'], .02)
            self.assertLess(math.dist(before['p'][:2], after['p'][:2]), .16)

    def test_held_input_for_ten_seconds(self):
        previous = self._start('ul1')['cars']
        distance = np.zeros(len(previous))
        # Half-second chords give a lower bound on travel even when a loop closes.
        for _ in range(20):
            cars = self._drive((.75, -.15, 1., True, False), 250)
            for i, car in enumerate(cars):
                distance[i] += math.dist(previous[i]['p'][:2], car['p'][:2])
            previous = cars
        for metres, car in zip(distance, cars, strict=True):
            self.assertGreater(metres, 4.)
            self.assertGreater(car['v'], .25)

    def test_relief_pad_to_track(self):
        initial = self._start('ul3', relief=True)['cars']
        peak = np.zeros(len(initial))
        for _ in range(1000):
            cars = self._drive((1., 0., 0., True, False))
            for i, car in enumerate(cars):
                # Only count disturbances while the wheels cross the pad edge.
                if 1.7 < abs(car['p'][1]) < 2.3:
                    az = car['imu']['accel'][2]
                    peak[i] = max(peak[i], abs(az - initial[i]['imu']['accel'][2]))

        # All six carts should feel the edge, then settle on the track 3 mm below.
        for before, after, disturbance in zip(initial, cars, peak, strict=True):
            self.assertLess(abs(after['p'][1]), 1.5)
            self.assertGreater(disturbance, 1.)
            self.assertAlmostEqual(before['p'][2] - after['p'][2], .003, delta=.0005)
            self.assertAlmostEqual(after['imu']['accel'][2], 9.81, delta=.1)

    def test_corner_contacts_and_reset_replay(self):
        initial = self._start('ul1')
        world = self.world
        walls = {'red_end', 'red_side', 'blue_end', 'blue_side'}

        def physics_state():
            data = world.data
            return np.concatenate((data.qpos, data.qvel, data.qacc))

        def reverse_into_corners():
            reverse = (-1., 0., 0., True, False)
            trace = [physics_state()]
            for tick in range(1, 601):
                cars = self._drive(reverse)
                trace.append(physics_state())
                for car in cars:
                    self.assertLess(max(map(abs, car['p'][:2])), 2.5)
                    if tick == 250:  # Still moving just before impact.
                        self.assertGreater(car['v'], .5)

            contacts = {world.model.geom(int(g)).name for g in world.data.contact.geom.flat}
            self.assertTrue(walls.issubset(contacts), contacts)
            for car in cars:
                self.assertLess(car['v'], .02)
            return trace

        expected = reverse_into_corners()
        for cycle in range(2):
            with self.subTest(cycle=cycle):
                world.reset()
                self.assertEqual(self._check_state(0), initial)
                np.testing.assert_allclose(reverse_into_corners(), expected, rtol=0, atol=1e-10)
