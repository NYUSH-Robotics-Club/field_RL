"""Run with MUJOCO_GL=disable python -m unittest tests.test_headless_smoke."""
import json
import unittest

import numpy as np

from arena.world import PERIOD, STOP, World


class HeadlessSmokeTest(unittest.TestCase):
    def test_sample_rollout_and_reset(self):
        world = World('ul3', profile='sample')
        initial = world.frame()
        self.assertEqual(initial['t'], 0)
        self.assertEqual(len(world.carts), 6)
        controls = [(.25, 0., 0., False, False)] + [STOP] * 5
        self.assertEqual(np.shape(controls), (6, 5))

        for tick in range(1, 501):
            self.assertIsNone(world.step(controls))
            frame = world.frame()
            self.assertEqual(frame['t'], round(tick * PERIOD, 3))
            self.assertFalse(frame['ended'])
            self.assertEqual(frame['scores'], [600, 600])
            self.assertEqual(len(frame['zones']), 3)
            cars = frame['cars']
            for key, size in (('p', 3), ('q', 4)):
                self.assertEqual(np.shape([car[key] for car in cars]), (6, size))
            for key in ('accel', 'gyro'):
                self.assertEqual(np.shape([car['imu'][key] for car in cars]), (6, 3))
            json.dumps(frame, allow_nan=False)

            for key, size in (('qpos', world.model.nq), ('qvel', world.model.nv),
                              ('qacc', world.model.nv)):
                values = getattr(world.data, key)
                self.assertEqual(values.shape, (size,))
                self.assertTrue(np.isfinite(values).all(), f'{key} at tick {tick}')
            self.assertFalse(any(w.number for w in world.data.warning), tick)

        self.assertGreater(frame['cars'][0]['v'], 0.)
        self.assertIsNone(world.reset())
        self.assertEqual(world.frame(), initial)
