"""Regression and stress tests for CrossTunnel extend/retract posture stability.

Covers the out-of-bounds bugs reproduced in MuJoCo simulation:
1. Retract arrival window vs RETRACTED state tolerance mismatch;
2. Identical path_phase_error pause and fault thresholds deadlocking phase sync;
3. Dynamic bump/rebound overshoot past +/-tolerance triggering false TRAVEL/ALIGNMENT;
4. Rapid posture toggling and chassis-motion coupling during retract/extend cycles.
"""
import random
import unittest

from arena import cross_gimbal
from arena.world import World

IDLE = (0., 0., 0., False, False, False, False, 0., 0., None, 0., 0., 'chassis')


def _cmd(fwd=0., left=0., turn=0., boost=False, brake=False,
         yaw=0., pitch=0., posture=None, ys=0., ps=0., frame='chassis'):
    return (fwd, left, turn, boost, brake, False, False,
            yaw, pitch, posture, ys, ps, frame)


class CrossPostureStressTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.world = World(field='ul3', profile='cross')

    def _run(self, fn, steps=3500):
        w = self.world
        w.reset()
        cart = w.carts[0]
        for step in range(steps):
            st = cart.gimbal.state()
            w.step([fn(step, st)] + [IDLE] * (len(w.carts) - 1))
            st = cart.gimbal.state()
            self.assertEqual(
                st['fault'], cross_gimbal.NONE,
                f'Unexpected fault at step {step}: {st}')
        return cart.gimbal.state()

    def test_retract_and_extend_while_driving_in_turret_frame(self):
        st = self._run(
            lambda s, _: _cmd(
                fwd=1., turn=1., frame='turret',
                posture='retract' if s == 100 else ('extend' if s == 1800 else None)),
            steps=3500)
        self.assertEqual(st['posture'], cross_gimbal.EXTENDED)

    def test_repeated_retract_extend_cycles_while_moving(self):
        transitions = set()
        w = self.world
        w.reset()
        cart = w.carts[0]
        for s in range(4500):
            st = cart.gimbal.state()
            transitions.add(st['posture'])
            posture = None
            if st['posture'] == cross_gimbal.EXTENDED and s > 20 and s % 20 == 0:
                posture = 'retract'
            elif st['posture'] == cross_gimbal.RETRACTED and s % 20 == 0:
                posture = 'extend'
            w.step([_cmd(fwd=.6, turn=.5, frame='turret', posture=posture)]
                   + [IDLE] * (len(w.carts) - 1))
            self.assertEqual(cart.gimbal.state()['fault'], cross_gimbal.NONE)
        self.assertIn(cross_gimbal.RETRACTED, transitions)
        self.assertIn(cross_gimbal.EXTENDED, transitions)

    def test_retract_and_extend_over_ul3_bump_without_travel_fault(self):
        st = self._run(
            lambda s, _: _cmd(
                fwd=1., boost=True,
                posture='retract' if s == 400 else ('extend' if s == 2000 else None)),
            steps=3800)
        self.assertEqual(st['posture'], cross_gimbal.EXTENDED)

    def test_adversarial_random_motion_and_posture_toggles(self):
        rng = random.Random(42)
        cur = [0., 0., 0., False, False, 0., 0., 'chassis']

        def fuzz(s, st):
            if s % 120 == 0:
                cur[0] = rng.uniform(-1., 1.)
                cur[1] = rng.uniform(-1., 1.)
                cur[2] = rng.uniform(-1., 1.)
                cur[3] = rng.random() < 0.3
                cur[4] = rng.random() < 0.1
                cur[5] = rng.uniform(-1., 1.)
                cur[6] = rng.uniform(-1., 1.)
                cur[7] = 'turret' if rng.random() < 0.5 else 'chassis'
            posture = None
            if s % 350 == 100:
                if st['posture'] == cross_gimbal.EXTENDED:
                    posture = 'retract'
                elif st['posture'] == cross_gimbal.RETRACTED:
                    posture = 'extend'
                else:
                    posture = rng.choice(['retract', 'extend'])
            return _cmd(cur[0], cur[1], cur[2], cur[3], cur[4],
                        cur[5], cur[6], posture, 0., 0., cur[7])

        self._run(fuzz, steps=5000)

    def test_phase_pause_threshold_is_strictly_below_fault_threshold(self):
        cfg = cross_gimbal.build_config()
        self.assertEqual(cfg.posture.path_phase_error, 0.025)
        self.assertLess(cfg.posture.path_phase_pause_ratio, 1.0)
        self.assertGreater(cfg.posture.path_phase_pause_ratio, 0.0)


if __name__ == '__main__':
    unittest.main()
