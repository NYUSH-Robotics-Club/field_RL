"""End-to-end tests for simulated camera vision + lower-level motor tracking on UC Power Rune."""
import json
import math
import tempfile
import unittest

import mujoco as mj
import numpy as np

from arena.rune import PowerRune, big_rune_omega, big_rune_angle, AXIS
from arena.session import Room
from arena.world import World
from tools.scene import PROJECT, REVISION

cached = unittest.skipUnless((PROJECT / '.cache' / (REVISION + '.zip')).is_file(),
                             'UC reference not cached')

IDLE = (0., 0., 0., False, False, False, False, 0., 0., None, 0., 0., 'chassis', False)


def _vision_cmd(enabled=True):
    return (0., 0., 0., False, True, False, False, 0., 0., None, 0., 0., 'chassis', enabled)


class PowerRuneKinematicsTest(unittest.TestCase):
    def test_big_rune_speed_and_hit_progression(self):
        rune = PowerRune()
        # Official sinusoidal speed bounds: 1.305 +/- 0.780 rad/s.
        omegas = [big_rune_omega(t * 0.1) for t in range(100)]
        self.assertGreater(max(omegas), 2.0)
        self.assertLess(min(omegas), 0.6)
        self.assertGreater(big_rune_angle(2.0), big_rune_angle(1.0))

        # Five consecutive hits on active blades complete one full activation.
        for expected_hit in range(1, 6):
            idx, center, _, normal = rune.active_target(1, t=expected_hit * 0.5)
            hit = rune.check_segment(center + normal * 0.15, center - normal * 0.15, t=expected_hit * 0.5)
            self.assertIsNotNone(hit)
            self.assertEqual(hit['panel'], idx)
            self.assertGreaterEqual(hit['ring'], 9)
        self.assertEqual(rune.state(1)['activations'], 1)
        self.assertEqual(rune.state(1)['totalHits'], 5)


@cached
class CrossRuneVisionIntegrationTest(unittest.TestCase):
    def test_one_click_vision_tracks_and_hits_rotating_power_rune(self):
        world = World(field='uc', profile='cross', free=True)
        world.reset()
        cart = world.carts[0]
        # Place red 01 in front of the red Power Rune face at ~7.2 m facing the rune.
        pos = -AXIS * 7.2
        q = cart.qpos_adr
        world.data.qpos[q:q + 3] = [pos[0], pos[1], 0.35]
        # Face toward hub (+AXIS = (+0.707, -0.707) -> yaw = -pi/4).
        yaw0 = math.atan2(-pos[1], -pos[0])
        world.data.qpos[q + 3:q + 7] = [math.cos(yaw0 / 2.0), 0., 0., math.sin(yaw0 / 2.0)]
        world.data.qvel[:] = 0.
        mj.mj_forward(world.model, world.data)

        # Warm up 100 steps idle, then enable one-click vision tracking.
        for _ in range(100):
            world.step([IDLE] * len(world.carts))

        locked_steps = 0
        for _ in range(4000):  # 8 seconds of simulation
            world.step([_vision_cmd(True)] + [IDLE] * (len(world.carts) - 1))
            st = cart.gimbal.state()
            self.assertEqual(st['fault'], 'none')
            v = cart.vision.snapshot()
            self.assertTrue(v['enabled'])
            self.assertTrue(v['valid'])
            if v['state'] == 'ready':
                locked_steps += 1
            if world.rune.state(-1)['totalHits'] >= 2:
                break

        self.assertGreater(locked_steps, 20, 'Vision should converge to READY lock on rotating rune')
        self.assertGreaterEqual(
            world.rune.state(-1)['totalHits'], 1,
            f'One-click vision should physically hit at least one rotating blade: {world.rune.state(-1)}')

        # Turning vision off must cleanly return control to manual without any fault.
        for _ in range(150):
            world.step([IDLE] * len(world.carts))
        self.assertFalse(cart.vision.snapshot()['enabled'])
        self.assertEqual(cart.gimbal.state()['fault'], 'none')
        self.assertTrue(cart.gimbal.state()['manual'])

    def test_room_one_click_vision_command_and_power_rune_payload(self):
        with tempfile.TemporaryDirectory() as tmp:
            room = Room('uc', tmp, profile='cross')
            room.load()
            room.command('host', {'type': '_join'}, 0.)
            room.command('host', {'type': 'seat', 'i': 0}, 0.)
            room.command('host', {'type': 'vision', 'enabled': True}, 0.)
            room.advance(0.2, 100)
            room.publish()
            packet = json.loads(room.packet)
            self.assertTrue(packet['powerRune']['interactive'])
            self.assertIn('angle', packet['powerRune'])
            self.assertTrue(packet['cars'][0]['drive']['vision']['enabled'])
            room.command('host', {'type': 'vision', 'enabled': False}, 0.2)
            room.advance(0.1, 50)
            room.publish()
            packet2 = json.loads(room.packet)
            self.assertFalse(packet2['cars'][0]['drive']['vision']['enabled'])


if __name__ == '__main__':
    unittest.main()
