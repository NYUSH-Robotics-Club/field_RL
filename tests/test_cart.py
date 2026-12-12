"""No display, network or hardware is needed for these tests."""
import math
import unittest

import mujoco as mj
import numpy as np

from arena.cart import Cart, body, CAMERA_POS, CAMERA_PITCH
from tools.drive_check import run_checks


def fixture(*spawns, terrain=''):
    xml = ('<mujoco><compiler angle="radian"/><option timestep=".002" integrator="implicitfast"/>'
           '<worldbody><geom type="plane" size="10 10 .1"/>' + terrain
           + ''.join(body(k, p) for k, p in enumerate(spawns)) + '</worldbody></mujoco>')
    model = mj.MjModel.from_xml_string(xml)
    data = mj.MjData(model)
    mj.mj_forward(model, data)
    return model, data, [Cart(model, k) for k in range(len(spawns))]


class CartTest(unittest.TestCase):
    def test_keyboard_and_braking(self):
        for sample in run_checks()['runs']:
            with self.subTest(case=sample['case']):
                self.assertTrue(sample['passed'], sample)

    def test_camera_and_rotated_motion(self):
        model, data, (cart,) = fixture((1., 2., 0., math.pi / 2))
        cam = data.camera(cart.camera_name)
        np.testing.assert_allclose(cam.xpos, [1., 2. + CAMERA_POS[0], .17 + CAMERA_POS[2]])
        np.testing.assert_allclose(-cam.xmat.reshape(3, 3)[:, 2],
                                   [0., math.cos(CAMERA_PITCH), math.sin(CAMERA_PITCH)], atol=1e-8)
        for _ in range(1000):
            cart.drive(data, 1., 0., 0., False, False)
            mj.mj_step(model, data)
        self.assertAlmostEqual(data.qpos[0], 1., places=5)
        self.assertGreater(data.qpos[1], 2.7)
        self.assertAlmostEqual(data.qpos[2], .15, places=3)

    def test_no_teleport_or_air_drive(self):
        model, data, (cart,) = fixture((0., 0., 3., .5))
        for _ in range(100):
            before = data.qpos.copy()
            cart.drive(data, 1., 0., 0., True, False)
            np.testing.assert_array_equal(data.qpos, before)
            self.assertEqual(np.count_nonzero(data.qfrc_applied[:6]), 0)
            mj.mj_step(model, data)
        self.assertLess(np.linalg.norm(data.qpos[:2]), .005)
        self.assertLess(data.qvel[2], -1.8)

    def test_reset_and_suspension(self):
        model, data, (cart,) = fixture((0., 0., 0., 0.))
        snapshots = []
        for _ in range(2):
            mj.mj_resetData(model, data)
            mj.mj_forward(model, data)
            for _ in range(1000):
                cart.drive(data, 1., .5, .6, True, False)
                mj.mj_step(model, data)
            snapshots.append(data.qpos.copy())
        np.testing.assert_allclose(*snapshots, atol=1e-10)
        self.assertTrue(np.all(data.qpos[7::5] > .001))
        self.assertTrue(np.all(data.qpos[7::5] < .04))

    def test_ramp_ascent(self):
        a = math.radians(12.)
        cx = .5 + .5 * math.cos(a) + .04 * math.sin(a)
        cz = .5 * math.sin(a) - .04 * math.cos(a)
        ramp = (f'<geom type="box" size=".5 .6 .04" pos="{cx} 0 {cz}" euler="0 {-a} 0"/>'
                f'<geom type="box" size="2 .6 .04" pos="{2.5+math.cos(a)} 0 {math.sin(a)-.04}"/>')
        model, data, (cart,) = fixture((0., 0., 0., 0.), terrain=ramp)
        for _ in range(1800):
            cart.drive(data, 1., 0., 0., True, False)
            mj.mj_step(model, data)
        self.assertGreater(data.qpos[0], 2.)
        self.assertAlmostEqual(data.qpos[2], .15 + math.sin(a), places=2)

    def test_multiple_drivers_and_contact(self):
        model, data, (a, b) = fixture((-1., 0., 0., 0.), (1., 0., 0., math.pi))
        self.assertEqual(b.qpos_adr, 27)
        self.assertEqual(b.qvel_adr, 22)
        for _ in range(1500):
            a.drive(data, 1., 0., 0., True, False)
            b.drive(data, 1., 0., 0., True, False)
            mj.mj_step(model, data)
        self.assertTrue(.50 < data.qpos[b.qpos_adr] - data.qpos[a.qpos_adr] < .55)
        self.assertFalse(any(w.number for w in data.warning))

    def test_long_running(self):
        model, data, (cart,) = fixture((0., 0., 0., 0.))
        for _ in range(30000):
            cart.drive(data, .6, -.3, .5, True, False)
            mj.mj_step(model, data)
        self.assertTrue(np.isfinite(data.qpos).all())
        self.assertLess(np.linalg.norm(data.qpos[:2]), 3.)
        self.assertFalse(any(w.number for w in data.warning))


if __name__ == '__main__':
    unittest.main()
