"""User-defined mobility profiles, from a JSON object to wheel motion."""
import json
from pathlib import Path
import unittest

import mujoco as mj
import numpy as np

from arena.cart import Cart, CartProfile, body, drive_target, load_profile, parse_vehicle

PROFILES = Path(__file__).resolve().parents[1] / 'profiles'


def example():
    return json.loads((PROFILES / 'import-example.json').read_text(encoding='utf8'))


def floor(*profiles):
    bodies = ''.join(body(i, (0., i * 2., 0., 0.), p) for i, p in enumerate(profiles))
    xml = ('<mujoco><compiler angle="radian"/><option timestep=".002" integrator="implicitfast"/>'
           '<worldbody><geom type="plane" size="10 10 .1"/>' + bodies + '</worldbody></mujoco>')
    m = mj.MjModel.from_xml_string(xml)
    d = mj.MjData(m)
    carts = [Cart(m, i, profile=p) for i, p in enumerate(profiles)]
    mj.mj_forward(m, d)
    for _ in range(400):
        for cart in carts:
            cart.drive(d, 0., 0., 0., False, True)
        mj.mj_step(m, d)
    return m, d, carts


class VehiclePackTest(unittest.TestCase):
    def test_round_trip_and_legacy(self):
        raw = example()
        p = parse_vehicle(raw)
        self.assertEqual(p.name, '轻型全向底盘')
        self.assertEqual(p.as_dict(), raw)
        self.assertEqual(parse_vehicle(json.loads(json.dumps(p.as_dict(), allow_nan=False))), p)
        raw['max_linear_mps'] = 3.
        copy = p.as_dict()
        copy['name'] = '改名'
        self.assertEqual(p.name, '轻型全向底盘')
        self.assertEqual(p.max_linear_mps, 1.5)
        old = parse_vehicle(json.loads((PROFILES / 'sample.json').read_text(encoding='utf8')))
        self.assertEqual(old, CartProfile(14, 3400, 116))
        for keys in ((1, 0, 1, True), (1, 1, -1, False)):
            self.assertEqual(drive_target(*keys), drive_target(*keys, old))

    def test_whitelist(self):
        raw = example()
        for invalid in (None, 1, [], 'sample', {}, dict(raw, path='file'), dict(raw, code='text'),
                        dict(raw, chassis_mass_kg=30, spring_n_per_m=1500)):
            with self.assertRaises(ValueError):
                parse_vehicle(invalid)
        for name in ('', 1, ['abc'], '前后 ', '名字\n', 'A' * 25, '../去别处', '<body/>',
                     'A\u202eB', '测试\x00结束', '\ud800'):
            with self.assertRaises(ValueError):
                parse_vehicle(dict(raw, name=name))
        for key in raw.keys() - {'name'}:
            for value in (True, 0, 10**400, -1, None, '1', [], float('nan'), float('inf')):
                with self.subTest(field=key, value=value), self.assertRaises(ValueError):
                    parse_vehicle({**raw, key: value})

    def test_independent_vehicle_speeds(self):
        p = parse_vehicle(example())
        m, d, carts = floor(load_profile(), p)
        self.assertAlmostEqual(m.body_subtreemass[carts[1].body_id], 14.2)
        for boost in (False, True):
            for _ in range(650):
                for c in carts:
                    c.drive(d, 1., 0., 0., boost, False)
                mj.mj_step(m, d)
            actual = [d.qvel[c.qvel_adr] for c in carts]
            np.testing.assert_allclose(actual, np.array([.9, 1.5]) * (1 if boost else .5), atol=.025)
        for _ in range(800):
            for c in carts:
                c.drive(d, 0., 0., -1., True, False)
            mj.mj_step(m, d)
        np.testing.assert_allclose([d.qvel[c.qvel_adr+5] for c in carts], [-1.2, -2.4], atol=.03)
        self.assertFalse(any(w.number for w in d.warning))

    def test_slew_and_torque_limits(self):
        p = parse_vehicle(dict(example(), wheel_torque_nm=.2))
        m, d, (c,) = floor(p)
        prev = np.zeros(3)
        peak = 0.
        for f, l, r in [(1., 1., 1.), (-1., 0., -1.), (0., 1., 0.)]:
            for _ in range(300):
                c.drive(d, f, l, r, True, False)
                diff = (c._target - prev) / m.opt.timestep
                self.assertLessEqual(np.linalg.norm(diff[:2]), p.linear_accel_mps2 + 1e-9)
                self.assertLessEqual(abs(diff[2]), p.angular_accel_radps2 + 1e-9)
                self.assertLessEqual(np.linalg.norm(c._target[:2]), p.max_linear_mps + 1e-9)
                prev = c._target.copy()
                torques = d.qfrc_applied[6:].reshape(4,4)[:,1:]
                peak = max(peak, np.linalg.norm(torques, axis=1).max())
                mj.mj_step(m, d)
        self.assertAlmostEqual(peak, p.wheel_torque_nm)
        c.drive(d, 1., 1., 1., True, True)
        np.testing.assert_array_equal(c._target, np.zeros(3))
        self.assertFalse(any(w.number for w in d.warning))
