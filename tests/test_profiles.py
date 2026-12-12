"""Tests for offline vehicle profiles and basic keyboard interpretation."""
import json
from pathlib import Path
import shutil
import tempfile
import unittest
from unittest.mock import patch

import mujoco as mj

from arena.cart import Cart, CartProfile, body, load_profile
from tools.compare_input import CONTROL, compare


class ProfileTest(unittest.TestCase):
    def test_default_and_invalid_profile_names(self):
        p = (0., 0., 0., 0.)
        self.assertEqual(body(0, p), body(0, p, 'sample'))
        self.assertEqual(body(0, p, load_profile('sample')), body(0, p))
        with self.assertRaises(ValueError):
            body(0, p, '../sample')
        with self.assertRaises(TypeError):
            body(0, p, {})

    def test_parameter_bounds_and_json_structure(self):
        for invalid in (
            (0, 3400, 110), (float('nan'), 3400, 110), (True, 3400, 110),
            (14, "3400", 110), (14, 3400, -1), (30, 1500, 110),
        ):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                CartProfile(*invalid)
        with tempfile.TemporaryDirectory() as folder, patch('arena.cart._PROFILE_DIR', Path(folder)):
            for invalid in ([], {}, {'mass': 12}, dict(chassis_mass_kg=14, spring_n_per_m=3400,
                                                      damping_ns_per_m=116, extra=5)):
                (Path(folder) / 'sample.json').write_text(json.dumps(invalid), encoding='utf8')
                with self.assertRaises(ValueError):
                    load_profile()

    def test_mass_damping_and_response_change(self):
        bodies = body(0, (0., 1., 0., 0.)) + body(1, (0., -1., 0., 0.), 'heavy')
        model = mj.MjModel.from_xml_string(
            '<mujoco><compiler angle="radian"/><option timestep=".002" integrator="implicitfast"/>'
            '<worldbody><geom type="plane" size="10 10 .1"/>' + bodies + '</worldbody></mujoco>')
        data = mj.MjData(model)
        a, b = Cart(model, 0), Cart(model, 1)
        self.assertAlmostEqual(model.body_subtreemass[a.body_id], 16.2)
        self.assertAlmostEqual(model.body_subtreemass[b.body_id], 24.2)
        self.assertGreater(model.dof_damping[b.qvel_adr + 6], model.dof_damping[a.qvel_adr + 6])
        mj.mj_forward(model, data)
        for k in range(1000):
            for cart in (a, b):
                cart.drive(data, 1., 0., 0., True, k < 250)
            mj.mj_step(model, data)
            if k == 249:
                self.assertLess(data.qpos[b.qpos_adr + 2], data.qpos[a.qpos_adr + 2] - .001)
            if k == 500:
                self.assertLess(data.qvel[b.qvel_adr], data.qvel[a.qvel_adr] - .05)
        self.assertGreater(data.qvel[b.qvel_adr], .85)
        self.assertFalse(any(w.number for w in data.warning))

    @unittest.skipUnless((CONTROL / 'src/input.cpp').exists() and
                         any(shutil.which(cmd) for cmd in ('c++', 'g++', 'clang++')),
                         'Optional matching C++ source and compiler unavailable')
    def test_keyboard_combinations(self):
        result = compare()
        self.assertTrue(result['passed'], result['mismatches'])
        self.assertEqual(result['compared'], 128)


if __name__ == '__main__':
    unittest.main()
