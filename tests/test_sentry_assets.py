"""Check the shipped CAD reduction without requiring STEP tools at runtime."""
from hashlib import sha256
import json
from pathlib import Path
import struct
import unittest

import numpy as np


ASSETS = Path(__file__).resolve().parents[1] / 'local-models'


@unittest.skipUnless((ASSETS / 'sentry-model.json').exists(), 'No local Sentry assembly')
class SentryAssets(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = json.loads((ASSETS / 'sentry-model.json').read_bytes())
        cls.budget = json.loads((ASSETS / 'sentry-budget.json').read_bytes())
        cls.glb = (ASSETS / 'sentry.glb').read_bytes()
        size, = struct.unpack_from('<I', cls.glb, 12)
        cls.doc = json.loads(cls.glb[20:20+size])
        cls.start = 28 + size

    def test_source_and_draw_budget(self):
        self.assertEqual(self.model['hash'], self.budget['hash'])
        draw = self.budget['glb']
        self.assertEqual(sha256(self.glb).hexdigest(), draw['sha256'])
        self.assertEqual(self.model['chassis']['name'], '哨兵')
        primitives = [p for m in self.doc['meshes'] for p in m['primitives']]
        count = sum(self.doc['accessors'][p['indices']]['count'] for p in primitives)
        self.assertEqual(count, draw['triangles']*3)
        self.assertLessEqual(draw['triangles'], 90000)
        self.assertLessEqual(len(primitives), 12)

    def test_wheel_contact_through_full_revolution(self):
        chassis = self.model['chassis']
        nodes = {n['name']: n for n in self.doc['nodes']}
        theta = np.deg2rad(np.arange(0, 360, 5))
        for i, wheel in enumerate(self.model['wheels']):
            with self.subTest(corner=wheel['corner']):
                node = nodes[f'Wheel{i}']
                hub = np.array(node['translation'])
                np.testing.assert_allclose(hub, chassis['hubs'][i], atol=1e-7)
                self.assertAlmostEqual(hub[2] - wheel['radius_m'], chassis['ground_z_m'])
                prim, = self.doc['meshes'][node['mesh']]['primitives']
                pos = self.doc['accessors'][prim['attributes']['POSITION']]
                view = self.doc['bufferViews'][pos['bufferView']]
                offset = self.start + view.get('byteOffset', 0) + pos.get('byteOffset', 0)
                self.assertEqual((pos['componentType'], pos['type']), (5126, 'VEC3'))
                xyz = np.ndarray((pos['count'], 3), '<f4', self.glb, offset,
                                 strides=(view.get('byteStride', 12), 4))
                roll = np.cross(wheel['spin_axis'], [0., 0., 1.])
                np.testing.assert_allclose(roll, wheel['roll_direction'], atol=1e-7)
                # Height after an axis-angle rotation about a horizontal axle.
                z = np.outer(xyz[:, 2], np.cos(theta)) - np.outer(xyz @ roll, np.sin(theta))
                gap = z.min(axis=0) + hub[2] - chassis['ground_z_m']
                self.assertLess(np.max(np.abs(gap)), .001)

    def test_mass_and_inertia_in_common_frame(self):
        total = self.budget['total']
        chassis = self.model['chassis']
        mass = 0.
        moment = np.zeros(3)
        tensor = np.zeros((3, 3))
        for name, group in self.model['groups'].items():
            m = group['mass_kg']
            self.assertGreater(m, 0)
            center = np.array(group['com_m'])
            if name != 'Frame':
                center += chassis['hubs'][int(name[-1])]
            mass += m
            moment += m * center
            x, y, z, a, b, c = group['inertia_kg_m2']
            local = np.array([[x, a, b], [a, y, c], [b, c, z]])
            self.assertGreater(np.linalg.eigvalsh(local).min(), 0)
            delta = center - chassis['com_m']
            tensor += local + m * ((delta @ delta) * np.eye(3) - np.outer(delta, delta))
        self.assertAlmostEqual(mass, chassis['mass_kg'])
        self.assertAlmostEqual(mass, total['mass_kg'])
        np.testing.assert_allclose(moment/mass, chassis['com_m'], atol=1e-8)
        np.testing.assert_allclose(tensor[[0, 1, 2, 0, 0, 1], [0, 1, 2, 1, 2, 2]],
                                   total['inertia_kg_m2'], atol=1e-8)

    def test_envelope_covers_boxes_and_steering_sweep(self):
        radius = self.model['envelope']['conservative']['radius_m']
        self.assertGreaterEqual(radius, self.model['envelope']['whole']['radius_m'])
        for box in self.model['boxes']:
            far = np.abs(box['pos'][:2]) + box['size'][:2]
            self.assertLessEqual(np.linalg.norm(far), radius + 1e-8)
        for wheel in self.model['wheels']:
            if 'steering_pivot_xy_m' in wheel:
                pivot = np.array(wheel['steering_pivot_xy_m'])
                bound = (np.linalg.norm(pivot) + np.linalg.norm(wheel['hub_m'][:2] - pivot)
                         + np.hypot(wheel['radius_m'], wheel['swept_half_width_m']))
                self.assertLessEqual(bound, radius)
