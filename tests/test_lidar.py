"""Static-scene ranging checks, headless, including analytic wall distances."""
import json
import math
import unittest

import numpy as np

from arena.lidar import Scanner, profiles
from arena.world import World
from tools.scene import PROJECT, REVISION


Q = [1, 0, 0, 0]
POS = [1.315, 1.5, .10]


def centre_mm(result):
    w, h = result['width'], result['height']
    return result['range_mm'][w*(h//2) + w//2]


class LidarTest(unittest.TestCase):
    def test_packs_and_angular_coverage(self):
        packs = profiles()
        self.assertEqual([p['id'] for p in packs], ['odin1', 'odin1-lite', 'mid360'])
        for p in packs:
            with self.subTest(name=p['name']):
                s = Scanner('ul3', p['id'])
                x, y, z = s.directions.T
                np.testing.assert_allclose(np.linalg.norm(s.directions, axis=1), 1.)
                az, el = np.degrees(np.arctan2(y, x)), np.degrees(np.arcsin(z))
                self.assertAlmostEqual(az.max(), p['hfov']*(1-1/p['width'])/2)
                self.assertAlmostEqual(el.min(), p['bottom_deg'] + p['vfov']/p['height']/2)
                self.assertAlmostEqual(el.max(), p['bottom_deg'] + p['vfov']*(1-.5/p['height']))
                report = s.scan_pose(1, 0., [0, 0, .15], Q)
                self.assertGreater(report['count'], 0)
                self.assertEqual(report['rays'], p['rays'])
                self.assertEqual(len(report['xyz']), 3*report['count'])
                radii = np.linalg.norm(np.reshape(report['xyz'], (-1, 3)), axis=1)
                self.assertTrue(np.all(radii > p['min_m'] - 1e-5))
                self.assertTrue(np.all(radii < p['max_m'] + 1e-5))
                self.assertEqual(json.loads(json.dumps(report, allow_nan=False)), report)

    def test_room_snapshot_and_repeatability(self):
        world = World('ul3')
        scanner = Scanner(world)
        pose = world.data.qpos.copy()
        report = scanner.scan(0, organized=True)
        self.assertEqual(report['frame'], 0)
        self.assertEqual(report, scanner.scan(0, organized=True))
        self.assertEqual(np.count_nonzero(report['range_mm']), report['count'])
        np.testing.assert_array_equal(pose, world.data.qpos)
        a = world.carts[0].qpos_adr
        isolated = Scanner('ul3')
        self.assertEqual(report, isolated.scan_pose(0, 0., pose[a:a+3], pose[a+3:a+7],
                                                   organized=True))
        frame = world.frame()
        car = frame['cars'][0]
        later = isolated.scan_pose(0, frame['t']+.2, car['p'], car['q'])
        self.assertEqual(later['frame'], 3)
        self.assertNotEqual(later['xyz'], report['xyz'])

    def test_wall_range_and_near_clip(self):
        scanner = Scanner('ul1', noise=False)
        report = scanner.scan_pose(0, 0., POS, Q, organized=True)
        np.testing.assert_allclose(report['origin'], [1.5, 1.5, .34], atol=1e-9)
        # The central cell is at (-1.5°, -1.5°), facing the x=2.5 m wall.
        self.assertEqual(centre_mm(report), round(1000/math.cos(math.radians(1.5))**2))
        near = scanner.scan_pose(0, .2, [2.165, 1.5, .10], Q, organized=True)
        self.assertEqual(centre_mm(near), 0)  # 0.15 m, below Odin1's near limit.
        above = scanner.scan_pose(0, .2, [1.315, 1.5, 1.], Q, organized=True)
        self.assertEqual(centre_mm(above), 0)  # Above the wall.

    def test_cart_and_mount_rotation(self):
        root_half = math.sqrt(.5)
        yaw = [root_half, 0, 0, root_half]
        s = Scanner('ul1', noise=False, rpy_deg=[0, 0, -90])
        report = s.scan_pose(0, .2, [1.5, 1.315, .10], yaw, organized=True)
        np.testing.assert_allclose(report['origin'], [1.5, 1.5, .34], atol=1e-9)
        np.testing.assert_allclose(report['q'], Q, atol=1e-9)
        self.assertEqual(centre_mm(report), centre_mm(
            Scanner('ul1', noise=False).scan_pose(0, .2, POS, Q, organized=True)))

    def test_offline_grid(self):
        for name in ('odin1', 'odin1-lite'):
            result = Scanner('ul1', name, native=True, noise=False).scan_pose(
                0, 0, POS, Q, organized=True)
            self.assertEqual((result['width'], result['height']), (240, 180))
            self.assertEqual(len(result['range_mm']), 43200)
            self.assertEqual(centre_mm(result), 1000)

    def test_local_calibration_grid(self):
        # All pixels point straight ahead, towards the wall 1 m away.
        table = np.zeros((30, 40, 3))
        table[:, :, 0] = 2.
        scanner = Scanner('ul1', noise=False, ray_table=table)
        result = scanner.scan_pose(0, 0., POS, Q, organized=True)
        self.assertEqual(result['range_mm'], [1000]*1200)
        table[0, 0] = 0.
        with self.assertRaises(ValueError):
            Scanner('ul1', ray_table=table)
        with self.assertRaises(ValueError):
            Scanner('ul1', ray_table=table.transpose(1, 0, 2))

    def test_errors(self):
        for name in ('../sample', 'unknown', ''):
            with self.assertRaises(ValueError):
                Scanner('ul1', name)
        with self.assertRaises(ValueError):
            Scanner('ul3', 'mid360', native=True)
        s = Scanner('ul1')
        for args in ((2, 0., POS, Q), (-1, 0., POS, Q), (False, 0., POS, Q),
                     (0, -1., POS, Q), (0, 0., [0, 0, math.nan], Q),
                     (0, 0., POS, [0, 0, 0, 0])):
            with self.assertRaises(ValueError):
                s.scan_pose(*args)

    @unittest.skipUnless((PROJECT/'.cache'/(REVISION+'.zip')).is_file(), 'UC assets missing')
    def test_uc_visual_scene(self):
        s = Scanner('uc')
        self.assertEqual(s.model.ngeom, 131)
        self.assertEqual(s.model.nq, 0)
        report = s.scan_pose(0, 0., [-11.9, -1.85, .11], Q)
        self.assertGreater(report['count'], 100)
        self.assertLess(report['count'], report['rays'])


if __name__ == '__main__':
    unittest.main()
