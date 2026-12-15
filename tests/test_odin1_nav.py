"""Deterministic headless tests of the unarmed sample, in field metres."""
import json
import math
import unittest
from unittest.mock import patch

import mujoco as mj
import numpy as np

from arena import terrain
from arena.lidar import Scanner
from arena.navigation import Navigator
from arena.nav_grid import GroundMap
from arena.world import World, STOP


def place(world, seat, x, y):
    a = world.carts[seat].qpos_adr
    world.data.qpos[a:a+2] = x, y
    mj.mj_forward(world.model, world.data)


def ray(world, **overrides):
    options = dict(live=True, noise=False, width=1, height=1, mount_m=(0, 0, 0), min_m=.01)
    return Scanner(world, **(options | overrides))


class LiveLidar(unittest.TestCase):
    def test_first_return_and_subtree_exclusion(self):
        world = World('ul3')
        place(world, 1, -4.75, .72)
        qpos = world.data.qpos.copy()
        groups = world.model.geom_group.copy()
        s = ray(world)
        sample = s.scan(0, organized=True)
        self.assertEqual(json.loads(json.dumps(sample, allow_nan=False)), sample)
        self.assertEqual(sample, s.scan(0, organized=True))
        mapping = s.scan(0, for_mapping=True)
        for field in ('ray_index', 'world_xyz'):
            np.testing.assert_array_equal(mapping[field], sample[field])
        self.assertEqual(sample['range_mm'], [1730])
        self.assertEqual(sample['ray_index'], [0])
        np.testing.assert_allclose(sample['range_m'], [1.73])
        np.testing.assert_allclose(sample['world_xyz'], [[-4.75, .99, qpos[2]]])
        for limits in (dict(min_m=1.75), dict(max_m=1.70)):
            clipped = ray(world, **limits).scan(0, organized=True)
            self.assertEqual((clipped['range_mm'], clipped['world_xyz']), ([0], []))
        # A beam through the centre of a wheel must reach the floor behind it.
        down = ray(world, ray_table=[[[.195, .165, -.09]]]).scan(0)
        self.assertAlmostEqual(down['world_xyz'][0][2], .003)
        self.assertGreater(down['range_m'][0], .4)
        static = ray(world, live=False).scan(0, organized=True)
        self.assertEqual(static['range_mm'], [6720])
        self.assertNotIn('world_xyz', static)
        np.testing.assert_array_equal(world.data.qpos, qpos)
        np.testing.assert_array_equal(world.model.geom_group, groups)
        place(world, 1, -5.55, .72)
        self.assertEqual(s.scan(0, organized=True)['range_mm'], [6720])

    def test_configuration_and_validation(self):
        world = World('ul3')
        s = ray(world, hfov=90, vfov=30, bottom_deg=-15, width=3, height=3,
                mount_m=(.20, 0, .02), rpy_deg=(0, 0, 90))
        r = s.scan(0, organized=True)
        self.assertEqual((r['rays'], r['width'], r['height']), (9, 3, 3))
        np.testing.assert_allclose(r['origin'], [-4.75, 2.52, world.data.qpos[2] + .02])
        self.assertEqual(r['range_mm'][4], 645)  # Adjacent shell occludes the platform.
        place(world, 2, -4.75, -2.)
        self.assertEqual(s.scan(0, organized=True)['range_mm'][4], 1250)
        for settings in (dict(width=0), dict(height=True), dict(width=512, height=512),
                         dict(min_m=5., max_m=2.), dict(hfov=361), dict(vfov=180),
                         dict(hfov=math.nan), dict(bottom_deg=-91), dict(native=True),
                         dict(accelerated=True)):
            with self.subTest(settings), self.assertRaises(ValueError):
                ray(world, **settings)
        with self.assertRaises(ValueError):
            Scanner('ul3', live=True)
        with self.assertRaises(ValueError):
            s.scan_pose(0, 0., [0, 0, 0], [1, 0, 0, 0])

    def test_observation_clearing_and_expiry(self):
        world = World('ul3')
        grid = GroundMap(world, .33)
        s = ray(world)
        place(world, 1, -4.75, .72)
        hit = (-4.75, .99)
        blocked = s.scan(0)
        self.assertTrue(grid.free(hit))
        grid.update([blocked], 0.)
        self.assertFalse(grid.free(hit))
        self.assertFalse(grid.free((-4.75, 1.35)))
        place(world, 1, -5.55, .72)
        grid.update([s.scan(0)], .1)
        self.assertTrue(grid.free(hit))
        grid.update([blocked], .2)
        grid.update([], 1.)
        self.assertTrue(grid.free(hit))
        self.assertFalse(grid.free((-2.5, 3.5)))


class GroundNavigation(unittest.TestCase):
    def test_one_fixed_forward_odin_at_sensor_cadence(self):
        world = World('ul3')
        with patch('arena.navigation.Scanner', wraps=Scanner) as make:
            nav = Navigator(world, 'hold')
            self.assertEqual(make.call_count, 1)
        s = nav.scanner
        self.assertTrue(s.live)
        self.assertEqual((s.profile['id'], s.width, s.height), ('odin1', 240, 180))
        np.testing.assert_allclose(s.offset, [.185, 0, .24])
        np.testing.assert_allclose(s.mount_q, [1., 0., 0., 0.])
        x, y, z = s.directions.T
        np.testing.assert_allclose(np.degrees(np.arctan2(y, x)).reshape(180, 240)[0],
                                   np.arange(59.75, -60, -.5))
        np.testing.assert_allclose(np.degrees(np.arcsin(z)).reshape(180, 240)[:, 0],
                                   np.arange(44.75, -45, -.5))
        calls = []
        scan = Scanner.scan

        def record(sensor, seat, **options):
            self.assertIs(sensor, s)
            self.assertEqual(seat, 0)
            sample = scan(sensor, seat, **options)
            calls.append((world.tick, sample['frame'], sample['count']))
            if world.tick == 0:
                np.testing.assert_allclose(sample['origin'], [-4.75, 2.535, world.data.qpos[2]+.24])
                self.assertTrue(np.all(sample['world_xyz'][:, 1] < sample['origin'][1]))
            return sample

        with patch.object(Scanner, 'scan', record):
            for _ in range(101):
                command = nav.control()
                self.assertEqual(nav.returns, calls[-1][2])
                world.step([command] + [STOP]*5)
        self.assertEqual([(tick, frame) for tick, frame, _ in calls],
                         [(0, 0), (34, 1), (67, 2), (100, 3)])

    def test_shortcut_advances_past_bypassed_corner(self):
        world = World('ul3')
        place(world, 0, -5.399, .501)
        nav = Navigator(world, 'hold')
        # The sixth point has been reached without passing within 15 cm of
        # the first. A stale prefix used to keep this entire window frozen.
        prefix = [(-5.1, 1.), (-5.2, .9), (-5.3, .8), (-5.4, .7), (-5.4, .6)]
        tail = nav.grid.plan((-5.4, .5), nav.goal)
        self.assertTrue(tail)
        nav.path = prefix + tail
        command = nav.control()
        self.assertLess(len(nav.path), len(tail))
        self.assertGreater(math.hypot(*command[:2]), .5)

    def test_hold_after_temporary_obstacle_clears(self):
        world = World('ul3')
        nav = Navigator(world, 'hold')
        other = world.carts[4].qpos_adr
        roots = world.model.body_rootid[world.model.geom_bodyid]
        closest = math.inf
        for step in range(22500):
            if step == 1800:
                place(world, 4, -4.7, -.1)
            elif step == 4100:
                place(world, 4, 5.55, -2.72)
            world.step([nav.control()] + [STOP]*5)
            p = world.data.qpos
            self.assertTrue(nav.grid.free(p[:2], static=True))
            closest = min(closest, math.dist(p[:2], p[other:other+2]))
            for a, b in roots[world.data.contact.geom]:
                if a and b:
                    self.assertNotIn(nav.car.body_id, (a, b))
            if nav.state == 'holding':
                break
        self.assertGreater(step, 4100)
        self.assertGreater(closest, .68)
        self.assertLess(closest, 1.2)
        self.assertEqual((nav.state, nav.arrivals), ('holding', 1))
        self.assertLess(math.dist(p[:2], (0., 0.)), .1)

    def test_exclusions_in_plan_and_each_step(self):
        world = World('ul3')
        nav = Navigator(world, 'hold')
        grid = nav.grid
        path = grid.plan(grid.supply, grid.center)
        self.assertTrue(path)
        self.assertEqual(path, grid.plan(grid.supply, grid.center))
        self.assertTrue(all(grid.segment(a, b) for a, b in zip(path, path[1:])))
        self.assertLess(min(y for x, y in path if -3.5 < x < -1.5), -1.4)
        self.assertGreater(grid.cost[grid.cell((-4.1, .2))], grid.cost[grid.cell((-4.7, .2))])
        self.assertNotEqual(nav.control(), STOP)
        for sign in (1, -1):
            for x, y in ((-2.5, .8), (-2.5, 3.46), (-3.45, 3.1), (-1.55, 3.8),
                         (-3.8, 3.55), (-1.2, .5), (-6., 1.5)):
                point = (sign*x, sign*y)
                self.assertFalse(grid.free(point))
                self.assertFalse(grid.plan(grid.supply, point))
                self.assertFalse(grid.plan(point, grid.center))
                place(world, 0, *point)
                self.assertEqual(nav.control(), STOP)
                self.assertEqual(nav.state, 'unsafe')

    def test_runtime_braking_no_vertical_motion_or_stale_drive(self):
        world = World('ul3')
        nav = Navigator(world, 'patrol')
        self.assertNotEqual(nav.control(), STOP)
        # Still outside the inflated region, moving into the low entrance.
        place(world, 0, -4.01, 3.45)
        world.data.qvel[0] = .42
        self.assertTrue(nav.grid.free(world.data.qpos[:2], static=True))
        self.assertEqual(nav.control(), STOP)
        for _ in range(180):
            world.step([nav.control()] + [STOP]*5)
            self.assertLess(world.data.qpos[0] + nav.grid.radius, -3.5)
        world.data.qpos[2] = .35
        self.assertEqual(nav.control(), STOP)
        world.reset()
        self.assertEqual(nav.control(), STOP)
        self.assertEqual(nav.state, 'stopped')

    def test_stop_between_scans_and_when_all_beams_are_clipped(self):
        world = World('ul3')
        nav = Navigator(world, 'patrol')
        self.assertNotEqual(nav.control(), STOP)
        # Face the western mouth of the blue passage at x = 1.5, with a
        # stale forward command but no velocity from the displacement.
        world.data.qpos[3:7] = [1., 0., 0., 0.]
        place(world, 0, .98, -3.46)
        self.assertTrue(nav.grid.free(world.data.qpos, static=True))
        self.assertEqual(nav.control(), STOP)
        self.assertEqual(nav.state, 'unsafe')
        world.reset()
        nav = Navigator(world, 'patrol')
        self.assertNotEqual(nav.control(), STOP)
        place(world, 1, -4.75, 2.05)
        self.assertEqual(nav.control(), STOP)
        self.assertEqual(nav.state, 'blocked')
        nav = Navigator(world, 'patrol')
        nav.scanner = ray(world, max_m=.05)
        self.assertEqual(nav.control(), STOP)
        self.assertEqual(nav.state, 'no_scan')

    def test_patrol_detour_after_path_is_planned(self):
        world = World('ul3', free=True)
        nav = Navigator(world, 'patrol')
        self.assertNotEqual(nav.control(), STOP)
        place(world, 2, -4.75, 1.35)
        a = world.carts[2].qpos_adr
        clearance = math.inf
        for _ in range(9000):
            world.step([nav.control()] + [STOP]*5)
            p = world.data.qpos
            clearance = min(clearance, math.dist(p[:2], p[a:a+2]))
            self.assertTrue(nav.grid.free(p[:2], static=True))
            if nav.arrivals == 2:
                break
        self.assertEqual(nav.arrivals, 2)
        self.assertGreater(clearance, .68)
        self.assertLess(math.dist(p[:2], (-4.75, -2.2)), .1)
        np.testing.assert_allclose(p[a:a+2], [-4.75, 1.35], atol=.01)

    def test_center_hold_and_supply_with_cad_relief(self):
        world = World('ul3', relief=True, free=True)
        for mode in ('hold', 'supply'):
            nav = Navigator(world, mode)
            for _ in range(14500):
                command = nav.control()
                self.assertEqual(command[2:4], (0., False))
                world.step([command] + [STOP]*5)
                self.assertTrue(nav.grid.free(world.data.qpos[:2], static=True))
                self.assertLess(world.data.qpos[2], .19)
                if nav.state == 'holding':
                    break
            self.assertEqual(nav.state, 'holding')
            for _ in range(300):
                world.step([nav.control()] + [STOP]*5)
            self.assertEqual(nav.arrivals, 1)
            self.assertLess(math.dist(world.data.qpos[:2], nav.goal), .1)
            self.assertLess(math.hypot(*world.data.qvel[:2]), .01)

    def test_swapped_contact_geometry_without_navigation_edits(self):
        class Replacement:
            spawns = staticmethod(terrain.spawns)

            @staticmethod
            def build(field, bodies):
                bodies = bodies.replace('size=".27 .155 .055"', 'size=".32 .18 .055"', 1)
                bodies += ('<body pos="-4.75 0 .18"><geom type="box" '
                           'name="cad_block" size=".2 .18 .18"/></body>')
                return terrain.build(field, bodies)

        world = World('ul3', terrain=Replacement)
        nav = Navigator(world, 'hold')
        grid = nav.grid
        self.assertGreater(grid.radius, .36)
        self.assertFalse(grid.free((-4.75, 0)))
        self.assertTrue(grid.plan(grid.supply, grid.center))
        self.assertEqual(ray(world).scan(0, organized=True)['range_mm'], [2540])
        self.assertFalse(grid.free((-2.5, 3.5)))
