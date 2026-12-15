"""Deterministic headless tests of the unarmed sample, in field metres."""
from dataclasses import replace
import json
import math
import unittest
from unittest.mock import patch

import mujoco as mj
import numpy as np

from arena import terrain
from arena.lidar import Scanner
from arena.navigation import Navigator
from arena.nav_adapter import NavigationSensors
from arena.nav_packet import SensorPacket
from arena.nav_motion import Motion
from arena.cart import SAMPLE_CHASSIS, drive_target, load_profile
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
        np.testing.assert_allclose(s.scan_local(0), [[1.73, 0, 0]])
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
        np.testing.assert_allclose(s.scan_local(0)[r['ray_index'].index(4)], [0., .645, 0.], atol=1e-8)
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

    def test_one_fixed_forward_odin_at_sensor_cadence(self):
        world = World('ul3')
        with patch('arena.nav_adapter.Scanner', wraps=Scanner) as make:
            sensors = NavigationSensors(world)
            make.assert_called_once_with(world, 'odin1', live=True, native=True, noise=False)
        nav = Navigator()
        nav.enable('hold')
        s = sensors.scanner
        self.assertTrue(s.live)
        self.assertEqual((s.profile['id'], s.width, s.height), ('odin1', 240, 180))
        self.assertEqual([s.profile[k] for k in ('hz', 'min_m', 'max_m')], [15, .2, 30])
        np.testing.assert_allclose(s.offset, [.185, 0, .24])
        np.testing.assert_allclose(s.mount_q, [1., 0., 0., 0.])
        x, y, z = s.directions.T
        np.testing.assert_allclose(np.degrees(np.arctan2(y, x)).reshape(180, 240)[0],
                                   np.arange(59.75, -60, -.5))
        np.testing.assert_allclose(np.degrees(np.arcsin(z)).reshape(180, 240)[:, 0],
                                   np.arange(44.75, -45, -.5))
        ticks = []
        with patch.object(Scanner, 'scan', side_effect=AssertionError('global scan')), \
                patch.object(s, 'scan_local', wraps=s.scan_local) as local:
            for _ in range(101):
                sample = sensors.read(world)
                if sample.xyz is not None:
                    ticks.append(world.tick)
                    self.assertTrue(np.all(sample.xyz[:, 0] > 0))
                command = nav.control(sample)
                self.assertGreater(nav.returns, 0)
                world.step([command] + [STOP]*5)
            self.assertEqual(local.call_count, 4)
        self.assertEqual(ticks, [0, 34, 67, 100])

    def test_actual_low_overhead_and_elevation_on_both_sides(self):
        for sign in (1, -1):
            class Approach:
                build = staticmethod(terrain.build)

                @staticmethod
                def spawns(field):
                    cars = terrain.spawns(field)
                    cars[0] = (-4.1*sign, 3.46*sign, .003, 0 if sign == 1 else math.pi)
                    return cars

            w = World('ul3', terrain=Approach)
            nav = Navigator()
            grid = nav.grid
            entrance = (-3.8*sign, 3.46*sign)
            self.assertTrue(grid.free(entrance))
            nav.control(NavigationSensors(w).read(w))
            self.assertFalse(grid.free(entrance))
            self.assertTrue(.13 < grid.floor < .17)
            # Actual ceiling returns with lower rays continuing under them.
            area = [grid.cell((x*sign, y*sign)) for x in (-2.7, -2.6, -2.5)
                    for y in np.arange(3.2, 3.8, .1)]
            self.assertGreater(sum(grid.overhead[c] for c in area), 4)
            self.assertTrue(any(.23 < grid.height[c] < .29 for c in area))
            self.assertFalse(grid.free((-3.5*sign, 2.98*sign)))

    def test_replacement_geometry_is_discovered_only_by_returns(self):
        class Replacement:
            spawns = staticmethod(terrain.spawns)

            @staticmethod
            def build(field, bodies, **options):
                bodies = bodies.replace('size=".27 .155 .055"', 'size=".32 .18 .055"', 1)
                bodies += ('<body pos="-4.75 0 .18"><geom type="box" '
                           'name="cad_block" size=".2 .18 .18"/></body>')
                return terrain.build(field, bodies, **options)

        calibration = replace(SAMPLE_CHASSIS, footprint_radius_m=.38)
        with patch('arena.cart.SAMPLE_CHASSIS', calibration):
            world = World('ul3', terrain=Replacement)
        self.assertEqual(ray(world).scan(0, organized=True)['range_mm'], [2540])
        nav = Navigator()
        self.assertTrue(nav.grid.free((-4.75, 0.)))
        nav.control(NavigationSensors(world).read(world))
        self.assertEqual(nav.grid.radius, .38)
        self.assertFalse(nav.grid.free((-4.75, 0.)))
        self.assertTrue(nav.grid.plan(nav.pose.xy, (0., 0.)))


def sample(xyz, t=0.):
    return SensorPacket(t, (0.,)*4, 0., (0., 0., .24), np.asarray(xyz).reshape(-1, 3),
                        (0., 0., 0.) if t == 0 else None, 'match', 300.-t, None, (), (600, 600), SAMPLE_CHASSIS)


class MappingAndControl(unittest.TestCase):
    def test_calibration_across_adapter_odometry_grid_and_normalized_controls(self):
        profile = replace(load_profile(), max_linear_mps=.45, max_angular_radps=.6)
        geometry = replace(SAMPLE_CHASSIS, body_height_m=.20, footprint_radius_m=.41,
                           wheel_radius_m=.09, forward_gain=1.1, left_gain=.85)
        with patch('arena.world.load_profile', return_value=profile), patch('arena.cart.SAMPLE_CHASSIS', geometry):
            world = World('ul3')
        cal = NavigationSensors(world).read(world).calibration
        self.assertEqual(cal, replace(geometry, max_linear_mps=.45, max_angular_radps=.6))
        packet = replace(sample([[1., 0., -.33]]), calibration=cal)
        nav = Navigator()
        nav.control(packet)
        self.assertAlmostEqual(nav.grid.floor, .20)
        self.assertAlmostEqual(nav.grid.height[nav.grid.cell((1., 0.))], .11)
        self.assertFalse(nav.grid.free((1.5, 0.)))
        self.assertTrue(nav.grid.free((1.6, 0.)))
        nav.control(replace(packet, t=.1, placement=None, xyz=None, wheel_rates=(0., 2., 2., 0.)))
        np.testing.assert_allclose(nav.pose.xy, np.array([1.1, .85])*.09*.1*math.sqrt(2))
        with self.assertRaises(ValueError):
            nav.control(sample([], .2))

        nav = Navigator()
        nav.control(replace(sample([[.4, 0., -.44]]), calibration=cal, placement=(-1., 0., 0.)))
        nav.enable('center')
        nav.sweep = []
        command = nav.control(replace(sample([], .01), calibration=cal, xyz=None))
        self.assertAlmostEqual(drive_target(*command[:4], profile)[0], .45)
        self.assertAlmostEqual(drive_target(0., 0., nav._turn(.1), True, profile)[2], .26)
        self.assertAlmostEqual(drive_target(0., 0., nav._turn(1.), True, profile)[2], .6)
        for bad in (float('nan'), 0., -1., True, '0.1', [1., 2.]):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                replace(cal, wheel_radius_m=bad)
        with self.assertRaises(TypeError):
            replace(cal, route=[1, 2])

    def test_zone_estimate_uses_public_square_independent_of_referee(self):
        for x, y, inside, near in ((0., .1, True, True), (1.49, -1.49, True, False),
                                    (-1.51, 0., False, False), (0., 1.51, False, False)):
            nav = Navigator()
            nav.control(replace(sample([]), placement=(x, y, 0.),
                                active=() if inside else ('red',), owner='blue' if inside else 'red'))
            self.assertIs(nav.status()['inCenterZone'], inside)
            self.assertIs(nav.status()['atCenter'], near)

    def test_short_occlusion_predicts_crossing_then_track_expires(self):
        nav = Navigator()
        cloud = np.array([(x, y, -.24) for x in np.linspace(.8, 1.1, 8)
                          for y in np.linspace(-.95, -.75, 6)])
        for i in range(7):
            nav.control(sample(cloud + [0., .4*i/15, 0.], i/15))
        motion = nav.grid.motion
        track, = motion.tracks
        self.assertAlmostEqual(track.velocity[1], .4, delta=.03)
        self.assertLess(abs(track.velocity[0]), .01)
        for i in range(7, 14):
            nav.control(sample([[1., 0., -.39]], i/15))
        self.assertIs(motion.tracks[0], track)
        crossing = motion.crossing(.9, nav.pose.xy, 0., .68, nav.grid.radius)
        np.testing.assert_allclose(crossing, [.95, -.49], atol=.03)
        self.assertIsNone(motion.crossing(.9, nav.pose.xy, math.pi, .68, nav.grid.radius))
        for i in range(14, 26):
            nav.control(sample([[1., 0., -.39]], i/15))
        self.assertFalse(motion.tracks)

    def test_braking_endpoint_can_be_unsafe_while_current_position_is_clear(self):
        cloud = np.array([(x, y, -.24) for x in np.linspace(.67, .97, 8)
                          for y in np.linspace(-.95, -.75, 6)])
        for vy in (.4, 0., -.4):
            with self.subTest(vy=vy):
                nav = Navigator()
                for i in range(7):
                    nav.control(sample(cloud + [0., vy*i/15, 0.], i/15))
                motion = nav.grid.motion
                self.assertEqual(len(motion.tracks), 1)
                self.assertFalse(motion.unsafe_stop(.4, (0., 0.), 0., 0., .33))
                self.assertEqual(motion.unsafe_stop(.4, (0., 0.), 0., .62, .33), vy > 0.)
                self.assertEqual(motion.unsafe_stop(.4, (.3, 0.), 0., 0., .33), vy > 0.)
                self.assertFalse(motion.unsafe_stop(.9, (.3, 0.), 0., 0., .33))

    def test_passing_segment_requires_observed_clear_interior(self):
        grid = Navigator().grid
        start, end = (0., 0.), (1.2, 0.)
        grid.seen[:] = True
        self.assertTrue(grid.segment(start, end, observed=True))
        middle = grid.cell((.6, 0.))
        grid.seen[middle] = False
        self.assertTrue(grid.segment(start, end))
        self.assertFalse(grid.segment(start, end, observed=True))
        grid.seen[middle] = True
        grid.cost[middle] = 2.2
        self.assertFalse(grid.segment(start, end, observed=True))

    def test_edge_fragments_keep_measured_velocity_and_static_check_expires(self):
        # Sweep either edge of a 120-degree view over the same compact
        # rectangle. The sliver alone is too small to seed a new object.
        for side in (-1, 1):
            for speed in (0., .30):
                with self.subTest(side=side, speed=speed):
                    motion = Motion()
                    turning = Motion()
                    x, y = np.mgrid[0:1:19j, 0:1:25j]
                    for i in range(32):
                        t = i/15
                        front = 1.10 - speed*t
                        points = np.column_stack((front-.36*x.ravel(), side*(.76+.48*y.ravel())))
                        # Move the field edge inward, then leave only 10 cm
                        # of the front corner visible for more than 10 scans.
                        edge = math.atan2(.76+max(.10, .66-.08*max(0, i-13)), front)
                        yaw = side*(edge-math.pi/3)
                        if i < 5:
                            yaw = side*.40
                        angles = np.arctan2(points[:, 1], points[:, 0])-yaw
                        mask = np.abs(angles) <= math.pi/3 + 1e-9
                        args = t, points[mask], angles[mask], -math.pi/3, math.pi/3, yaw, .64
                        motion.observe(*args)
                        if not speed:
                            # The same loss during a turn with negligible
                            # travel should not provoke an extra look.
                            ego_speed = min(.64, .04+.2*max(0, i-16))
                            turning.observe(*args[:-1], ego_speed)
                            self.assertIsNone(turning.crossing(t, (0., 0.), 0., .68, .33, ego_speed))
                        if i == 0:
                            track, = motion.tracks
                        self.assertEqual(motion.tracks, [track])
                        self.assertEqual(track.samples[-1][0], t)
                        target = motion.crossing(t, (0., 0.), 0., .68, .33, .64)
                        if i == 21:
                            self.assertTrue(track.clipped)
                            self.assertIsNotNone(target)
                            fresh = Motion()
                            fresh.observe(*args)
                            self.assertFalse(fresh.tracks)
                    np.testing.assert_allclose(track.predict(t), [front-.18, side], atol=.02)
                    np.testing.assert_allclose(track.velocity, [-speed, 0.], atol=.04)
                    if not speed:
                        self.assertEqual(track.moving, -math.inf)
                        self.assertLess(track.look_until, t)
                        self.assertIsNone(target)

    def test_inflation_is_not_permission_to_reverse_or_spin(self):
        nav = Navigator()
        nav.enable()
        # Front wall blocks rotation. No recently observed rear path.
        self.assertEqual(nav.control(sample([[.3, 0., -.24]])), STOP)
        nav.trail = [(0., (-.3, 0.)), (.05, (0., 0.))]
        self.assertTrue(nav.grid.retreat_clear((0., 0.), (-.3, 0.)))
        self.assertFalse(nav.grid.retreat_clear((0., 0.), (.9, 0.)))
        # A newly occupied destination invalidates that rear path.
        self.assertEqual(nav.control(sample([[.3, 0., -.24], [-.6, 0., -.24]], .07)), STOP)
        self.assertIsNone(nav.backoff)

    def test_slab_curb_drop_overhead_and_ground(self):
        for height, blocked in ((.01, False), (.045, False), (.06, True), (-.08, True),
                                (.16, True), (.24, True), (.63, True), (.8, False)):
            nav = Navigator()
            nav.control(sample([[1., 0., height-.39]]))
            self.assertEqual(nav.grid.free((1., 0.)), not blocked, height)
            if blocked:
                self.assertFalse(nav.grid.free((1.4, 0.)))
                self.assertAlmostEqual(nav.grid.height[nav.grid.cell((1., 0.))], height)

    def test_free_ray_clearing_decay_inflation_unknown_and_replan(self):
        nav = Navigator()
        g = nav.grid
        point = (1., 0.)
        goal = (2., 0.)
        straight = g.plan((0., 0.), goal)
        self.assertIn(point, straight)
        hit = [[1., 0., -.25]]
        nav.control(sample(hit))
        self.assertFalse(g.free(point))
        self.assertFalse(g.segment((0., 0.), goal))
        detour = g.plan((0., 0.), goal)
        self.assertTrue(detour and point not in detour)
        self.assertEqual(detour, g.plan((0., 0.), goal))
        self.assertTrue(all(g.segment(a, b) for a, b in zip(detour, detour[1:])))
        self.assertFalse(g.plan((0., 0.), point))
        self.assertFalse(g.plan(point, goal))
        # Ray ending on the floor beyond the former obstacle clears its column.
        nav.control(sample([[1.7, 0., -.39]], .07))
        self.assertTrue(g.free(point))
        self.assertLess(g.cost[g.cell(point)], g.cost[g.cell((0., 2.))])
        nav.control(sample(hit, .14))
        self.assertFalse(g.free(point))
        nav.control(sample([[0., 1., -.39]], 2.))
        self.assertTrue(g.free(point))

    def test_scan_matching_reduces_real_prediction_bias(self):
        w = World('ul3')
        frame = NavigationSensors(w).read(w)
        nav = Navigator()
        nav.control(frame)
        # Inject a spurious encoder increment with no actual displacement.
        biased = replace(frame, t=.05, placement=None, xyz=None, wheel_rates=(7.,)*4)
        nav.control(biased)
        before = math.dist(nav.pose.xy, frame.placement[:2])
        self.assertGreater(before, .03)
        for i in range(5):
            nav.control(replace(frame, placement=None, t=.07*(i+1)))
        self.assertGreater(nav.pose.matches, 0)
        self.assertLess(math.dist(nav.pose.xy, frame.placement[:2]), before*.3)

    def test_shortcut_advances_past_bypassed_corner(self):
        nav = Navigator()
        nav.control(sample([[1., 0., -.39]]))
        nav.enable('supply')
        nav.home = (1., 0.)
        nav.sweep = []
        nav.next_plan = 1.
        nav.path = [(-.4, .3), (-.3, .3), (-.2, .3), (-.1, .3), (0., .2),
                    (0., .1), (.2, 0.), (.4, 0.), (1., 0.)]
        command = nav.control(sample([[1., 0., -.39]], .07))
        self.assertEqual(nav.path[0], (.2, 0.))
        self.assertGreater(command[0], 0)

    def test_loss_brakes_recovery_sweeps_and_uses_recent_trail(self):
        nav = Navigator()
        nav.enable()
        self.assertEqual(nav.control(sample([])), STOP)
        self.assertEqual(nav.state, 'no_scan')
        self.assertNotEqual(nav.control(sample([[1., 0., -.39]], .07)), STOP)
        self.assertEqual(nav.control(replace(sample([], .3), xyz=None)), STOP)
        self.assertEqual(nav.state, 'no_scan')
        nav.sweep = []
        nav.home = (-2., 0.)
        nav.trail = [(.1, (-.3, 0.)), (.2, (0., 0.))]
        nav.enable('supply')
        nav.sweep = []
        command = nav.control(sample([[.40, 0., -.24]], .37))
        self.assertLess(command[0], 0.)
        nav.trail.clear()
        nav.backoff = None
        command = nav.control(sample([[.40, 0., -.24]], 1.2))
        self.assertEqual(nav.fsm, 'recovery')
        self.assertEqual(command[:2], (0., 0.))
        self.assertNotEqual(command[2], 0.)

    def test_default_decision_respects_public_signals_and_overrides(self):
        nav = Navigator()
        nav.enable()
        p = sample([[1., 0., -.39]])
        nav.control(p)
        self.assertEqual(nav.fsm, 'explore')
        nav.sweep = []
        nav.control(replace(p, placement=None, t=.07))
        self.assertEqual(nav.fsm, 'contest')
        secure = replace(p, placement=None, t=1., owner='red', active=('red',))
        nav.control(secure)
        nav.control(replace(secure, t=4.1))
        self.assertEqual(nav.fsm, 'patrol')
        self.assertEqual(nav.state, 'driving')
        for reason in (dict(active=('red', 'blue')), dict(owner='blue'),
                       dict(remaining=10.), dict(scores=(20, 100))):
            nav.secured = 0.
            nav.control(replace(secure, t=5., **reason))
            self.assertEqual(nav.fsm, 'contest')
        nav.home = (-2., 0.)
        nav.control(sample([[.4, 0., -.25]], 5.1))
        nav._recover(5.2)
        nav._recover(12.)
        self.assertTrue(nav.returning)
        nav.control(replace(secure, t=12.1, phase='free', remaining=None, scores=None))
        self.assertEqual(nav.goal, nav.home)
        for phase in ('paused', 'ended'):
            nav.enable()
            self.assertEqual(nav.control(replace(secure, phase=phase)), STOP)
            self.assertEqual(nav.fsm, 'stopped')
