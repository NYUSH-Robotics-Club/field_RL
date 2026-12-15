"""UL3 Sentry routes through the live room, wheel contacts and native Odin1."""
import json
import math
import tempfile
import unittest

import mujoco as mj
import numpy as np

from arena import sentry
from arena.nav_session import NavigationSlot
from arena.navigation import Navigator, available
from arena.session import Room
from arena.world import PERIOD, STOP, World


@unittest.skipUnless(sentry.INSTALLED, 'No local Sentry assembly')
class SentryNavigation(unittest.TestCase):
    def room(self, relief=False):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        room = Room('ul3', folder.name, profile='sentry')
        room.pending_relief = relief
        room.load()
        self.assertIsInstance(room.navigation, NavigationSlot)
        self.assertEqual(room.world.relief, relief)
        room.command('driver', dict(type='_join'), 0.)
        room.command('driver', dict(type='seat', i=0), 0.)
        return room

    def enable(self, room, mode):
        room.command('driver', dict(type='navigation', seat=0, enabled=True, mode=mode),
                     room.world.tick * PERIOD)
        return room.navigation.driver

    def test_flat_routes(self):
        self.routes(False)

    def test_relief_routes(self):
        self.routes(True)

    def routes(self, relief):
        room = self.room(relief)
        w = room.world
        m, d = w.model, w.data
        radius = w.default['envelope']['conservative']['radius_m']
        # Only tire-to-floor contacts are legal, including the low CAD relief.
        floor = {'track', 'red_pad', 'blue_pad', 'center_pad'}
        treads = {f'cart_{i}_tread{j}' for i in range(6) for j in range(4)}
        names = [m.geom(i).name for i in range(m.ngeom)]
        tire = np.array([name in treads for name in names])
        ground = np.array([name in floor or (name.startswith('relief_') and d.geom_xpos[i, 2] < .025)
                           for i, name in enumerate(names)])
        valid = np.outer(tire, ground) | np.outer(ground, tire)

        # Use field dimensions independently of the planner. Check the entire
        # swept disk against each side's platform and passage at every step.
        def advance():
            now = w.tick * PERIOD
            if w.tick % 50 == 0:
                room.command('driver', dict(type='input'), now)
            room.advance(now, 1)
            self.assertIs(room.navigation.driver, nav)
            self.assertNotIn(nav.state, ('unsafe', 'stopped', 'no_scan'))
            self.assertEqual(nav.move[2:4], (0., False))
            self.assertLessEqual(math.hypot(*nav.move[:2]), .461)
            x, y = d.qpos[:2]
            for sign in (1, -1):
                dx = max(0., -3.5 - sign*x, sign*x + 1.5)
                for low, high in ((-1., 3.06), (3.06, 3.86)):
                    dy = max(0., low - sign*y, sign*y - high)
                    self.assertGreater(math.hypot(dx, dy), radius + .09)
            pairs = d.contact.geom
            bad = pairs[~valid[tuple(pairs.T)]]
            if len(bad):
                self.fail((w.tick, [(names[a], names[b]) for a, b in bad]))

        # Start supply at the actual end of the center run. Both adjacent
        # bays stay occupied, and patrol must drive back out of the same gap.
        for mode, goal in (('center', (0., 0.)), ('supply', w.spawns[0][:2])):
            nav = self.enable(room, mode)
            self.assertEqual(nav.goal, goal)
            for _ in range(15000):
                advance()
                if nav.state == 'holding':
                    break
            self.assertEqual(nav.state, 'holding', nav.status())
            for _ in range(300):
                advance()
            self.assertEqual(nav.arrivals, 1)
            self.assertLess(math.dist(d.qpos[:2], goal), .025)
            self.assertLess(math.hypot(*d.qvel[:2]), .01)
            self.assertGreater(nav.returns, 0)

        nav = self.enable(room, 'patrol')
        patrol = [(-4.75, .65), (-4.75, -2.2), (-2., -2.2), (-4.75, .65)]
        for _ in range(20500):
            count = nav.arrivals
            advance()
            if nav.arrivals > count:
                self.assertLess(math.dist(d.qpos[:2], patrol[count]), .025)
                if nav.arrivals == len(patrol):
                    break
        self.assertEqual(nav.arrivals, len(patrol), nav.status())
        self.assertFalse(any(warning.number for warning in d.warning))

    def test_cad_mount_native_scan_and_driver_override(self):
        room = self.room()
        w = room.world
        nav = self.enable(room, 'hold')
        self.assertEqual(nav.goal, (0., 0.))
        self.assertIsInstance(nav.car, sentry.SentryCart)
        self.assertAlmostEqual(nav.grid.radius, .3607023)
        sensor = nav.scanner
        mount = w.default['odin1']
        self.assertTrue(sensor.live)
        self.assertEqual((sensor.profile['id'], sensor.width, sensor.height, sensor.profile['hz']),
                         ('odin1', 240, 180, 15))
        np.testing.assert_allclose(sensor.offset, mount['mount_m'])
        direction = np.empty(3)
        mj.mju_rotVecQuat(direction, np.array([1., 0., 0.]), sensor.mount_q)
        np.testing.assert_allclose(direction, mount['forward'], atol=1e-9)
        room.advance(.1, 50)
        room.publish()
        state = json.loads(room.packet)['navigation']
        self.assertEqual((state['mode'], state['state']), ('hold', 'driving'))
        self.assertGreater(state['returns'], 0)
        self.assertGreater(state['occupied'], 0)
        self.assertEqual(nav.next_scan, 67)
        room.command('driver', dict(type='input', l=1.), .11)
        self.assertIsNone(room.navigation.driver)
        room.advance(.12, 100)
        self.assertGreater(nav.car.vy, .4)
        room.command('driver', dict(type='input'), .3)
        self.enable(room, 'center')
        room.command('driver', dict(type='input', brake=True), .31)
        self.assertIsNone(room.navigation.driver)
        room.advance(.4, 200)
        self.enable(room, 'patrol')
        room.advance(1., 1)
        self.assertIsNone(room.navigation.driver)
        self.assertFalse(available(World('ul1', profile='sentry')))

    def test_excluded_regions_and_supply_cell_clearance(self):
        w = World('ul3', profile='sentry')
        nav = Navigator(w, 'center')
        grid = nav.grid
        # A return on the next vehicle can be 5 cells across and 1 down.
        # One cell closer is blocked, even at the height of the fixed load.
        hit = dict(width=1, height=1, origin=[-4.77, 2.59, .38],
                   world_xyz=[[-5.3, 2.5, .52]])
        grid.update([hit], 0.)
        self.assertTrue(grid.free((-4.77, 2.59)))
        self.assertFalse(grid.free((-4.9, 2.6)))
        grid.update([], 1.)
        self.assertTrue(grid.free((-4.9, 2.6)))
        self.assertNotEqual(nav.control(), STOP)
        for sign in (1, -1):
            for y in (.8, 3.46):
                for x in (-3.85, -2.5, -1.15):
                    point = (sign*x, sign*y)
                    self.assertFalse(grid.plan(grid.supply, point))
                    w.data.qpos[:2] = point
                    self.assertEqual(nav.control(), STOP)
                    self.assertEqual(nav.state, 'unsafe')
