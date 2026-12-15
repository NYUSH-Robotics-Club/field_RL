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
