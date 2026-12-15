"""Independent physics oracle. No truth passes back into the observer."""
import math
import unittest
import threading
from types import SimpleNamespace

import mujoco as mj
import numpy as np

from arena.nav_session import NavigationSlot
from arena.world import STOP, World


def place(w, seat, x, y):
    start = w.carts[seat].qpos_adr
    w.data.qpos[start:start+2] = x, y
    mj.mj_forward(w.model, w.data)


def bounds(w, name):
    """Use actual transformed mesh vertices, not a guessed map rectangle."""
    m, d = w.model, w.data
    i = m.geom(name).id
    r = d.geom_xmat[i].reshape(3, 3)
    center = d.geom_xpos[i]
    if m.geom_type[i] == mj.mjtGeom.mjGEOM_MESH:
        mesh = m.geom_dataid[i]
        a = m.mesh_vertadr[mesh]
        points = m.mesh_vert[a:a+m.mesh_vertnum[mesh]] @ r.T + center
        return (*points.min(axis=0)[:2], *points.max(axis=0)[:2])
    half = np.abs(r) @ m.geom_size[i]
    return (*(center-half)[:2], *(center+half)[:2])


def radius(w, roots):
    """Enclose every orientation of shell and wheels, including slide travel."""
    m = w.model
    radii = []
    for i in np.flatnonzero(roots == w.carts[0].body_id):
        if not (m.geom_contype[i] or m.geom_conaffinity[i]):
            continue
        if m.geom_type[i] == mj.mjtGeom.mjGEOM_SPHERE:
            body = m.geom_bodyid[i]
            offset = m.body_pos[body] + m.geom_pos[i]
            travel = m.jnt_range[m.body_jntadr[body]]
            extent = max(np.linalg.norm(offset + [0, 0, z]) for z in travel)
            radii.append(extent + m.geom_size[i, 0])
        else:
            radii.append(np.linalg.norm(m.geom_pos[i]) + np.linalg.norm(m.geom_size[i]))
    assert len(radii) == 5
    return max(radii)


class Trace:
    def __init__(self, case, relief, scenario):
        self.case = case
        self.name = ('relief' if relief else 'flat') + '/' + scenario
        self.w = w = World('ul3', relief=relief)
        self.home = tuple(w.data.qpos[:2])
        self.roots = w.model.body_rootid[w.model.geom_bodyid]
        self.radius = radius(w, self.roots)
        self.exclusions = [bounds(w, side+'_'+region) for side in ('red', 'blue')
                           for region in ('passage', 'platform')]
        self.floor = {i for i in range(w.model.ngeom) if self.roots[i] == 0 and
                      (w.model.geom(i).name in ('track', 'red_pad', 'blue_pad', 'center_pad')
                       or w.model.geom(i).name.startswith('relief_'))}
        self.zone = bounds(w, 'center_pad')
        self.slot = NavigationSlot()
        self.slot.bind(w)
        self.sensors = self.slot.sensors
        self.nav = self.slot.tracker
        case.assertFalse(self.nav.grid.seen.any())
        case.assertFalse(self.nav.grid.odds.any())
        self.errors, self.yaw_errors, self.positions = [], [], []
        self.yaws, self.states = [], set()
        self.min_margin = self.closest = math.inf
        self.top_speed = 0.
        self.backing = 0

    def inside(self):
        x, y = self.positions[-1]
        x0, y0, x1, y1 = self.zone
        return min(x-x0, y-y0, x1-x, y1-y) > self.radius

    def step(self, obstacle=STOP, manual=None):
        w, nav = self.w, self.nav
        command = (nav.control(self.sensors.read(w)) if manual is None else
                   self.slot.step(w, manual))
        self.states.add(nav.fsm)
        p = w.data.qpos
        a, b, c, d = p[3:7]
        yaw = math.atan2(2*(a*d+b*c), 1-2*(c*c+d*d))
        self.yaws.append(yaw)
        self.errors.append(math.dist(p[:2], nav.pose.xy))
        self.yaw_errors.append(abs(math.remainder(yaw-nav.pose.yaw, 2*math.pi)))
        self.case.assertEqual(len(command), 5)
        if command[0] < -.001:
            self.case.assertIn(nav.fsm, ('evade', 'recovery'))
            self.case.assertEqual(command[1:], (0., 0., False, False))
            self.case.assertGreater(command[0], -.25)
            self.case.assertLess(min(math.dist(nav.backoff, point) for point in self.positions), .02)
            self.backing += 1
        elif math.hypot(*command[:2]) > .1:
            self.case.assertLess(abs(math.atan2(command[1], command[0])), .66)
        w.step([command, STOP, STOP, STOP, obstacle, STOP])
        self.top_speed = max(self.top_speed, math.hypot(*w.data.qvel[:2]))
        x, y, z = p[:3]
        self.positions.append((x, y))
        self.case.assertTrue(.12 < z < .19)
        for x0, y0, x1, y1 in self.exclusions:
            margin = math.hypot(max(0, x0-x, x-x1), max(0, y0-y, y-y1)) - self.radius
            self.min_margin = min(self.min_margin, margin)
            self.case.assertGreater(margin, 0., (self.name, w.tick, x, y))
        for i, j in w.data.contact.geom:
            a, b = self.roots[i], self.roots[j]
            if a and b:
                self.case.assertNotIn(w.carts[0].body_id, (a, b))
            if w.carts[0].body_id in (a, b):
                other = j if a else i
                self.case.assertIn(other, self.floor, (self.name, w.tick, w.model.geom(other).name))
        j = w.carts[4].qpos_adr
        self.closest = min(self.closest, math.dist(p[:2], p[j:j+2]))
        return math.hypot(x, y)

    def report(self, enabled_at=0, sweep_start=0):
        rms = math.sqrt(np.mean(np.square(self.errors)))
        yaw_max = math.degrees(max(self.yaw_errors))
        print(f'\n{self.name} {self.w.tick/500:.2f}s XY RMS/max/final (m) '
              f'{rms:.5f}/{max(self.errors):.5f}/{self.errors[-1]:.5f} '
              f'yaw max {yaw_max:.3f}° footprint margin {self.min_margin:.3f}m '
              f'plans {self.nav.plans} matches {self.nav.pose.matches}', flush=True)
        self.case.assertLess(rms, .025)
        self.case.assertLess(max(self.errors), .065)
        self.case.assertLess(self.errors[-1], .035)
        self.case.assertLess(yaw_max, 2.)
        self.case.assertGreater(np.ptp(np.unwrap(self.yaws[sweep_start:sweep_start+2500])), 2.5)
        self.case.assertGreater(np.ptp(np.unwrap(self.yaws[enabled_at+3000:])), 1.5)
        self.case.assertGreater(self.top_speed, .65)
        self.case.assertGreater(self.nav.plans, 5)
        self.case.assertGreater(self.nav.pose.matches, self.nav.scans//2)


class GroundNavigation(unittest.TestCase):
    def run_center(self, relief, scenario, baseline=None):
        trace = Trace(self, relief, scenario)
        w, nav = trace.w, trace.nav
        moving = scenario == 'moving'
        if scenario == 'parked':
            place(w, 4, -4.65, .15)
            # Genuine simultaneous activation in the central control area.
            place(w, 3, 1., .8)
        if moving:
            place(w, 4, -5.60, 0.)
        nav.enable('center' if scenario == 'clear' else 'auto')
        j = w.carts[4].qpos_adr
        start = None
        held = 0
        first = None
        for tick in range(18000):
            obstacle = STOP
            if moving and start is None and w.data.qpos[1] < 1.85:
                start = tick
                before = tuple(nav.path)
                plans = nav.plans
            if start is not None:
                if tick-start < 525:
                    obstacle = (0., -1., 0., True, False)
                elif 1500 < tick-start < 2025:
                    obstacle = (0., 1., 0., True, False)
            distance = trace.step(obstacle)
            if moving and start is not None and tick-start == 750:
                block = tuple(w.data.qpos[j:j+2])
                self.assertGreater(block[0]+5.60, .72)
                self.assertLess(min(math.dist(block, point) for point in before), .42)
                self.assertGreater(nav.plans, plans)
                self.assertGreater(min(math.dist(block, point) for point in nav.path), .55)
            if distance < .1 and math.hypot(*w.data.qvel[:2]) < .015:
                held += 1
                if first is None:
                    first = w.tick/500
                if held >= (2000 if scenario != 'moving' else 750):
                    break
            else:
                held = 0
        trace.report()
        self.assertGreaterEqual(held, 750 if moving else 2000)
        self.assertTrue(nav.status()['atCenter'])
        zone = next(z for z in w.league.zones if z['id'] == 'center')
        self.assertIn('red', zone['active'])
        if scenario == 'parked':
            self.assertIn('blue', zone['active'])
            self.assertEqual(nav.fsm, 'contest')
            np.testing.assert_allclose(w.data.qpos[j:j+2], (-4.65, .15), atol=.01)
            block = (-4.65, .15)
        else:
            self.assertEqual(zone['owner'], 'red')
        if moving:
            self.assertIn('evade', trace.states)
            self.assertLess(w.data.qpos[j], -5.35)
        if scenario != 'clear':
            # In both experiments the obstruction intersects the real clear
            # run's swept footprint. A remote parked car would not suffice.
            self.assertLess(min(math.dist(p, block) for p in baseline), .45)
            self.assertTrue(.68 < trace.closest < 1.1, trace.closest)
            print(f'  stopped within 10cm at {first:.2f}s, blocker min {trace.closest:.3f}m')
        else:
            print(f'  stopped within 10cm at {first:.2f}s')
        return trace.positions

    def test_flat_center_hold_contest_and_crossing(self):
        baseline = self.run_center(False, 'clear')
        for scenario in ('parked', 'moving'):
            with self.subTest(scenario=scenario):
                self.run_center(False, scenario, baseline)

    def test_relief_center_hold_contest_and_crossing(self):
        baseline = self.run_center(True, 'clear')
        for scenario in ('parked', 'moving'):
            with self.subTest(scenario=scenario):
                self.run_center(True, scenario, baseline)

    def test_temporary_full_block_sweep_backoff_and_recovery(self):
        trace = Trace(self, False, 'temporary')
        w, nav = trace.w, trace.nav
        nav.enable()
        start = None
        for tick in range(18000):
            if start is None and w.data.qpos[1] < 1.7:
                start = tick
                # Close both detours after planning, then vacate them.
                self.assertTrue(nav.path)
                place(w, 4, -4.15, .1)
                place(w, 3, -5.28, .1)
            if start is not None and tick == start+2100:
                self.assertGreater(w.data.qpos[1], 1.)
                self.assertGreater(np.ptp(np.unwrap(trace.yaws[start:])), 1.)
                place(w, 4, 5.55, -2.72)
                place(w, 3, 4.75, -2.72)
            if trace.step() < .08:
                break
        self.assertTrue({'evade', 'recovery', 'contest'} <= trace.states)
        self.assertGreater(trace.backing, 20)
        self.assertLess(math.hypot(*trace.positions[-1]), .08)
        trace.report()

    def test_auto_capture_patrol_override_and_supply(self):
        trace = Trace(self, True, 'auto/patrol/supply')
        nav, w = trace.nav, trace.w
        nav.enable()
        for _ in range(18000):
            distance = trace.step()
            if nav.fsm == 'patrol' and distance > .6:
                break
        self.assertEqual(nav.fsm, 'patrol')
        self.assertEqual(w.league.scores['red'], 600)
        self.assertLess(w.league.scores['blue'], 600)
        self.assertLess(min(math.hypot(*p) for p in trace.positions), .1)
        nav.enable('patrol')
        patrol = []
        for _ in range(8000):
            self.assertLess(trace.step(), 1.2)
            patrol.append(trace.positions[-1])
        self.assertGreater(np.ptp(np.asarray(patrol), axis=0).max(), 1.)
        nav.enable('supply')
        for _ in range(16000):
            trace.step()
            if math.dist(trace.positions[-1], trace.home) < .1:
                break
        for _ in range(500):
            trace.step()
            self.assertLess(math.dist(trace.positions[-1], trace.home), .11)
        self.assertLess(math.hypot(*w.data.qvel[:2]), .01)
        self.assertTrue({'explore', 'contest', 'patrol', 'supply'} <= trace.states)
        trace.report()


class AuditRegressions(unittest.TestCase):
    def takeover(self, ticks, parked=False):
        trace = Trace(self, False, f'takeover-{ticks}')
        w, slot, nav = trace.w, trace.slot, trace.nav
        if parked:
            place(w, 4, -4.75, .50)
        room = SimpleNamespace(world=w, members={'driver': 0}, controls={}, step_deltas={},
                               cursor=None, paused=False, loading=False, pending=None,
                               fault=None, stop=threading.Event())
        for _ in range(ticks):
            trace.step(manual=(1., 0., 0., False, False))
        for _ in range(400):
            trace.step(manual=STOP)
        start = w.tick
        self.assertFalse(nav.grid.free(nav.pose.xy))
        self.assertLess(nav.grid.clearance, .42)
        previous = w.data.qpos[:2].copy()
        slot.command(room, 'driver', dict(seat=0, enabled=True), start/500)
        sweep_start = None
        for tick in range(16000):
            if tick % 25 == 0:
                slot.input('driver', w.tick/500, (0., 0., 0., False, False))
                slot.check(room, w.tick/500)
                self.assertIs(slot.driver, nav)
            if trace.step(manual=STOP) < .08:
                break
            if sweep_start is None and nav.move[2]:
                sweep_start = w.tick-1
                self.assertGreater(trace.backing, 100)
                self.assertTrue(nav.grid.can_turn(nav.pose.xy))
            if math.dist(previous, trace.positions[-1]) < .12:
                self.assertEqual(nav.move[2], 0.)
        self.assertGreater(trace.backing, 100)
        self.assertLess(math.hypot(*trace.positions[-1]), .08)
        self.assertIsNotNone(sweep_start)
        trace.report(start, sweep_start)

    def test_takeover_wall_and_stationary_sample(self):
        for ticks in (7250, 7125, 1930):
            with self.subTest(ticks=ticks):
                self.takeover(ticks, parked=ticks == 1930)

    def test_clearance_stall_with_valid_replans(self):
        trace = Trace(self, False, 'clearance-stall')
        nav = trace.nav
        update = nav.grid.update

        def constrained(packet, pose):
            update(packet, pose)
            if 9. <= packet.t < 33.:
                nav.grid.clearance = .39

        nav.grid.update = constrained
        nav.enable()
        returning = False
        for tick in range(16500):
            if tick == 4500:
                self.assertTrue(nav.path)
                plans = nav.plans
            trace.step()
            if tick >= 4500 and nav.returning and nav.goal == nav.home:
                returning = True
        self.assertGreater(nav.plans, plans + 4)
        self.assertTrue(returning)
        self.assertIn('recovery', trace.states)
        self.assertGreater(math.dist(trace.positions[-1], trace.home), .7)
        for _ in range(10000):
            trace.step()
            if math.dist(trace.positions[-1], trace.home) < .10:
                break
        self.assertLess(math.dist(trace.positions[-1], trace.home), .10)
        trace.report()

    def crossing(self, relief, rate, *, start=4000, stop=5700, extended_hold=False):
        trace = Trace(self, relief, f'late-{start}-{stop}-{rate}')
        nav, w = trace.nav, trace.w
        place(w, 4, -5.55, 0.)
        j, v = w.carts[4].qpos_adr, w.carts[4].qvel_adr
        nav.enable()
        tracked = yielded = False
        for tick in range(21000):
            if tick == start:
                self.assertTrue(nav.path)
                path = tuple(nav.path)
                plans = nav.plans
            moving = start <= tick < stop
            distance = trace.step((0., -rate, 0., False, False) if moving else STOP)
            if moving:
                for track in nav.grid.motion.tracks:
                    if (math.dist(track.predict(tick/500), w.data.qpos[j:j+2]) < .23 and
                            track.velocity[0] > .05):
                        tracked = True
                yielded |= nav.fsm == 'evade' and nav.state == 'blocked'
            if tick == min(start + 1500, stop - 25):
                self.assertAlmostEqual(w.data.qvel[v], rate*.45, delta=.012)
                self.assertGreater(w.data.qpos[j]+5.55, rate*1.15)
                self.assertLess(min(math.dist(point, w.data.qpos[j:j+2]) for point in path),
                                .80 if rate < .5 else .48)
            if distance < .08:
                break
        self.assertLess(distance, .08)
        self.assertTrue(tracked)
        if rate >= .5:
            self.assertTrue(yielded)
        self.assertGreater(nav.plans, plans)
        self.assertTrue(.68 < trace.closest < 1.25, trace.closest)
        for _ in range(500):
            self.assertLess(trace.step(), .10)
            self.assertTrue(trace.inside())
        if extended_hold:
            # Include the transition from holding the point to patrolling.
            # Check the whole footprint every tick, independent of referee grace.
            for _ in range(4500):
                trace.step()
                self.assertTrue(trace.inside())
            zone = next(z for z in w.league.zones if z['id'] == 'center')
            self.assertEqual(zone['owner'], 'red')
            self.assertIn('red', zone['active'])
            self.assertGreater(trace.closest, .68)
            print(f'  10s continuous footprint hold, reverse ticks {trace.backing}')
        print(f'  closest crossing {trace.closest:.3f}m')
        trace.report()

    def test_crossing_after_inspection(self):
        # The obstacle starts moving after the initial edge inspection.
        for rate, stop in ((1., 6250), (1., 6450), (.95, 6450)):
            with self.subTest(rate=rate, stop=stop):
                self.crossing(True, rate, start=4750, stop=stop, extended_hold=True)

    def test_crossing_leaves_start_inside_inflation(self):
        # The crossing ends close enough that waiting can exhaust the
        # measured reverse trail. A safe outward exit is still available.
        for relief, start, rate in ((True, 4850, .95), (True, 5200, 1.), (False, 5500, 1.)):
            with self.subTest(relief=relief, start=start):
                self.crossing(relief, rate, start=start, stop=start+1700)

    def test_inspected_flank_stays_parked(self):
        trace = Trace(self, True, 'stationary-flank')
        nav, w = trace.nav, trace.w
        place(w, 4, -5.55, 0.)
        j = w.carts[4].qpos_adr
        nav.enable()
        inspected = passed = False
        for _ in range(16000):
            distance = trace.step()
            for track in nav.grid.motion.tracks:
                if math.dist(track.predict(w.tick/500), w.data.qpos[j:j+2]) < .25:
                    inspected |= track.checked
                    passed |= track.monitor and track.lane is not None and nav.move[0] > .5
            if distance < .08:
                break
        self.assertTrue(inspected and passed)
        self.assertLess(distance, .08)
        self.assertGreater(trace.closest, .70)
        np.testing.assert_allclose(w.data.qpos[j:j+2], (-5.55, 0.), atol=.01)
        trace.report()

    def test_crossing_at_edge_of_forward_view(self):
        # The moving car clips at the edge of the forward field. Following
        # the old heading would lose sight of it as it crosses the route.
        for rate in (1., .95, .90):
            with self.subTest(rate=rate):
                self.crossing(True, rate, start=4205, stop=5705)

    def test_crossing_begins_as_cluster_leaves_view(self):
        self.crossing(False, .90, start=4500, stop=6200)

    def test_later_crossing_flat(self):
        for rate in (.9, .6, .32):
            with self.subTest(rate=rate):
                self.crossing(False, rate)

    def test_later_crossing_relief(self):
        for rate in (.9, .6, .32):
            with self.subTest(rate=rate):
                self.crossing(True, rate)

    def test_origin_contest_hold_and_reacquire(self):
        for relief in (False, True):
            with self.subTest(relief=relief):
                trace = Trace(self, relief, 'origin')
                nav, w = trace.nav, trace.w
                place(w, 4, 0., 0.)
                nav.enable()
                for _ in range(19000):
                    trace.step()
                    if trace.inside() and nav.state == 'holding':
                        break
                goal = nav.goal
                self.assertTrue(nav.grid.free(goal))
                self.assertGreater(math.hypot(*goal), .68)
                self.assertLess(max(map(abs, goal)), 1.5-trace.radius)
                for _ in range(2500):
                    trace.step()
                    self.assertTrue(trace.inside())
                    self.assertEqual(nav.goal, goal)
                    self.assertLess(math.dist(trace.positions[-1], goal), .10)
                    self.assertEqual(nav.fsm, 'contest')
                    zone = next(z for z in w.league.zones if z['id'] == 'center')
                    self.assertEqual(set(zone['active']), {'red', 'blue'})
                self.assertTrue(nav.status()['inCenterZone'])
                self.assertFalse(nav.status()['atCenter'])
                place(w, 4, 5.55, -2.72)
                for _ in range(9000):
                    if trace.step() < .08:
                        break
                self.assertLess(math.hypot(*trace.positions[-1]), .08)
                self.assertTrue(nav.status()['atCenter'])
                trace.report()

    def test_patrol_from_placement(self):
        trace = Trace(self, False, 'direct-patrol')
        trace.nav.enable('patrol')
        for _ in range(17000):
            if trace.step() < .85:
                break
        points = []
        for _ in range(6500):
            trace.step()
            self.assertTrue(trace.inside())
            points.append(trace.positions[-1])
        self.assertGreater(np.ptp(points, axis=0).min(), 1.)
        self.assertGreaterEqual(trace.nav.arrivals, 2)
        self.assertTrue(trace.nav.status()['inCenterZone'])
        trace.report()
