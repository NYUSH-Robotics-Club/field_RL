"""Optional full-match and sensor probes for the Odin1 verification report.

Run with python -B -m unittest tests.verify_odin1 -v. All truth checks stay here.
"""
from dataclasses import replace
import math
import unittest

import mujoco as mj
import numpy as np

from arena import sentry, terrain
from arena.nav_adapter import NavigationSensors
from arena.nav_localization import Localizer, mixed_velocity
from arena.navigation import Navigator
from arena.world import PERIOD, STOP, World
from tests.test_odin1_trajectory import Trace


class OdinVerification(unittest.TestCase):
    def test_round(self):
        trace = Trace(self, False, 'full-round')
        w, nav = trace.w, trace.nav
        nav.enable()
        entered = full = owned = None
        x0, y0, x1, y1 = trace.zone
        while not w.ended:
            trace.step()
            now = w.tick * PERIOD
            x, y = trace.positions[-1]
            if entered is None and x0 <= x <= x1 and y0 <= y <= y1:
                entered = now
            if full is None and trace.inside():
                full = now
            if full is not None:
                self.assertTrue(trace.inside(), now)
            zone = next(z for z in w.league.zones if z['id'] == 'center')
            if owned is None and zone['owner'] == 'red':
                owned = now
            if owned is not None:
                self.assertEqual(zone['owner'], 'red')
        self.assertEqual(w.tick, 150000)
        self.assertEqual(nav.scans, 4500)
        self.assertIsNotNone(owned)
        self.assertGreater(now - full, 270.)
        self.assertTrue({'explore', 'contest', 'patrol'} <= trace.states)
        self.assertEqual(nav.control(trace.sensors.read(w)), STOP)
        self.assertFalse(nav.status()['enabled'])
        print(f'\nentered {entered:.3f}s, envelope radius {trace.radius:.4f}m inside at '
              f'{full:.3f}s, held {now-full:.3f}s, captured at {owned:.3f}s')
        trace.report()

    def test_local_frame(self):
        # Move and rotate the entire anonymous scene, including both cars.
        reference = None
        for x, y, yaw in ((0., 0., 0.), (3., -2., math.pi/2), (-4., 1., -1.25)):
            class Lab:
                @staticmethod
                def spawns(field):
                    c, s = math.cos(yaw), math.sin(yaw)
                    return [(x + u*c - v*s, y + u*s + v*c, 0., yaw)
                            for u, v in ((0., 0.), (1.5, .3))]

                @staticmethod
                def build(field, bodies, *, mechanisms):
                    return mj.MjModel.from_xml_string(f"""
                        <mujoco>
                          <compiler angle="radian"/>
                          <option timestep=".002" integrator="implicitfast"/>
                          <worldbody>
                            <body pos="{x} {y} 0" euler="0 0 {yaw}">
                              <geom type="box" pos="0 0 -.05" size="6 6 .05"/>
                              <geom type="box" pos="2.2 -1 .16" size=".25 .7 .16"/>
                              <geom type="box" pos="3.2 0 .28" size=".22 1.6 .025"/>
                            </body>
                            {bodies}
                          </worldbody>{mechanisms}
                        </mujoco>""")

            w = World('ul3', terrain=Lab)
            sensors = NavigationSensors(w)
            packet = sensors.read(w)
            self.assertEqual(packet.placement, (x, y, yaw))
            self.assertIsNone(sensors.read(w).placement)
            self.assertGreater(len(packet.xyz), 10000)
            if reference is None:
                reference = packet.xyz
            else:
                np.testing.assert_allclose(packet.xyz, reference, atol=1e-8, rtol=0.)
                delta = np.abs(packet.xyz - reference).max()
                print(f'\n{len(reference)} local returns, max change {delta:.3g}m')

    @unittest.skipUnless(sentry.INSTALLED, 'No local Sentry assembly')
    def test_sentry_detached_replay(self):
        w = World('ul3', profile='sentry')
        sensors = NavigationSensors(w)
        nav = Navigator()
        nav.enable('center')
        packets, moves = [], []
        for _ in range(2750):
            packet = sensors.read(w)
            self.assertEqual(packet.placement is not None, w.tick == 0)
            self.assertEqual(packet.steer_angles, tuple(w.carts[0].steer_angles))
            self.assertEqual(packet.steer_rates, tuple(w.carts[0].steer_rates))
            packets.append(packet)
            moves.append(nav.control(packet))
            w.step([moves[-1]] + [STOP]*5)
        expected = nav.status()
        self.assertEqual(expected['state'], 'driving')
        self.assertGreater(expected['matches'], 70)
        self.assertLess(math.dist(w.data.qpos[:2], nav.pose.xy), .02)
        del w, sensors, nav

        # Replay with no physics objects. The estimated trajectory must
        # reproduce every command, including the transition out of the sweep.
        replay = Navigator()
        replay.enable('center')
        for packet, move in zip(packets, moves, strict=True):
            self.assertEqual(replay.control(packet), move)
        self.assertEqual(replay.status(), expected)
        # Changing either encoder channel must affect the prediction.
        for channel in ('wheel_rates', 'steer_angles', 'steer_rates'):
            packet = max(packets, key=lambda p: max(map(abs, getattr(p, channel))))
            silent = replace(packet, **{channel: (0.,)*4})
            self.assertGreater(math.dist(mixed_velocity(packet), mixed_velocity(silent)), 1e-6)

    def test_encoder_bias(self):
        for relief in (False, True):
            w = World('ul3', relief=relief)
            sensors, nav, wheel_imu = NavigationSensors(w), Navigator(), Localizer()
            nav.enable('center')
            errors = []
            for _ in range(14000):
                p = sensors.read(w)
                biased = replace(p, wheel_rates=tuple(v*1.025 for v in p.wheel_rates))
                wheel_imu.predict(biased)
                command = nav.control(biased)
                errors.append([math.dist(w.data.qpos[:2], est.xy) for est in (wheel_imu, nav.pose)])
                w.step([command] + [STOP]*5)
            raw, matched = np.sqrt(np.mean(np.square(errors), axis=0))
            print(f'\nrelief={relief}, 2.5% encoder bias, XY RMS (mm) '
                  f'{raw*1000:.3f} before, {matched*1000:.3f} after, {nav.pose.matches} matches')
            self.assertLess(matched, .4*raw)
            self.assertLess(np.max(errors, axis=0)[1], .06)
            self.assertLess(math.hypot(*w.data.qpos[:2]), .1)

    def test_both_ends_of_each_passage(self):
        for relief in (False, True):
            for side in (1, -1):
                for mouth, approach, forward in ((-3.5, -4.1, 1), (-1.5, -.82, -1)):
                    x, y = side*approach, side*3.46

                    class Start:
                        build = staticmethod(terrain.build)

                        @staticmethod
                        def spawns(field, **opts):
                            poses = terrain.spawns(field, **opts)
                            poses[0] = (x, y, 0., 0. if side*forward > 0 else math.pi)
                            return poses

                    w = World('ul3', terrain=Start, relief=relief)
                    nav = Navigator()
                    grid = nav.grid
                    self.assertFalse(grid.seen.any())
                    nav.control(NavigationSensors(w).read(w))
                    beam = (-2.5*side, y)
                    count = sum(math.dist(grid.point(cell), beam) < .53
                                for cell in np.argwhere(grid.overhead))
                    print(f'\nrelief={relief}, start {(x, y)}, overhead cells {count}')
                    self.assertGreater(count, 4)
                    for offset in (-.33, -.2, -.1, 0., .1, .3, .7, .9):
                        self.assertFalse(grid.free((side*(mouth + offset*forward), y)))
                    self.assertFalse(grid.plan((x, y), beam))
