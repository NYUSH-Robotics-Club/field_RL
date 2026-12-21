"""Real 500 Hz MuJoCo traces. Set HEAVY_LOAD_REPORT=1 to reproduce the load table."""
from math import pi
import os
from types import SimpleNamespace
import unittest

import mujoco as mj
import numpy as np

from arena import heavy, terrain
from arena.heavy_dock import INDEX_RAD, components
from arena.world import World, STOP

BOOST = (1., 0., 0., True, False)
FIRE = (*STOP, True, True)


def fixture():
    # Keep the actual UL3 west wall and contact properties. Isolate one
    # chassis in a clear lane, preassembled only for the post-latch cases.
    lane = SimpleNamespace(build=terrain.build, spawns=lambda _: [(-4.16, 0., 0., pi)])
    w = World('ul3', lane, profile='heavy', free=True)
    c = w.carts[0]
    c.phase = heavy.DURATION
    c._pose()
    for _ in range(700):
        w.step([STOP])
    return w, c


def report(label, a):
    if os.getenv('HEAVY_LOAD_REPORT'):
        print(label, 'peak |Fz, Fxy, Mxy, Mz|', np.max(abs(a[:, :4]), axis=0).round(6),
              'last 200 ms mean', np.mean(a[-100:, :4], axis=0).round(6),
              'max |gap, offset| mm', np.max(abs(a[:, 4:6]), axis=0).round(6), flush=True)


class HeavyDockLoads(unittest.TestCase):
    def trace(self, w, c, label, cmd, ticks):
        d, m = w.data, w.model
        wall = m.geom('red_end').id
        samples = []
        for _ in range(ticks):
            w.step([cmd])
            samples.append([*components(c.dock.wrench), c.dock.gap, c.dock.misalignment,
                            *d.qvel[:6], *d.qvel[c.gimbal_dofs], w.referee.ammo[0],
                            any(wall in p.geom for p in d.contact)])
        a = np.array(samples)
        self.assertTrue(np.isfinite(a).all() and np.isfinite(d.qacc).all())
        self.assertFalse(any(v.number for v in d.warning))
        self.assertLess(abs(a[:, 4:6]).max(), .15)
        self.assertTrue(d.eq_active[c.latch] and not d.eq_active[c.grasp])
        report(label, a)
        return a

    def test_static_analytical_and_external_wrench(self):
        w, c = fixture()
        a = self.trace(w, c, 'static', STOP, 500)
        self.assertLess(np.ptp(a[:, :4], axis=0).max(), .002)
        d, m = w.data, w.model
        group = c.spec['groups']['DetachHead']
        weight = -group['mass_kg']*m.opt.gravity
        rotation = d.xmat[c.head_id].reshape(3, 3)
        expected = rotation.T @ weight
        np.testing.assert_allclose(c.dock.wrench[:3], expected, atol=.02)
        np.testing.assert_allclose(c.dock.wrench[3:], np.cross(group['com_m'], expected), atol=.007)
        self.assertEqual(c.telemetry(d)['dock_load']['status'], 'OK')
        # Independently compare the six generalized constraint components
        # in a contact-free head subtree. Angular coordinates are local.
        start = int(m.jnt_dofadr[c.payload])
        np.testing.assert_allclose(d.qfrc_constraint[start:start+6],
                                   [*(rotation @ c.dock.wrench[:3]), *c.dock.wrench[3:]], atol=1e-5)
        before = c.dock.wrench.copy()
        d.xfrc_applied[c.head_id, 5] = 2.
        w.step([STOP])
        self.assertLess(c.dock.wrench[5]-before[5], -1.)
        d.xfrc_applied[c.head_id] = 0.
        w.reset()
        state = c.telemetry(d)['dock_load']
        self.assertEqual(state['status'], 'UNMOUNTED')
        self.assertFalse(any(state[k] for k in state if k.startswith('peak_')))

    def test_bench_to_dock(self):
        w = World('ul3', profile='mixed')
        c, d, m = w.carts[2], w.data, w.model
        self.assertEqual(c.stage_xyz[2], .403)
        self.assertTrue(c.heavy_head())
        seat, grip, speed = [], [], []
        tip = heavy.forward(c.arm, c.pose)
        for tick in range(1, heavy.DURATION+1):
            w.step([STOP]*6)
            new = heavy.forward(c.arm, c.pose)
            speed.append(np.linalg.norm(np.subtract(new, tip))/c.dt)
            tip = new
            self.assertFalse(d.eq_active[c.grasp] and d.eq_active[c.latch])
            if c.carrying:
                self.assertFalse(c.dock.wrench.any())
                self.assertTrue(d.eq_active[c.grasp])
                grip.append([np.linalg.norm(c.dock.wrist[:3]), np.linalg.norm(c.dock.wrist[3:])])
                for p in d.contact:
                    if c.head_id in m.geom_bodyid[p.geom]:
                        self.assertGreaterEqual(p.dist, -1e-7)
            if tick == heavy.LATCH-1:
                self.assertTrue(c.dock.alignment(c, d))
                self.assertLess(abs(c.dock.gap), .01)
            if tick >= heavy.LATCH:
                self.assertTrue(c.head_mounted and w.match.seats[2].installed)
                self.assertFalse(c.dock.wrist.any())
                seat.append([*components(c.dock.wrench), c.dock.gap, c.dock.misalignment])
        a, g = np.array(seat), np.array(grip)
        report('seating', a)
        if os.getenv('HEAVY_LOAD_REPORT'):
            print('grip N, Nm peak', g.max(0), 'hold mean', g[450:550].mean(0),
                  'first seating tick', a[0], 'max TCP m/s', max(speed))
        self.assertLessEqual(max(speed), c.arm['workspace']['tcp_speed_m_s'])
        self.assertLess(abs(a[:, 4:]).max(), .001)
        self.assertAlmostEqual(g[450:550, 0].mean(), c.spec['groups']['DetachHead']['mass_kg']*9.81, delta=.35)
        self.assertTrue(16 < g[:, 0].max() < 25 and .4 < g[:, 1].max() < 1.2)
        self.assertAlmostEqual(a[0, 0], c.spec['groups']['DetachHead']['mass_kg']*9.81, delta=.35)
        self.assertTrue(np.all(abs(a[:, :4]).max(0) < [20., 9., 1.5, 1.]))
        np.testing.assert_allclose(c.dock.peak, abs(a[:, :4]).max(0))
        np.testing.assert_allclose(c.dock.wrist_peak, g.max(0))
        self.assertFalse(any(v.number for v in d.warning))

    def test_reject_displaced_fast_tilted_or_unindexed(self):
        w = World('ul3', profile='mixed')
        c, d = w.carts[2], w.data
        c.phase = heavy.LATCH-1
        c._pose()
        c.prepare(d)
        c.direction = 1
        q = d.joint(c.payload).qpos
        v = d.joint(c.payload).qvel
        pose, velocity = q.copy(), v.copy()
        for error in ('lateral', 'speed', 'tilt', 'clock', 'gap', 'index'):
            q[:], v[:] = pose, velocity
            c.dock.index = INDEX_RAD
            if error == 'lateral':
                q[0] += .002
            elif error == 'speed':
                v[2] -= .1
            elif error == 'tilt':
                mj.mju_quatIntegrate(q[3:], np.array([0., .01, 0.]), 1.)
            elif error == 'clock':
                mj.mju_quatIntegrate(q[3:], np.array([0., 0., pi/4]), 1.)
            elif error == 'gap':
                q[2] += .001
            else:
                c.dock.index = .26
            self.assertFalse(c.dock.alignment(c, d))
            w.step([STOP]*6)
            self.assertTrue(c.carrying and not c.head_mounted)
            self.assertEqual(c.telemetry(d)['dock_load']['status'], 'MISALIGNED')
            self.assertFalse(d.eq_active[c.latch] or w.match.seats[2].installed)
            self.assertFalse(c.dock.wrench.any())
            self.assertLess(np.linalg.norm(c.dock.wrist[:3]), 80)
        self.assertGreater(c.dock.misalignment, 11.)
        c.dock.index = INDEX_RAD
        w.step([STOP]*6)
        self.assertTrue(c.head_mounted and d.eq_active[c.latch])

    def test_boost_brake_and_spin(self):
        w, c = fixture()
        drive = self.trace(w, c, 'boost', BOOST, 600)
        self.assertGreater(abs(drive[:, 6]).max(), 1.55)
        brake = self.trace(w, c, 'space', STOP, 600)
        self.assertLess(abs(brake[-1, 6]), .02)
        spin = self.trace(w, c, 'spin', (0., 0., 1., True, False), 550)
        self.assertGreater(abs(spin[:, 11]).max(), 2.1)
        stop = self.trace(w, c, 'spin-stop', STOP, 500)
        self.assertTrue(8 < brake[:, 1].max() < 20)
        self.assertGreater(abs(stop[:, 3]).max(), .2)
        self.assertLess(np.vstack((drive, brake, spin, stop))[:, 2].max(), 3.)

    def test_physical_wall_impact_and_recovery(self):
        w, c = fixture()
        impact = self.trace(w, c, 'wall', BOOST, 760)
        contact = np.flatnonzero(impact[:, 15])
        self.assertGreater(abs(impact[contact[0]-1, 6]), 1.55)
        self.assertIn(np.argmax(impact[:, 1]), contact)
        peak = np.max(abs(impact[:, :4]), axis=0)
        self.assertTrue(np.all(peak > [45, 100, 4, .25]))
        self.assertTrue(np.all(peak < [210, 400, 40, 30]))
        recovered = self.trace(w, c, 'recovery', STOP, 850)
        self.assertLess(recovered[-1, 1], .5)
        self.assertLess(np.ptp(recovered[-100:, 0]), .05)
        self.assertAlmostEqual(c.telemetry(w.data)['dock_load']['peak_shear_n'], peak[1])

    def test_turret_reversal(self):
        w, c = fixture()
        a = self.trace(w, c, 'slew', (*STOP, False, False, -1., 1.), 450)
        b = self.trace(w, c, 'reverse', (*STOP, False, False, 1., -1.), 500)
        for trace in (a, b):
            self.assertGreater(abs(trace[:, 12]).max(), 2.5)
            self.assertGreater(abs(trace[:, 13]).max(), 1.5)
            self.assertTrue(.7 < trace[:, 2].max() < 4)
            self.assertTrue(.1 < abs(trace[:, 3]).max() < 1)

    def test_shot_and_cadence(self):
        for burst in (False, True):
            w, c = fixture()
            a = self.trace(w, c, 'burst' if burst else 'single', FIRE, 700 if burst else 250)
            shots = np.flatnonzero(np.diff(a[:, 14]) < 0)+1
            self.assertEqual(len(shots), 3 if burst else 1)
            self.assertAlmostEqual(c.launch_speed, 15.37, delta=.05)
            self.assertIsNone(c.dock.recoil)
            for tick in shots:
                self.assertTrue(20 < a[tick:tick+20, 1].max() < 40)
                self.assertTrue(.75 < a[tick:tick+20, 2].max() < 2)
            tail = self.trace(w, c, 'release', STOP, 500)
            self.assertLess(tail[-1, 1], .3)

    def test_recoil_integrates_to_projectile_momentum(self):
        w, c = fixture()
        d = w.data
        # Rebuild Jacobians at the same configuration as the bore.
        mj.mj_step1(w.model, d)
        c.launch_speed = 15.37
        c.dock.launch(c, d)
        impulse = np.zeros(6)
        old = d.qfrc_applied.copy()
        while c.dock.recoil is not None:
            c.dock.drive(c, d)
            impulse += c.dock.applied[c.dock.v:c.dock.v+6]*c.dt
            c.dock.sample(c, d)
        axis = d.xmat[c.launcher_body_id].reshape(3, 3)[:, 0]
        force = -axis*c.launch_speed*c.geometry['mass']
        point = c._station(d, c.geometry['nip_x'])-d.xpos[c.head_id]
        torque = d.xmat[c.head_id].reshape(3, 3).T @ np.cross(point, force)
        np.testing.assert_allclose(impulse, [*force, *torque], atol=1e-10)
        np.testing.assert_allclose(d.qfrc_applied, old, atol=1e-12)
