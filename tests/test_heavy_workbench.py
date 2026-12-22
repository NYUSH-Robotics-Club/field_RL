"""Exercise both physical workbenches, the real RMUL ledger and projectile flight."""
from math import dist
import tempfile
import unittest

import mujoco as mj
import numpy as np

from arena import heavy, heavy_arm as kin, rmul
from arena.session import Room
from arena.world import STOP, World


def bench_pairs(world, car):
    prefix = f'cart_{car.index}_hull_'
    names = ('ArmBase', *kin.NODES, 'WristCoupler', 'ArmWrist', 'JawA', 'JawB', 'DetachHead')
    bench = world.model.geom(('red_corner', 'blue_corner')[car.team]).id
    return bench, [world.model.geom(prefix+n).id for n in names]


def clearance_mm(world, car, pair):
    bench, ids = pair
    # Independent queries on the actual contact model. Only the ungrasped
    # payload is allowed to rest on the work surface.
    gaps = [1000*mj.mj_geomDistance(world.model, world.data, i, bench, 2., None) for i in ids]
    return min(gaps[:-1]), gaps[-1]


class WorkbenchTests(unittest.TestCase):
    def test_physical_mesh_contacts(self):
        w = World('ul3', profile='mixed')
        m, d = w.model, w.data
        for car in w.heavies:
            bench, ids = bench_pairs(w, car)
            for i in ids:
                self.assertEqual(m.geom_type[i], mj.mjtGeom.mjGEOM_MESH)
                self.assertTrue(m.geom_conaffinity[i] & m.geom_contype[bench])
            # Inject the old offending pose outside the controller. A real
            # contact must reach the solver, even with the guard bypassed.
            q = kin.inverse([.205, -.365, .04], .18, -.35, kin.KEY)
            car.set_pose(q, car.head, 0.)
            d.qpos[car.arm_q] = car.pose
            mj.mj_forward(m, d)
            forearm = m.geom(f'cart_{car.index}_hull_Forearm').id
            self.assertTrue(any(set(p.geom) == {forearm, bench} and p.dist < 0 and p.efc_address >= 0
                                for p in d.contact))
            self.assertEqual(car.clearance.check(car, d, car.pose), 'workbench')

    def test_full_return_clearance(self):
        for perturb in (False, True):
            w = World('ul3', profile='mixed', free=True)
            pairs = [bench_pairs(w, car) for car in w.heavies]
            for car, sign in zip(w.heavies, (1, -1)):
                if perturb:
                    q = w.data.qpos[car.qpos_adr:car.qpos_adr+7]
                    q[:2] += [.008, -.010*sign]
                    mj.mju_quatIntegrate(q[3:], np.array([0., 0., .006*sign]), 1.)
                    car.locate(w.data)
            mj.mj_fwdKinematics(w.model, w.data)
            for car, pair in zip(w.heavies, pairs):
                self.assertGreater(clearance_mm(w, car, pair)[0], 5.)
            for direction in (1, -1):
                for car in w.heavies:
                    self.assertTrue(car.heavy_head())
                minima = np.full((2, 3), np.inf)
                for tick in range(1, heavy.DURATION+1):
                    w.step([STOP]*6)
                    for seat, (car, pair) in enumerate(zip(w.heavies, pairs)):
                        self.assertEqual(car.phase, tick if direction == 1 else heavy.DURATION-tick)
                        arm, head = clearance_mm(w, car, pair)
                        minima[seat, 0] = min(minima[seat, 0], arm)
                        if car.carrying or car.head_mounted:
                            minima[seat, 1] = min(minima[seat, 1], head)
                            if car.phase >= kin.ABOVE:
                                minima[seat, 2] = min(minima[seat, 2], head)
                        else:
                            self.assertAlmostEqual(head, 0., delta=.0001)
                self.assertTrue((minima > [5., 0., 5.]).all(), (perturb, direction, minima))

    def test_nominal_assembled_mass_and_first_moment(self):
        world = World('ul3', profile='mixed')
        model, car = world.model, world.carts[2]
        # At zero suspension travel and parked joint angles the combined
        # mass properties must match the exported CAD configuration.
        data = mj.MjData(model)
        car.phase = heavy.DURATION
        car._pose()
        car.prepare(data)
        mj.mj_forward(model, data)
        ids, root = car.body_ids, car.body_id
        mass = model.body_mass[ids].sum()
        moment = (data.xipos[ids]-data.xpos[root]).T @ model.body_mass[ids]
        spec = car.spec['chassis']
        self.assertAlmostEqual(mass, spec['mass_kg'], places=10)
        np.testing.assert_allclose(moment @ data.xmat[root].reshape(3,3)/mass,
                                   spec['com_m'], atol=1e-10, rtol=0.)

    def test_world_anchors_and_distant_rejection(self):
        world = World('ul3', profile='mixed')
        for car, sign in zip(world.heavies, (1,-1)):
            self.assertEqual(world.model.body_rootid[car.head_id], car.head_id)
            np.testing.assert_allclose(world.data.xpos[car.head_id], [-5.412*sign, 3.74*sign, .403])
            self.assertTrue(car.at_stage)
            m, d, k = world.model, world.data, car.head_id
            payload = m.body_rootid == k
            expected = car.spec['groups']['DetachHead']
            mass = m.body_mass[payload].sum()
            self.assertAlmostEqual(mass, expected['mass_kg'], places=10)
            moment = (d.xipos[payload]-d.xpos[k]).T @ m.body_mass[payload]
            np.testing.assert_allclose(moment @ d.xmat[k].reshape(3,3)/mass, expected['com_m'], atol=1e-10)
            self.assertEqual(world.match.lock_reason(car.index), 'module')
        for _ in range(450):
            world.step([(1.,0.,0.,False,False) if i in (2,5) else STOP for i in range(6)])
        for _ in range(300):
            world.step([STOP]*6)
        for car in world.heavies:
            self.assertFalse(car.heavy_head())
            self.assertIn('装配区', car.hint)
            self.assertGreater(dist(car.local_stage, car.arm['stow_m']), .5)
            np.testing.assert_allclose(world.data.xpos[car.head_id], car.stage_xyz, atol=1e-10)
        for _ in range(450):
            world.step([(-1.,0.,0.,False,False) if i in (2,5) else STOP for i in range(6)])
        for _ in range(300):
            world.step([STOP]*6)
        for car in world.heavies:
            self.assertTrue(car.heavy_head('mount'))
        for _ in range(heavy.DURATION):
            world.step([STOP]*6)
        self.assertTrue(all(c.head_mounted for c in world.heavies))

        for _ in range(450):
            world.step([(1.,0.,0.,False,False) if i in (2,5) else STOP for i in range(6)])
        for car in world.heavies:
            self.assertFalse(car.heavy_head('detach'))
            self.assertTrue(car.head_mounted)
            self.assertTrue(world.match.seats[car.index].installed)

    def test_parking_offsets_both_benches(self):
        w = World('ul3', profile='mixed', free=True)
        for car, sign in zip(w.heavies, (1, -1)):
            q = w.data.qpos[car.qpos_adr:car.qpos_adr+7]
            q[:2] += [.008, -.010*sign]
            mj.mju_quatIntegrate(q[3:], np.array([0., 0., .006*sign]), 1.)
            car.locate(w.data)
            self.assertTrue(car.heavy_head())
        for tick in range(heavy.DURATION):
            w.step([STOP]*6)
            for c in w.heavies:
                self.assertEqual(c.phase, tick+1)
                self.assertLess(abs(c.joint_rates[:7]).max(), 3.)
                self.assertLess(abs(c.joint_accel[:7]).max(), 90.)
        for c in w.heavies:
            self.assertTrue(c.head_mounted)
            self.assertLess(c.dock.wrist_peak[1], 1.5)
            self.assertLess(c.dock.misalignment, .01)
        self.assertFalse(any(x.number for x in w.data.warning))

    def test_reject_missed_bar_and_open_finger(self):
        w = World('ul3', profile='mixed')
        c = w.carts[2]
        c.phase = heavy.PICK-1
        c._pose()
        c.prepare(w.data)
        c.prepare(w.data)
        self.assertTrue(c._check_grasp(w.data))
        q = w.data.joint(c.payload).qpos
        q[1] += .009
        self.assertFalse(c._check_grasp(w.data))
        c.direction = 1
        c.prepare(w.data)
        self.assertFalse(c.carrying or w.data.eq_active[c.grasp])
        self.assertTrue(c.dock.blocked)
        w.data.qpos[c.arm_q[-1]] = 0.
        self.assertFalse(c._check_grasp(w.data))

    def test_blue_vr_latch_in_match(self):
        world = World('ul3', profile='mixed')
        car = world.carts[5]
        self.mount_vr(world, car)
        self.assertEqual(world.match.seats[5].stats, rmul.UPGRADED)
        self.assertTrue(world.match.seats[5].installed)
        self.assertIsNone(world.match.lock_reason(5))
        self.assertTrue(world.match.can_exchange(5))

    def test_match_exchange_and_hit(self):
        with tempfile.TemporaryDirectory() as folder:
            room = Room('ul3', folder, profile='mixed')
            room.load()
            room.command('driver', dict(type='_join'), 0.)
            room.command('driver', dict(type='seat',i=2), 0.)
            world = room.world
            car = world.carts[2]
            self.assertEqual(world.match.seats[2].stats, rmul.HEAVY)
            self.assertEqual(world.referee.ammo[2], 0)
            room.command('driver', dict(type='heavy_head'), 0.)
            for _ in range(heavy.DURATION):
                world.step([STOP]*6)
                self.assertEqual(car.head_mounted, world.match.seats[2].installed)
                if car.head_mounted:
                    self.assertIsNone(world.match.lock_reason(2))
                    self.assertEqual(world.match.seats[2].stats, rmul.UPGRADED)
            self.assertTrue(world.match.can_exchange(2))
            self.assertEqual(world.league.coins['red'], 200)
            room.command('driver', dict(type='exchange',seat=2,lots=1), 21.)
            self.assertEqual(world.league.coins['red'], 190)
            self.check_shot(world, 1)
            self.assertTrue(car.heavy_head('detach'))
            for _ in range(heavy.DURATION):
                world.step([STOP]*6)
            self.assertFalse(world.match.seats[2].installed)
            self.assertEqual(world.match.lock_reason(2), 'module')
            np.testing.assert_allclose(world.data.xpos[car.head_id], car.stage_xyz)

    def test_free_vr_and_hit(self):
        world = World('ul3', profile='mixed', free=True)
        car = world.carts[2]
        self.assertEqual((world.referee.ammo[2],world.referee.capacity[2]), (200,200))
        self.mount_vr(world, car)
        self.check_shot(world, 200)

    def mount_vr(self, world, car):
        car.set_control_mode("vr_arm")
        vr = car.vr
        start = car.arm['park_grip_m']
        pickup, dock = vr.seat_tip('stow'), vr.seat_tip('dock')
        for target, closed, mode in [(start,False,'stow'),(pickup,False,'stow'),
                                     (pickup,True,'carry'),(dock,True,'carry'),(dock,False,'dock'),
                                     (start,False,'dock')]:
            x,y,z = np.subtract(target,start).tolist()
            for _ in range(750):
                vr.accept(car, dict(position=[-y,x,z],clutch=True,gripper=closed), world.tick*.002)
                for _ in range(10):
                    world.step([STOP]*6)
                if vr.mode == mode and dist(vr.motion.tip,target)<1e-8:
                    break
            else:
                self.fail((mode,vr.mode,target,vr.motion.tip))
        self.assertTrue(car.head_mounted)
        car.set_control_mode("kb_mouse")
        for _ in range(200):
            if not car.arm_homing:
                break
            world.step([STOP]*6)
        self.assertFalse(car.drive_locked)

    def check_shot(self, world, count):
        # Bring a live opposing Sentry into the unobstructed west lane.
        car, opponent = world.carts[2:4]
        data = world.data
        data.qpos[opponent.qpos_adr:opponent.qpos_adr+2] = [-4.922,-.07]
        # Aim through the gap between the two parked teammates.
        car.gimbal.target['yaw'] = 0.
        car.gimbal.target['pitch'] = -.022
        for _ in range(800):
            world.step([STOP]*6)
        for _ in range(400):
            world.step([STOP, STOP, (*STOP, True, True), STOP, STOP, STOP])
            if car.launch_speed:
                break
        self.assertAlmostEqual(car.launch_speed, 15.37, delta=.05)
        self.assertTrue(car.projectiles(data))
        self.assertEqual(world.referee.ammo[2], count-1)
        self.assertEqual(world.referee.heat[2], 100.)
        for _ in range(160):
            world.step([STOP]*6)
            if world.referee.hits:
                break
        self.assertTrue(world.referee.hits)
        hit = world.referee.hits[-1]
        self.assertEqual((hit['shooter'],hit['target'],hit['projectile'],hit['damage']), (2,3,'large',200))
        self.assertFalse(any(x.number for x in data.warning))
