"""Acceptance for the launcher, the projectile catalogue and the referee.

The launcher follows the crosstunnel-infantry firmware, the projectiles and
the scoring follow the RoboMaster 2027 rules manual V1.0.0 (20261015).
"""
import json
import unittest

import mujoco as mj
import numpy as np

from arena import cross
from arena.cross_referee import Referee
from arena.cross_shooter import (BLOCKED, MONITORING, REVERSING, build_controller,
                                 load_spec, ramp_towards)
from arena.world import World, STOP


def feedback(controller, now_ms, feed_rpm=0., feed_current=0., wheel_rpm=0.):
    """Give the controller the feedback the firmware callback would."""
    controller.update_feedback('feed', feed_rpm, feed_current, now_ms)
    controller.update_feedback('frictionL', wheel_rpm, 0., now_ms)
    controller.update_feedback('frictionR', wheel_rpm, 0., now_ms)


@unittest.skipUnless(cross.INSTALLED and cross.SHOOTER_INSTALLED,
                     'Team-local launcher is absent')
class LauncherDefinition(unittest.TestCase):
    """The packaged definition has to match the official sources."""

    def test_projectile_catalogue(self):
        spec = load_spec()
        small = spec['projectiles']['small']
        # Table 4-1: 17 mm, 16.8 mm +/- 0.2 mm, 3.2 g +/- 0.1 g.
        self.assertAlmostEqual(small['nominal_diameter_m'], .0168)
        self.assertAlmostEqual(small['mass_kg'], .0032)
        self.assertAlmostEqual(small['diameter_tolerance_m'], .0002)
        self.assertAlmostEqual(small['mass_tolerance_kg'], .0001)
        # Table 3-5: the infantry launcher may not exceed 25 m/s.
        self.assertEqual(small['muzzle_speed_limit_mps'], 25)
        large = spec['projectiles']['large']
        # Table 4-1: 42 mm, 42.5 mm +/- 0.5 mm, 44.5 g +/- 0.5 g.
        self.assertAlmostEqual(large['nominal_diameter_m'], .0425)
        self.assertAlmostEqual(large['mass_kg'], .0445)
        self.assertAlmostEqual(large['diameter_tolerance_m'], .0005)
        # Table 3-3: the 42 mm launcher of the heavy robot.
        self.assertEqual(large['muzzle_speed_limit_mps'], 16.5)
        self.assertIn('V1.0.0', spec['rules']['manual'])

    def test_scoring_follows_the_manual(self):
        spec = load_spec()
        scoring = spec['scoring']
        # Table 5-2: a 17 mm hit costs 20, a 42 mm hit costs 200.
        self.assertEqual(scoring['damage_base'], {'small': 20, 'large': 200})
        # Table 5-1: the normal speed of the contact decides the detection.
        self.assertEqual(scoring['min_normal_speed_mps'], {'small': 12, 'large': 8})
        # 5.1.1: the smallest detection interval.
        self.assertEqual(scoring['detection_interval_ms'], {'small': 50, 'large': 200})
        # 5.1.3: the heat of one shot.
        self.assertEqual(scoring['heat_per_shot'], {'small': 10, 'large': 100})
        # Table 5-17: the hit points of the robot, one pool for the season.
        self.assertEqual(spec['robot']['hp'], 200)
        # Table 5-18: the heat limit and the cooling of the launcher.
        self.assertEqual(spec['robot']['heat_max'], 40)
        self.assertEqual(spec['robot']['heat_cooling_per_s'], 12)

    def test_armor_plates_are_the_cad_modules(self):
        """The armor modules are the CAD boxes, no new chassis geometry."""
        spec = load_spec()
        chassis = json.loads((cross.LOCAL/'cross-model.json').read_text())
        boxes = chassis['boxes']
        plates = spec['armor']['plates']
        self.assertEqual([p['name'] for p in plates], ['front', 'right', 'rear', 'left'])
        for plate in plates:
            box = boxes[plate['box']]
            axis, sign = plate['axis'], plate['sign']
            outer = box['pos'][axis] + sign*box['size'][axis]
            # The outer surface of every module sits at 292 mm.
            self.assertAlmostEqual(abs(outer), .292, places=3)
            # The module of this robot is the small one, 140 x 125 mm.
            self.assertEqual(plate['type'], 'small')
            module = spec['armor']['modules']['small']
            others = [i for i in range(3) if i != axis]
            # The CAD export stores half sizes.
            self.assertAlmostEqual(module['face_width_m'], 2*box['size'][others[0]], delta=1e-3)
            self.assertAlmostEqual(module['face_height_m'], 2*box['size'][others[1]], delta=1e-3)

    def test_launcher_is_mounted_on_the_head(self):
        """The launcher rides on the head, on the ball axis of the CAD."""
        spec = load_spec()
        gimbal = json.loads((cross.LOCAL/'cross-gimbal.json').read_text())
        head = gimbal['kinematics']['head']
        mount = gimbal['kinematics']['launcher_mount']['pos_m']
        feed = spec['feed']
        geometry = cross.launcher_geometry(spec)
        # The ball axis of the launcher lands on the ball axis of the head.
        self.assertAlmostEqual(mount[1], head['ball_axis_y_m'], places=6)
        self.assertAlmostEqual(mount[2]+feed['ball_center_z_m'], head['ball_axis_z_m'], places=6)
        # The nip sits on the CAD friction wheel plane and the muzzle on the
        # CAD muzzle, both measured from the small pitch hinge.
        self.assertAlmostEqual(mount[0]+geometry['nip_x'], head['nip_x_m'], places=6)
        self.assertAlmostEqual(mount[0]+geometry['muzzle_x'], head['muzzle_x_m'], places=6)
        self.assertGreater(geometry['muzzle_x'], geometry['nip_x'])
        # The launcher no longer stands on a deck, so no bracket is generated.
        self.assertEqual(feed['deck_z_m'], feed['frame_bottom_m'])
        self.assertEqual(list(feed['mount_x_m']), [0, 0])


@unittest.skipUnless(cross.SHOOTER_INSTALLED, 'Team-local launcher is absent')
class LauncherControlLaw(unittest.TestCase):
    """The control law is the one of the firmware."""

    def test_ramp_matches_the_firmware_helper(self):
        self.assertAlmostEqual(ramp_towards(0., 1000., 500.), 500.)
        self.assertAlmostEqual(ramp_towards(1000., 0., 500.), 500.)
        self.assertAlmostEqual(ramp_towards(1000., 2500., 500.), 1500.)
        self.assertAlmostEqual(ramp_towards(1000., 2500., 5000.), 2500.)

    def test_setpoint_ramps_and_feedback_gates_the_output(self):
        controller = build_controller()
        now = 0
        feedback(controller, now)
        controller.step(.002, now, True, True)
        self.assertGreater(controller.state()['feed_target_rpm'], 0.)
        self.assertLess(abs(controller.state()['friction1_target_rpm']),
                        controller.friction_target_rpm)
        # Without feedback the firmware zeroes the whole launcher.
        now += 1000
        controller.step(.002, now, True, True)
        self.assertTrue(controller.state()['fault'])
        self.assertEqual(controller.state()['currents'], [0, 0, 0, 0])

    def test_stall_recovery_reverses_once_then_blocks(self):
        controller = build_controller()
        now = 0
        for _ in range(20):
            now += 2
            feedback(controller, now)
            controller.step(.002, now, True, False)
        self.assertGreater(controller.state()['feed_target_rpm'], 0.)
        # A sustained current above the threshold jams the turntable.
        for _ in range(400):
            now += 2
            feedback(controller, now, feed_current=2000.)
            controller.step(.002, now, True, False)
            if controller.state()['recovery'] == REVERSING:
                break
        self.assertEqual(controller.state()['recovery'], REVERSING)
        self.assertLess(controller.state()['feed_target_rpm'], 0.)
        # The reverse window ends and the controller monitors again. A
        # second jam locks the turntable until the operator cancels.
        for _ in range(600):
            now += 2
            feedback(controller, now, feed_current=2000.)
            controller.step(.002, now, True, False)
            if controller.state()['recovery'] == BLOCKED:
                break
        self.assertEqual(controller.state()['recovery'], BLOCKED)
        self.assertTrue(controller.state()['reverse_attempted'])
        self.assertEqual(controller.state()['feed_target_rpm'], 0.)


@unittest.skipUnless(cross.SHOOTER_INSTALLED, 'Team-local launcher is absent')
class RefereeRules(unittest.TestCase):
    """The referee implements the rules of the 2027 manual."""

    def setUp(self):
        self.referee = Referee(load_spec())
        self.referee.register(0, 'small')
        self.referee.register(1, 'small')

    def test_heat_locks_the_launcher_until_it_is_cold(self):
        for shot in range(5):
            self.referee.shot(0, 'small', 20., shot*100)
        self.assertAlmostEqual(self.referee.heat[0], 50.)
        self.assertFalse(self.referee.can_fire(0))
        self.assertEqual(self.referee.snapshot(0)['lock_reason'], 'heat')
        # 5.1.3: the lock lifts when the heat reaches zero.
        for tick in range(60):
            self.referee.tick(tick*100)
        self.assertTrue(self.referee.can_fire(0))
        self.assertAlmostEqual(self.referee.heat[0], 0.)

    def test_muzzle_speed_over_the_limit_locks_the_launcher(self):
        # Table 5-3: 0 to 5 m/s over the limit locks the launcher for 15 s.
        self.referee.shot(0, 'small', 28., 0)
        self.assertFalse(self.referee.can_fire(0))
        self.assertEqual(self.referee.snapshot(0)['lock_reason'], 'speed')
        self.assertAlmostEqual(self.referee.snapshot(0)['hp'], 200.)
        self.referee.tick(15000)
        self.assertTrue(self.referee.can_fire(0))
        # 10 m/s over the limit locks the launcher for the whole match.
        self.referee.shot(0, 'small', 40., 20000)
        self.assertFalse(self.referee.can_fire(0))
        self.referee.tick(100000)
        self.assertFalse(self.referee.can_fire(0))

    def test_damage_comes_from_the_hit_point_pool(self):
        self.assertAlmostEqual(self.referee.damage(1, 'small'), 20.)
        self.assertAlmostEqual(self.referee.damage(1, 'large'), 200.)
        self.assertAlmostEqual(self.referee.hp[1], 200.)


@unittest.skipUnless(cross.INSTALLED and cross.SHOOTER_INSTALLED,
                     'Team-local launcher is absent')
class LauncherInTheRoom(unittest.TestCase):
    """The launcher runs in the training room."""

    def test_chassis_geometry_is_not_extended(self):
        """The launcher adds bodies, it does not change the chassis body."""
        w = World('ul1', profile='cross')
        m = w.model
        body = m.body('cart_0').id
        # The shell and the eight CAD boxes of the export, nothing else.
        self.assertEqual(int(m.body_geomnum[body]), 9)
        names = [mj.mj_id2name(m, mj.mjtObj.mjOBJ_GEOM, i) for i in range(m.ngeom)]
        self.assertFalse([n for n in names if n and 'armor' in n])

    def test_chain_follows_the_drive_sprocket(self):
        w = World('ul1', profile='cross', free=True)
        cart = w.carts[0]
        idle = (0., 0., 0., False, False, False, False)
        feed = (0., 0., 0., False, False, True, False)
        for _ in range(300):
            w.step([feed]+[idle]*5)
        state = cart.telemetry(w.data)['launcher']
        # The chain runs at the surface speed of the drive sprocket, which
        # the 19.2:1 gearbox turns from the rotor.
        reduction = cart.shooter_spec['motors']['feed']['reduction']
        self.assertAlmostEqual(state['chain_speed'],
                               state['feed_rpm']/reduction/60.*2*np.pi*cart.geometry['sprocket_radius'],
                               places=3)
        self.assertGreater(state['chain_speed'], 0.)
        # The feeder pushes the round from the magazine to the nip, where
        # it waits for the friction wheels.
        self.assertEqual(state['stage'], cross.NIP)

    def test_a_shot_scores_a_hit_on_the_armor(self):
        w = World('ul1', profile='cross', free=True)
        shooter, target = w.carts[0], w.carts[1]
        # The former diagonal crossed red_cap2. Keep the 3.6 m shot
        # and front face in a clear lane parallel to the north wall.
        t = target.qpos_adr
        w.data.qpos[t:t+2] = [2., 1.2]
        w.data.qpos[t+3:t+7] = [0., 0., 0., 1.]
        mj.mj_forward(w.model, w.data)
        plate = target.armor_world(w.data)[0]
        center = plate['center']
        yaw = 0.
        forward = np.array([np.cos(yaw), np.sin(yaw), 0.])
        distance = 3.6
        geo = shooter.geometry
        gimbal = shooter.gimbal_spec['kinematics']
        mount = gimbal['launcher_mount']['pos_m']
        anchor = gimbal['small_pitch_anchor_m']
        # The muzzle of the extended head in the vehicle frame.
        muzzle_x = anchor[0]+mount[0]+geo['muzzle_x']
        origin = np.array([center[0], center[1], .1388])
        origin = origin - forward*(distance+muzzle_x)
        q = shooter.qpos_adr
        w.data.qpos[q:q+3] = origin
        w.data.qpos[q+3:q+7] = [np.cos(yaw/2), 0, 0, np.sin(yaw/2)]
        w.data.qvel[shooter.qvel_adr:shooter.qvel_adr+6] = 0.
        mj.mj_forward(w.model, w.data)
        fire = (0., 0., 0., False, False, True, True)
        idle = (0., 0., 0., False, False, False, False)
        for _ in range(100):
            w.step([idle]*6)
        # Aim the head at the armour module. The muzzle rides 0.167 m above
        # the chassis origin and the projectile drops on the way, so the small
        # pitch has to look down by less than the line of sight.
        spec = load_spec()
        wheel_rpm = float(spec['control']['friction_target_rpm'])
        speed = wheel_rpm*2*np.pi/60.*geo['wheel_radius']
        small = shooter.gimbal_actuators['small'][2]
        for _ in range(8):
            for _ in range(120):
                w.step([idle]*6)
            mj.mj_forward(w.model, w.data)
            base = w.data.xmat[shooter.launcher_body_id].reshape(3, 3)
            muzzle = (w.data.xpos[shooter.launcher_body_id]
                      + base @ np.array([geo['muzzle_x'], 0., geo['ball_z']]))
            horizontal = float(np.linalg.norm((center - muzzle)[:2]))
            drop = center[2]-muzzle[2]
            # Launch angle above the horizontal for a ballistic arc.
            aim = float(np.arctan2(drop + 9.81*horizontal**2/(2.*speed**2), horizontal))
            # A positive small pitch joint angle lowers the muzzle, and the
            # firmware keeps a stored manual target, so the joint is nudged
            # through the input instead of being teleported.
            want = -aim
            error = want - float(w.data.qpos[small])
            if abs(error) < .002:
                break
            # A positive pitch input raises the muzzle; a slow rate keeps the
            # stored target close to the joint it leads.
            command = max(-.3, min(.3, -error/.02))
            for _ in range(200):
                if abs(want - float(w.data.qpos[small])) < .002:
                    break
                w.step([(0., 0., 0., False, False, False, False, 0., command, None)]
                       + [idle]*5)
        mj.mj_forward(w.model, w.data)
        self.assertEqual(shooter.gimbal.state()['posture'], 'extended')
        self.assertAlmostEqual(float(w.data.qpos[small]), -aim, delta=.004)
        # Spin up before feeding a single round. The pooled launcher can
        # otherwise send a second round before the first reaches this face.
        spin = (*idle[:6], True)
        for _ in range(500):
            w.step([spin, idle])
        initial = w.referee.ammo[0]
        for _ in range(1400):
            w.step([fire if w.referee.ammo[0] == initial else spin, idle])
            if w.referee.hits:
                break
        self.assertTrue(w.referee.hits, 'the shot did not reach the armor module')
        self.assertEqual(w.referee.ammo[0], initial-1)
        hit = w.referee.hits[-1]
        self.assertEqual(hit['plate'], 'front')
        self.assertEqual(hit['projectile'], 'small')
        # Table 5-2: a 17 mm hit costs 20 hit points whatever the speed.
        self.assertEqual(hit['damage'], 20.)
        self.assertAlmostEqual(hit['hp'], 180.)
        # Table 5-1: the normal speed has to be above 12 m/s.
        self.assertGreater(hit['speed'], 12.)
        # The launcher heated up by 10 for the shot and cools at 12/s.
        self.assertGreater(w.referee.heat[0], 0.)
        self.assertLessEqual(w.referee.heat[0], 10.)
