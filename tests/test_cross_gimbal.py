"""Acceptance for the three-axis gimbal, its definition and its control law.

The control law and the posture state machine are the ones of the
crosstunnel-infantry firmware. The geometry comes from the upper-structure
mesh of the original CAD, and the definition records what is measured and
what is assumed.
"""
import json
import unittest
from math import pi

import mujoco as mj
import numpy as np

from arena import cross
from arena import cross_gimbal as gimbal
from arena.world import World

IDLE = (0., 0., 0., False, False, False, False)


def aim(yaw=0., pitch=0., posture=None):
    """A control tuple with the gimbal inputs of the training room."""
    return (0., 0., 0., False, False, False, False, yaw, pitch, posture)


@unittest.skipUnless(cross.GIMBAL_INSTALLED, 'Team-local gimbal is absent')
class GimbalDefinition(unittest.TestCase):
    """The packaged definition has to match the firmware and the CAD."""

    def test_motors_are_the_damiao_axes_of_the_firmware(self):
        spec = gimbal.load_spec()
        motors = spec['motors']
        axes = ('yaw', 'small', 'big')
        self.assertEqual([motors[k]['model'] for k in axes],
                         ['DM4310P', 'DM4310P', 'DM4340P'])
        # CAN ids of config/damiao_motors.yaml.
        self.assertEqual([(motors[k]['can'], motors[k]['esc_id'], motors[k]['mst_id'])
                          for k in axes],
                         [('CAN2', 5, 21), ('CAN1', 1, 17), ('CAN1', 2, 18)])
        self.assertEqual([motors[k]['mode'] for k in axes], ['mit'] * 3)
        # Effort limits of legacy_gimbal.hpp, inside the MIT TMAX of each drive.
        self.assertEqual([motors[k]['effort_limit_nm'] for k in axes], [4, 1.28, 10.24])
        for axis in axes:
            self.assertLessEqual(motors[axis]['effort_limit_nm'], motors[axis]['tmax_nm'])

    def test_gains_match_the_legacy_conversion(self):
        spec = gimbal.load_spec()
        rpm = 60. / (2. * pi)
        expected = {
            'yaw': (8192. / 60., 100. * (4. / 12000.) * rpm, (4. / 12000.) * rpm, 0.,
                    50. / rpm, 4., 1000. * 4. / 12000.),
            'small': (1.2 * 8192. / 60., 170. * (4. / 25000.) * rpm,
                      .03 * (4. / 25000.) * rpm, 1.2 * (4. / 25000.) * rpm,
                      500. / rpm, 1.28, 500. * 4. / 25000.),
            'big': (8192. / 60., 250. * (32. / 25000.) * rpm, 0.,
                    5. * (32. / 25000.) * rpm, 300. / rpm, 10.24, 500. * 32. / 25000.),
        }
        keys = ('position_kp', 'velocity_kp', 'velocity_ki', 'velocity_kd',
                'velocity_limit', 'effort_limit', 'integral_limit')
        for axis, values in expected.items():
            for key, value in zip(keys, values):
                self.assertAlmostEqual(spec['gains'][axis][key], value, places=6,
                                       msg=f'{axis}.{key}')
        common = spec['gains']['common']
        self.assertEqual(common['actual_velocity_damping'], .6)
        self.assertEqual(common['position_filter_s'], .002)
        self.assertEqual(common['output_filter_s'], .002)
        self.assertEqual(common['derivative_filter_s'], .005)
        self.assertFalse(common['target_velocity_feedforward'])

    def test_posture_endpoints_are_the_board_calibration(self):
        spec = gimbal.load_spec()
        posture = spec['posture']
        # control/board/pitch_limit_calibration.hpp, modulo 16384 display codes.
        self.assertEqual(posture['small_extended_code'], 8250)
        self.assertEqual(posture['big_extended_code'], 12780)
        self.assertEqual(posture['small_retracted_code'], 5191)
        self.assertEqual(posture['big_retracted_code'], 18021)
        self.assertEqual(posture['yaw_fold_reference_code'], 1314)
        self.assertEqual(posture['yaw_alignment_offset_code'], [-50, 50])
        self.assertEqual(posture['transition_seconds'], 1.2)
        self.assertEqual(posture['path_phase_error'], .025)
        # The board never enabled the gravity model and never verified the path.
        self.assertFalse(spec['gravity']['calibrated'])
        self.assertFalse(spec['firmware_flags']['path_verified'])
        self.assertFalse(spec['firmware_flags']['commissioned'])
        self.assertFalse(spec['firmware_flags']['gravity_calibrated'])
        # The training room records the gates it bypasses instead of hiding them.
        self.assertTrue(spec['simulation']['bypass_path_verified_gate'])
        self.assertTrue(spec['simulation']['bypass_commissioning_gate'])

    def test_the_reduction_keeps_the_head_level(self):
        """Both pitch joints travel the same angle, so the head stays level."""
        spec = gimbal.load_spec()
        posture = spec['posture']
        axes = spec['axes']
        big = (posture['big_retracted_code'] - posture['big_extended_code']) * gimbal.CODE
        small = (posture['small_extended_code'] - posture['small_retracted_code']) * gimbal.CODE
        self.assertAlmostEqual(big / axes['big']['reduction'],
                               small / axes['small']['reduction'], places=6)
        # The small pitch runs against the motor coordinate, the big one with it.
        self.assertEqual(axes['small']['direction'], -1)
        self.assertEqual(axes['big']['direction'], 1)
        # The yaw feedback is the output shaft, so the ratio is one.
        self.assertEqual(axes['yaw']['reduction'], 1)
        self.assertAlmostEqual(axes['yaw']['period_rad'], 2 * pi)

    def test_the_head_geometry_is_the_measured_one(self):
        """The anchors and the head extents come from the CAD measurement."""
        spec = gimbal.load_spec()
        kin = spec['kinematics']
        big = np.array(kin['big_pitch_anchor_m'], dtype=float)
        small = np.array(kin['small_pitch_anchor_m'], dtype=float)
        # The anchors are CAD readings rounded to the millimetre, so the arm
        # length derived from them agrees with the nominal one to 0.1 mm.
        self.assertAlmostEqual(float(np.linalg.norm(small - big)), kin['arm_length_m'], delta=1e-4)
        # The small pitch hinge of the extended head rides 0.167 m above the
        # chassis origin, which is the firmware gimbal height above ground.
        self.assertAlmostEqual(small[2], .167, places=3)
        head = kin['head']
        self.assertAlmostEqual(head['muzzle_x_m'], .204, places=3)
        self.assertAlmostEqual(head['nip_x_m'], .062, places=3)
        self.assertAlmostEqual(head['ball_axis_z_m'], 0., places=6)
        self.assertAlmostEqual(head['friction_wheel_diameter_m'], .06, places=3)

    def test_assumptions_are_recorded(self):
        spec = gimbal.load_spec()
        ids = {item['id'] for item in spec['assumptions']}
        self.assertTrue({'reduction', 'fold_direction', 'turret_reference',
                         'mass', 'tunnel'} <= ids)
        for item in spec['assumptions']:
            self.assertTrue(item['text'])
            self.assertTrue(item['verify'])


@unittest.skipUnless(cross.GIMBAL_INSTALLED, 'Team-local gimbal is absent')
class GimbalControlLaw(unittest.TestCase):
    """The control law is the one of the firmware."""

    def setUp(self):
        self.controller = gimbal.build_controller()
        self.config = self.controller.c
        self.now = 0
        self.state = {axis: gimbal.raw_rad({'yaw': 1314, 'small': 8250, 'big': 12780}[axis])
                      for axis in gimbal.AXES}
        self.follow = {axis: .35 for axis in gimbal.AXES}
        self._feedback()

    def _feedback(self):
        for axis in gimbal.AXES:
            self.controller.update_feedback(axis, self.state[axis], 0., 0., self.now)

    def _tick(self, intent=None, dt=.002):
        """Advance one tick against a plant that follows the references."""
        intent = intent or gimbal.Intent()
        self.now += int(round(dt * 1000.))
        self._feedback()
        output = self.controller.step(dt, self.now, intent)
        for index, axis in enumerate(gimbal.AXES):
            target = self.controller.last_targets.position[index]
            self.state[axis] += (target - self.state[axis]) * self.follow[axis]
        return output

    def test_code_and_radian_coordinates_round_trip(self):
        for code in (0, 1314, 8250, 18021, 65535):
            self.assertAlmostEqual(gimbal.rad_code(gimbal.raw_rad(code)), code, places=6)
        self.assertAlmostEqual(gimbal.raw_rad(0), -12.5)
        self.assertAlmostEqual(gimbal.raw_rad(65535), 12.5, places=6)

    def test_the_yaw_window_uses_the_nearest_equivalent(self):
        posture = self.config.posture
        reference = posture.yaw_fold_reference
        turn = posture.yaw_turn
        # One turn away the fold reference is its own equivalent, not the base one.
        self.assertAlmostEqual(gimbal.yaw_lock(reference + turn, posture), reference + turn)
        self.assertAlmostEqual(gimbal.yaw_lock(reference + .3, posture), reference)
        self.assertAlmostEqual(gimbal.yaw_lock(reference - turn + .3, posture), reference - turn)
        # Half a turn away either neighbour is acceptable; both are equivalents.
        locked = gimbal.yaw_lock(reference + turn / 2, posture)
        self.assertAlmostEqual((locked - reference) / turn, round((locked - reference) / turn))
        self.assertTrue(gimbal.yaw_aligned(reference + .01, reference, posture))
        self.assertFalse(gimbal.yaw_aligned(reference + .05, reference, posture))

    def test_the_extended_pose_is_recognised_and_held(self):
        for _ in range(50):
            self._tick()
        state = self.controller.state()
        self.assertEqual(state['posture'], gimbal.EXTENDED)
        self.assertEqual(state['fault'], gimbal.NONE)
        self.assertTrue(state['manual'])
        self.assertTrue(state['shooter_allowed'])
        # The big pitch holds its endpoint and the small pitch its own.
        self.assertAlmostEqual(self.state['big'], self.config.posture.big_extended, places=4)
        self.assertAlmostEqual(self.state['small'], self.config.posture.small_extended, places=3)

    def test_retract_runs_the_shared_trajectory_to_the_folded_pose(self):
        for _ in range(50):
            self._tick()
        intent = gimbal.Intent(posture=gimbal.GOAL_RETRACTED)
        seen = set()
        for _ in range(4000):
            self._tick(intent)
            seen.add(self.controller.state()['posture'])
            if self.controller.state()['posture'] == gimbal.RETRACTED:
                break
        self.assertEqual(self.controller.state()['posture'], gimbal.RETRACTED)
        self.assertEqual(self.controller.state()['fault'], gimbal.NONE)
        # The firmware goes through yaw and pitch alignment before it travels.
        self.assertTrue({gimbal.ALIGN_YAW, gimbal.ALIGN_PITCH, gimbal.RETRACTING} <= seen)
        self.assertAlmostEqual(self.state['small'], self.config.posture.small_retracted, delta=.02)
        self.assertAlmostEqual(self.state['big'], self.config.posture.big_retracted, delta=.02)
        self.assertFalse(self.controller.state()['shooter_allowed'])

    def test_extend_returns_along_the_same_corridor(self):
        for _ in range(50):
            self._tick()
        for _ in range(4000):
            self._tick(gimbal.Intent(posture=gimbal.GOAL_RETRACTED))
            if self.controller.state()['posture'] == gimbal.RETRACTED:
                break
        self.assertEqual(self.controller.state()['posture'], gimbal.RETRACTED)
        for _ in range(4000):
            self._tick(gimbal.Intent(posture=gimbal.GOAL_EXTENDED))
            if self.controller.state()['posture'] == gimbal.EXTENDED:
                break
        self.assertEqual(self.controller.state()['posture'], gimbal.EXTENDED)
        self.assertEqual(self.controller.state()['fault'], gimbal.NONE)
        self.assertTrue(self.controller.state()['shooter_allowed'])

    def test_yaw_has_to_be_aligned_before_the_pitch_pair_travels(self):
        self.state['yaw'] = gimbal.raw_rad(1314) + .3
        for _ in range(50):
            self._tick()
        self.assertEqual(self.controller.state()['posture'], gimbal.EXTENDED)
        intent = gimbal.Intent(posture=gimbal.GOAL_RETRACTED)
        for _ in range(120):
            self._tick(intent)
        # The yaw is still on its way to the fold reference, so the pitch pair
        # has not moved.
        self.assertEqual(self.controller.state()['posture'], gimbal.ALIGN_YAW)
        self.assertAlmostEqual(self.state['big'], self.config.posture.big_extended, places=4)
        self.assertAlmostEqual(self.state['small'], self.config.posture.small_extended, places=3)
        for _ in range(4000):
            self._tick(intent)
            if self.controller.state()['posture'] == gimbal.RETRACTED:
                break
        self.assertEqual(self.controller.state()['posture'], gimbal.RETRACTED)

    def test_a_lagging_axis_latches_an_alignment_fault(self):
        for _ in range(50):
            self._tick()
        # The small pitch cannot follow the shared reference.
        self.follow['small'] = .02
        intent = gimbal.Intent(posture=gimbal.GOAL_RETRACTED)
        for _ in range(4000):
            self._tick(intent)
            if self.controller.state()['fault'] != gimbal.NONE:
                break
        self.assertEqual(self.controller.state()['fault'], gimbal.ALIGNMENT)
        self.assertEqual(self.controller.state()['posture'], gimbal.FAULT)
        # A fault freezes the references at the measured position.
        frozen = list(self.controller.last_targets.position)
        for _ in range(50):
            self._tick(intent)
        self.assertEqual(list(self.controller.last_targets.position), frozen)

    def test_stale_feedback_latches_a_feedback_fault(self):
        for _ in range(50):
            self._tick()
        self.now += 500
        # No feedback update, so every axis is older than the 30 ms window.
        self.controller.step(.002, self.now, gimbal.Intent())
        self.assertEqual(self.controller.state()['fault'], gimbal.FEEDBACK)
        self.assertFalse(self.controller.state()['enabled'])

    def test_the_cascade_drives_an_axis_to_its_target(self):
        controller = gimbal.AxisController()
        gains = self.config.gains['yaw']
        feedback = gimbal.MotorFeedback(online=True)
        position = velocity = 0.
        inertia = .02
        for _ in range(2000):
            feedback.position, feedback.velocity = position, velocity
            effort = controller.step(.5, 0., feedback, 0., .002, gains)
            velocity += (effort - .05 * velocity) / inertia * .002
            position += velocity * .002
        self.assertAlmostEqual(position, .5, delta=.02)
        self.assertLess(abs(velocity), .05)


@unittest.skipUnless(cross.INSTALLED and cross.SHOOTER_INSTALLED and cross.GIMBAL_INSTALLED,
                     'Team-local gimbal is absent')
class GimbalInTheRoom(unittest.TestCase):
    """The gimbal runs on the vehicle of the training room."""

    def setUp(self):
        self.world = World('ul1', profile='cross', free=True)
        self.model, self.data = self.world.model, self.world.data
        self.cart = self.world.carts[0]
        self.head = self.model.body('cart_0_head').id

    def _run(self, control, steps, until=None):
        for _ in range(steps):
            self.world.step([control] + [IDLE] * (len(self.world.carts) - 1))
            if until is not None and until():
                return True
        return False

    def _tilt(self):
        rotation = self.data.xmat[self.head].reshape(3, 3)
        return float(np.degrees(np.arctan2(-rotation[2, 0], rotation[0, 0])))

    def test_the_turret_is_a_chain_of_three_driven_joints(self):
        model = self.model
        for axis in gimbal.AXES:
            self.assertTrue(model.joint(f'cart_0_gimbal_{axis}'))
            self.assertTrue(model.actuator(f'cart_0_gimbal_{axis}'))
        # The launcher rides on the head, not on the chassis.
        launcher = model.body('cart_0_launcher')
        self.assertEqual(model.body(launcher.parentid[0]).name, 'cart_0_head')
        # The gimbal adds bodies; the chassis body keeps its nine geoms.
        self.assertEqual(int(model.body_geomnum[self.cart.body_id]), 9)

    def test_the_extended_head_holds_its_pose(self):
        self._run(IDLE, 400)
        state = self.cart.gimbal.state()
        self.assertEqual(state['posture'], gimbal.EXTENDED)
        self.assertEqual(state['fault'], gimbal.NONE)
        self.assertLess(abs(self._tilt()), 2.)
        # The head rides at the CAD height of the small pitch hinge.
        local = (self.data.xpos[self.head] - self.data.xpos[self.cart.body_id]) \
            @ self.data.xmat[self.cart.body_id].reshape(3, 3)
        self.assertAlmostEqual(float(local[2]), .167, delta=.005)

    def test_the_folded_head_stays_level_and_clears_the_corridor(self):
        self._run(IDLE, 200)
        folded = self._run(aim(posture='retract'), 4000,
                           until=lambda: self.cart.gimbal.state()['posture'] == gimbal.RETRACTED)
        self.assertTrue(folded, 'the head did not fold')
        self.assertEqual(self.cart.gimbal.state()['fault'], gimbal.NONE)
        # 找平: the head stays level along the shared trajectory.
        self.assertLess(abs(self._tilt()), 2.)
        kin = self.cart.gimbal_spec['kinematics']
        head = kin['head']
        rotation = self.data.xmat[self.head].reshape(3, 3)
        corners = [self.data.xpos[self.head] + rotation @ np.array([x, y, z])
                   for x in head['plate_x_m'] for y in (-.04, .04) for z in head['plate_z_m']]
        base = self.data.xmat[self.cart.body_id].reshape(3, 3)
        origin = self.data.xpos[self.cart.body_id]
        local = [(corner - origin) @ base for corner in corners]
        # The folded head sits below the tunnel clearance of the rules manual
        # and above the rear armor module, inside the outer face of that module.
        self.assertLess(max(corner[2] for corner in corners), .25)
        armor = self.cart.spec['boxes'][2]
        self.assertGreater(min(point[2] for point in local),
                           armor['pos'][2] + armor['size'][2])
        self.assertGreater(min(point[0] for point in local), -.292)

    def test_extend_returns_to_the_extended_head(self):
        self._run(IDLE, 200)
        self._run(aim(posture='retract'), 4000,
                  until=lambda: self.cart.gimbal.state()['posture'] == gimbal.RETRACTED)
        back = self._run(aim(posture='extend'), 4000,
                         until=lambda: self.cart.gimbal.state()['posture'] == gimbal.EXTENDED)
        self.assertTrue(back, 'the head did not extend again')
        self.assertEqual(self.cart.gimbal.state()['fault'], gimbal.NONE)
        self.assertLess(abs(self._tilt()), 2.)
        self.assertTrue(self.cart.gimbal.shooter_allowed())

    def test_the_launcher_is_gated_while_the_head_is_folded(self):
        self._run(IDLE, 200)
        self._run(aim(posture='retract'), 4000,
                  until=lambda: self.cart.gimbal.state()['posture'] == gimbal.RETRACTED)
        self.assertFalse(self.cart.gimbal.shooter_allowed())
        fire = (0., 0., 0., False, False, True, True)
        self._run(fire, 300)
        # The firmware only feeds in the extended posture, so nothing left.
        self.assertEqual(self.cart.stage, cross.MAGAZINE)
        self.assertEqual(self.world.referee.heat[0], 0.)

    def test_the_yaw_input_turns_the_turret(self):
        self._run(IDLE, 200)
        before = self.data.xmat[self.head].reshape(3, 3)[:, 0].copy()
        self._run(aim(yaw=1.), 150)
        after = self.data.xmat[self.head].reshape(3, 3)[:, 0].copy()
        turn = float(np.degrees(np.arctan2(after[1], after[0]) - np.arctan2(before[1], before[0])))
        # A positive input turns the turret counter-clockwise.
        self.assertGreater(turn, 5.)
        self.assertEqual(self.cart.gimbal.state()['posture'], gimbal.EXTENDED)
