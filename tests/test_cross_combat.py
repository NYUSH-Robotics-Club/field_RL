"""End-to-end tests of the desktop rules on the installed MuJoCo vehicle."""
import json
import math
import tempfile
import unittest

import mujoco as mj
import numpy as np

from arena import cross, terrain
from arena.session import Room
from arena.world import World, STOP, PERIOD
from server import ALLOWED
from tools.scene import PROJECT, REVISION

SPIN = (*STOP, False, True)
FEED = (*STOP, True, False)
FIRE = (*STOP, True, True)
FORWARD = (1., 0., 0., True, False)


class Lane:
    """Unobstructed lanes in the real fields, optionally with a solid test wall."""

    def __init__(self, wall=None):
        self.wall = wall

    def spawns(self, field):
        if field == 'ul1':
            return [(-2.19, 1.2, 0., 0.), (2.19, 1.2, 0., math.pi)]
        spawns = terrain.spawns(field)
        spawns[0] = (-5.0, -1.95, 0., 0.)
        # Reverse index order so iteration order cannot decide the hit.
        spawns[3] = (1.05, -1.95, 0., math.pi)
        spawns[4] = (.15, -1.95, 0., math.pi)
        return spawns

    def build(self, field, bodies, **options):
        if self.wall is not None:
            z, h = (.31, .07) if self.wall < -1.5 else (.24, .14)
            bodies += (f'<geom name="test_wall" type="box" pos="{self.wall} 1.2 {z}" '
                       f'size=".003 .2 {h}"/>')
        return terrain.build(field, bodies, **options)


def advance(world, steps, first=STOP):
    controls = [first] + [STOP]*(len(world.carts)-1)
    for _ in range(steps):
        world.step(controls)


def place(world, seat, x, y, floor=0.):
    cart = world.carts[seat]
    q, v = cart.qpos_adr, cart.qvel_adr
    world.data.qpos[q:q+7] = (x, y, floor+.135, 1., 0., 0., 0.)
    world.data.qvel[v:v+6] = 0.
    mj.mj_forward(world.model, world.data)


def incoming(world, shooter, target, *, speed=20., offset=0.):
    """Set initial conditions for a single integrated impact near the front face."""
    car = world.carts[shooter]
    plate = world.carts[target].armor_world(world.data)[0]
    index = car.ball_stage.index(cross.MAGAZINE)
    q, v = car.projectile_qpos[index], car.projectile_dofs[index]
    car.ball_stage[index] = cross.FLIGHT
    world.data.qpos[q:q+3] = plate['face'] + .01*plate['normal'] + offset*plate['tangent']
    world.data.qvel[v:v+3] = -speed*plate['normal']


@unittest.skipUnless(cross.INSTALLED and cross.SHOOTER_INSTALLED and cross.GIMBAL_INSTALLED,
                     'Team-local articulated car is absent')
class CrossCombat(unittest.TestCase):
    def single(self, world, *, pitch_steps=0):
        if pitch_steps:
            advance(world, pitch_steps, (*STOP, False, False, 0., -0.5, None))
        advance(world, 500, SPIN)
        before = world.referee.ammo[0]
        for _ in range(80):
            advance(world, 1, FIRE)
            if world.referee.ammo[0] != before:
                break
        self.assertEqual(world.referee.ammo[0], before-1)

    def test_wall_occlusion_first_segment_and_match_timestamp(self):
        # A thin wall only 21 mm ahead of the muzzle is inside the launch step.
        for wall in (-1.995, 0., None):
            with self.subTest(wall=wall):
                w = World('ul1', terrain=Lane(wall), profile='cross', free=True)
                self.single(w, pitch_steps=20)
                c = w.carts[0]
                if wall == -1.995:
                    self.assertEqual(c.stage, cross.MAGAZINE)
                else:
                    self.assertEqual(c.stage, cross.FLIGHT)
                    self.assertAlmostEqual(c.flight_age[0], PERIOD)
                    self.assertGreater(c.flight_distance[0], .035)
                for step in range(140):
                    if c.stage != cross.FLIGHT:
                        break
                    advance(w, 1, SPIN)
                self.assertEqual(c.stage, cross.MAGAZINE)
                self.assertEqual(c.projectiles(w.data), [])
                if wall is not None:
                    self.assertLess(step, 60)
                    self.assertEqual(w.referee.hits, [])
                    self.assertEqual(w.referee.hp[1], 200.)
                else:
                    self.assertEqual(w.referee.hp[1], 180.)
                    hit, = w.referee.hits
                    self.assertTrue(hit['effective'])
                    self.assertAlmostEqual(hit['t'], w.frame()['t'], delta=.005)

    @unittest.skipUnless((PROJECT/'.cache'/(REVISION+'.zip')).is_file(), 'UC reference not cached')
    def test_uc_invisible_floor_stops_flight_without_becoming_visible(self):
        w = World('uc', profile='cross', free=True)
        hidden = w.referee.hidden_solids
        self.assertGreater(len(hidden), 0)
        np.testing.assert_array_equal(w.model.geom_group[hidden], 0)
        c = w.carts[0]
        # Drop a simulated round just ahead of the car on the banked deck.
        x, y, z, _ = w.spawns[0]
        q, v = c.projectile_qpos[0], c.projectile_dofs[0]
        w.data.qpos[q:q+3] = (x+.45, y, z+.02)
        w.data.qvel[v:v+3] = (0., 0., -20.)
        c.ball_stage[0] = cross.FLIGHT
        advance(w, 1)
        self.assertEqual(c.stage, cross.MAGAZINE)
        np.testing.assert_array_equal(w.model.geom_rgba[hidden, 3], 0.)

    def test_no_piercing_and_posthumous_hit(self):
        w = World('ul3', terrain=Lane(), profile='cross', free=True)
        self.single(w)
        self.assertEqual(w.carts[0].stage, cross.FLIGHT)
        w.referee.hp[0] = 0.
        advance(w, 180)
        self.assertEqual([event['target'] for event in w.referee.hits], [4])
        self.assertEqual((w.referee.hp[4], w.referee.hp[3]), (180., 200.))
        self.assertEqual(w.carts[0].stage, cross.MAGAZINE)

    def test_module_interval_friendly_fire_and_relative_velocity(self):
        w = World('ul3', profile='cross', free=True)
        ref = w.referee
        incoming(w, 0, 1)
        advance(w, 1)
        self.assertEqual(ref.hits, [])
        self.assertEqual(w.carts[0].stage, cross.MAGAZINE)
        ref.friendly_fire = True
        incoming(w, 0, 1)
        advance(w, 1)
        self.assertEqual(ref.hp[1], 180.)
        incoming(w, 0, 3)
        incoming(w, 1, 3)
        advance(w, 1)
        self.assertEqual(ref.hp[3], 180.)
        advance(w, 23)
        incoming(w, 2, 3)
        advance(w, 1)
        self.assertEqual(ref.hp[3], 180.)
        incoming(w, 2, 3)
        advance(w, 1)
        self.assertEqual(ref.hp[3], 160.)
        # A retreating plate takes the relative normal speed below threshold.
        target = w.carts[4]
        v = target.qvel_adr
        normal = target.armor_world(w.data)[0]['normal']
        w.data.qvel[v:v+3] = -normal
        incoming(w, 0, 4, speed=12.5)
        advance(w, 1)
        self.assertEqual(ref.hp[4], 200.)
        self.assertEqual(w.carts[0].stage, cross.MAGAZINE)
        # Positive local yaw moves the +Y end of the front plate inward.
        target = w.carts[5]
        w.data.qvel[target.qvel_adr+5] = 5.
        incoming(w, 0, 5, speed=12.15, offset=.06)
        advance(w, 1)
        self.assertEqual(ref.hp[5], 200.)

    def test_rate_pool_heat_cooling_and_ammo(self):
        w = World('ul3', profile='cross', free=True)
        c, ref = w.carts[0], w.referee
        self.assertEqual(len(c.projectile_bodies), 16)
        self.assertEqual(w.frame()['cars'][0]['projectiles'], [])
        times, speeds, peak = [], [], 0
        for _ in range(500):
            before = ref.ammo[0]
            advance(w, 1, FIRE)
            if ref.ammo[0] != before:
                times.append(w.tick*PERIOD)
                car = w.frame()['cars'][0]
                launcher = car['drive']['launcher']
                speeds.append(launcher['launch_speed'])
                self.assertEqual(launcher['ammo'], before-1)
                self.assertEqual(launcher['ammo_max'], 500)
                self.assertEqual(launcher['in_flight'], len(car['projectiles']))
                peak = max(peak, launcher['in_flight'])
            if 0 in ref.locks:
                break
        self.assertGreaterEqual(len(times), 5)
        self.assertGreaterEqual(peak, 2)
        self.assertGreaterEqual(min(speeds), 21.)
        self.assertTrue(all(.08 <= dt <= .14 for dt in np.diff(times)))
        self.assertGreater(ref.heat[0], 40.)
        self.assertEqual(ref.snapshot(0)['lock_reason'], 'heat')
        heat, ammo = ref.heat[0], ref.ammo[0]
        advance(w, 500, FIRE)
        self.assertAlmostEqual(ref.heat[0], heat-12.)
        self.assertEqual(ref.ammo[0], ammo)
        for _ in range(1600):
            advance(w, 1, SPIN)
            if ref.can_fire(0):
                break
        self.assertTrue(ref.can_fire(0))
        self.assertEqual(ref.heat[0], 0.)
        ref.ammo[0] = 1
        advance(w, 250, FIRE)
        self.assertEqual(ref.ammo[0], 0)
        self.assertFalse(ref.can_fire(0))
        self.assertTrue(0. < ref.heat[0] <= 10.)

    def test_measured_speed_and_moving_muzzle(self):
        w = World('ul1', profile='cross', free=True)
        c = w.carts[0]
        # 8800 rpm => ~27.6 m/s (+2.6 m/s over 25 m/s limit => 15 s Table 5-3 lock).
        c.shooter.friction_target_rpm = 8800.
        advance(w, 500, SPIN)
        moving = (*FORWARD, False, True)
        advance(w, 200, moving)
        for _ in range(20):
            advance(w, 1, (*FORWARD, True, True))
            if c.stage == cross.FLIGHT:
                break
        self.assertEqual(c.stage, cross.FLIGHT)
        state = c.shooter.state()
        rpm = (abs(state['friction1_rpm']) + abs(state['friction2_rpm']))/2
        self.assertAlmostEqual(c.launch_speed, rpm*2*math.pi*.03/60, places=8)
        self.assertGreater(c.launch_speed, 25.)
        self.assertLess(c.launch_speed, 30.)
        v = c.projectile_dofs[0]
        axis = w.data.xmat[c.launcher_body_id].reshape(3, 3)[:, 0]
        self.assertGreater(w.data.qvel[v:v+3] @ axis, c.launch_speed+.5)
        self.assertEqual(w.referee.snapshot(0)['lock_reason'], 'speed')
        self.assertEqual(w.referee.locks[0]['until_ms'], w.tick*2+15000)

    def test_release_retract_and_single_integration(self):
        w = World('ul1', profile='cross', free=True)
        c = w.carts[0]
        advance(w, 120, FEED)
        self.assertEqual(c.stage, cross.NIP)
        # Stop one tick before the measured speed crosses the release gate.
        v = [c.shooter_actuators[k][1] for k in ('frictionL','frictionR')]
        for _ in range(150):
            advance(w, 1, SPIN)
            if np.mean(abs(w.data.qvel[v]))*60/(2*math.pi) >= c.geometry['fire_speed_rpm']:
                break
        self.assertEqual(c.stage, cross.NIP)
        self.assertTrue(c.shooter.enabled)
        advance(w, 1, FEED)
        self.assertGreater(abs(c.shooter.friction1.speed), c.geometry['fire_speed_rpm'])
        self.assertEqual(c.stage, cross.NIP)
        advance(w, 1, (*FIRE, 0., 0., 'retract'))
        self.assertFalse(c.gimbal.shooter_allowed())
        self.assertEqual(w.referee.ammo[0], 500)
        self.assertEqual(c.stage, cross.NIP)
        w.referee = None
        before = w.data.time
        advance(w, 10)
        self.assertAlmostEqual(w.data.time-before, 10*PERIOD)

    def test_death_disables_controls_and_cancels_zone_hold(self):
        w = World('ul3', profile='cross', free=True)
        place(w, 3, 0., 0., .01)
        advance(w, 100)
        self.assertEqual(w.league.zones[1]['active'], ['blue'])
        ref, c = w.referee, w.carts[3]
        ref.hp[3] = 20.
        incoming(w, 0, 3)
        advance(w, 1)
        self.assertEqual(ref.hp[3], 0.)
        self.assertEqual(ref.snapshot(3)['respawn_s'], 5.)
        controls = [STOP]*6
        controls[3] = (*FORWARD, True, True, 1., 1., 'retract')
        for _ in range(500):
            w.step(controls)
        self.assertLess(w.frame()['cars'][3]['v'], .02)
        np.testing.assert_array_equal(w.data.ctrl[c.motors], 0.)
        for actuator, *_ in (*c.gimbal_actuators.values(), *c.shooter_actuators.values()):
            self.assertEqual(w.data.ctrl[actuator], 0.)
        self.assertEqual(c.stage, cross.MAGAZINE)
        self.assertEqual(ref.ammo[3], 500)
        self.assertEqual(w.league.zones[1]['active'], [])
        self.assertEqual(w.league.zones[1]['blue'], 0)
        incoming(w, 1, 3)
        advance(w, 1)
        self.assertEqual(len(ref.hits), 1)
        self.assertEqual(w.carts[1].stage, cross.MAGAZINE)

    def test_full_respawn_window_and_return_to_drive(self):
        w = World('ul1', profile='cross', free=True)
        advance(w, 100)
        w.referee.hp[1] = 20.
        incoming(w, 0, 1)
        advance(w, 1)
        for _ in range(2499):
            w.step([STOP, (*FORWARD, True, True)])
        self.assertEqual(w.referee.snapshot(1)['respawn_s'], .002)
        self.assertLess(w.frame()['cars'][1]['v'], .02)
        advance(w, 1)
        self.assertEqual(w.referee.hp[1], 200.)
        for _ in range(200):
            w.step([STOP, (*FORWARD, True, True)])
        self.assertLess(w.referee.ammo[1], 500)
        self.assertGreater(w.frame()['cars'][1]['v'], .4)

    def test_respawn_and_ul1_victory(self):
        w = World('ul1', profile='cross', free=True)
        ref = w.referee
        ref.respawn_delay_s = .2
        ref.shot(1, 'small', 28., 0)
        ref.hp[1] = 20.
        incoming(w, 0, 1)
        advance(w, 100)
        self.assertAlmostEqual(ref.snapshot(1)['respawn_s'], .002)
        self.assertEqual(ref.hp[1], 0.)
        advance(w, 1)
        self.assertEqual((ref.hp[1], ref.ammo[1], ref.heat[1]), (200., 500, 0.))
        self.assertTrue(ref.can_fire(1))
        self.assertFalse(w.ended)
        w.free = False
        w.reset()
        self.assertEqual(ref.ammo[1], 200)
        ref.hp[1] = 20.
        incoming(w, 0, 1)
        advance(w, 5)
        self.assertEqual(w.tick, 1)
        self.assertTrue(w.ended)
        self.assertEqual(w.frame()['winner'], 'red')
        for hp, winner in ((180., 'blue'), (200., None)):
            w.reset()
            ref.hp[0] = hp
            w.tick = w.duration*500 - 1
            advance(w, 1)
            self.assertTrue(w.ended)
            self.assertEqual(w.frame()['winner'], winner)

    def test_chassis_power_under_load(self):
        w = World('ul1', profile='cross', free=True)
        c = w.carts[0]
        self.assertEqual(w.power_buffer_j[0], 60.)
        # A viscous towing load keeps the chassis doing work at full throttle.
        # Compute power independently from the actual solved actuator forces.
        energy, limited = 60., 0
        for _ in range(2100):
            w.data.xfrc_applied[c.body_id, :2] = -200.*w.data.qvel[c.qvel_adr:c.qvel_adr+2]
            advance(w, 1, FORWARD)
            tau = w.data.actuator_force[c.motors]
            omega = w.data.actuator_velocity[c.motors]
            watts = 3. + sum(abs(tau*omega)/.85 + .08*tau**2)
            self.assertAlmostEqual(w.power_w[0], watts)
            energy = min(60., max(0., energy + (45.-watts)*PERIOD))
            self.assertAlmostEqual(w.power_buffer_j[0], energy)
            if w.power_limited[0]:
                limited += 1
                self.assertLess(np.linalg.norm(tau), np.linalg.norm(c.command.torques))
        self.assertGreater(limited, 100)
        self.assertLess(energy, 2.)
        self.assertEqual(w.power_buffer_j[1], 60.)
        w.power_buffer_j[0] = 0.
        advance(w, 1, FORWARD)
        self.assertLessEqual(w.power_w[0], 45.000001)
        w.data.xfrc_applied[c.body_id] = 0.
        advance(w, 500)
        self.assertGreater(w.power_buffer_j[0], 25.)

    def test_ul3_tunnel_contacts_camera_and_redeployment(self):
        w = World('ul3', profile='cross', free=True)
        c, m = w.carts[0], w.model
        bridge = m.geom('red_bridge').id
        passage = m.geom('red_passage').id
        self.assertAlmostEqual(m.geom_pos[bridge, 2]-m.geom_size[bridge, 2]
                               -m.geom_pos[passage, 2]-m.geom_size[passage, 2], .2495)
        self.assertEqual(m.cam_bodyid[m.camera(c.camera_name).id], m.body('cart_0_head').id)
        self.assertEqual(w.chassis['total_mass_kg'], m.body_subtreemass[c.body_id])
        for part in ('turntable', 'yaw_post', 'arm', 'head_plate', 'barrel', 'frame_floor'):
            geom = m.geom('cart_0_'+part).id
            self.assertEqual((m.geom_group[geom], m.geom_contype[geom], m.geom_conaffinity[geom]), (0, 1, 1))
        for part in ('feeder', 'idler', 'frictionL', 'frictionR', 'ball15', 'link15'):
            geom = m.geom('cart_0_'+part).id
            self.assertEqual((m.geom_group[geom], m.geom_contype[geom], m.geom_conaffinity[geom]), (3, 0, 0))

        def drive():
            contacts = set()
            for _ in range(1100):
                advance(w, 1, FORWARD)
                for a, b in w.data.contact.geom:
                    if bridge in (a, b):
                        contacts.add(m.geom(int(b if a == bridge else a)).name)
                if w.data.qpos[c.qpos_adr] > -1.9:
                    break
            return contacts

        place(w, 0, -3.15, 3.46, .0005)
        advance(w, 200)
        self.assertEqual(c.gimbal.state()['posture'], 'extended')
        self.assertTrue(drive() & {'cart_0_barrel', 'cart_0_head_plate', 'cart_0_frame_floor'})
        self.assertLess(w.data.qpos[c.qpos_adr], -2.5)
        w.reset()
        place(w, 0, -3.15, 3.46, .0005)
        advance(w, 1000, (*FEED, 0., 0., 'retract'))
        self.assertEqual(c.gimbal.state()['posture'], 'retracted')
        self.assertEqual(drive(), set())
        self.assertGreater(w.data.qpos[c.qpos_adr]-.292, -2.325)
        advance(w, 200)
        advance(w, 1000, (*STOP, False, False, 0., 0., 'extend'))
        self.assertEqual(c.gimbal.state()['posture'], 'extended')
        self.assertTrue(c.gimbal.shooter_allowed())
        advance(w, 150, FIRE)
        self.assertLess(w.referee.ammo[0], 500)
        joints = c.telemetry(w.data)['gimbal']['joints']
        for name, (_, _, q) in c.gimbal_actuators.items():
            self.assertEqual(joints[name], round(float(w.data.qpos[q]), 5))

    def test_team_training_controls(self):
        self.assertTrue({'targetMode', 'revive', 'heatMode'} <= ALLOWED)
        with tempfile.TemporaryDirectory() as directory:
            room = Room('ul1', directory, profile='cross')
            room.load()
            room.command('host', dict(type='_join'), 0.)
            room.command('host', dict(type='seat', i=0), 0.)
            room.command('guest', dict(type='_join'), 0.)
            with self.assertRaises(ValueError):
                room.command('host', dict(type='revive'), 0.)
            with self.assertRaises(ValueError):
                room.command('host', dict(type='heatMode', value='practice'), 0.)
            room.command('host', dict(type='timing', timing='free'), 0.)
            w = room.world
            self.assertEqual(w.frame()['targetMode'], 'static')
            self.assertEqual(w.frame()['heatMode'], 'standard')
            # Verify one-shot yaw_step is consumed once without sticky drift.
            room.command('host', dict(type='input', yaw_step=0.04, pitch_step=-0.02), 1.)
            room.advance(1.01, 8)
            self.assertEqual(room.step_deltas, {})
            origin = w.carts[0].gimbal_axes['yaw']['origin']
            self.assertAlmostEqual(w.carts[0].gimbal.last_targets.position[0] - origin, 0.04, delta=0.002)
            room.advance(1.4, 200)
            yaw_settled = w.carts[0].telemetry(w.data)['gimbal']['joints']['yaw']
            self.assertAlmostEqual(yaw_settled, 0.04, delta=0.005)
            room.advance(1.6, 100)
            yaw_later = w.carts[0].telemetry(w.data)['gimbal']['joints']['yaw']
            self.assertAlmostEqual(yaw_later, yaw_settled, delta=0.002)
            room.command('host', dict(type='heatMode', value='practice'), 1.1)
            self.assertEqual(w.frame()['heatMode'], 'practice')
            self.assertEqual(w.referee.snapshot(0)['heat_max'], 400.)
            with self.assertRaises(ValueError):
                room.command('guest', dict(type='heatMode', value='spin'), 0.)
            room.command('guest', dict(type='heatMode', value='standard'), 0.)
            self.assertEqual(w.frame()['heatMode'], 'standard')
            for mode, key in (('patrol', 'v'), ('spin', 'w')):
                room.command('guest', dict(type='targetMode', value=mode), 0.)
                room.advance(1., 300)
                room.publish()
                packet = json.loads(room.packet)
                self.assertEqual(packet['targetMode'], mode)
                self.assertGreater(packet['cars'][1][key], .3)
                self.assertLess(abs(packet['cars'][0][key]), .02)
            room.command('guest', dict(type='seat', i=1), 1.)
            room.advance(2., 400)
            self.assertLess(abs(w.frame()['cars'][1]['w']), .02)
            w.referee.hp[0] = 0.
            w.referee.ammo[1] = 0
            room.command('guest', dict(type='revive'), 2.)
            for i in range(2):
                self.assertEqual(w.referee.hp[i], 200.)
                self.assertEqual(w.referee.ammo[i], 500)

    def test_turret_frame_driving_and_spin_stabilization(self):
        def world_yaw(q):
            qw, qx, qy, qz = q
            return math.atan2(2*(qw*qz + qx*qy), 1 - 2*(qy*qy + qz*qz))

        w = World('ul1', profile='cross', free=True)
        c = w.carts[0]
        place(w, 0, 0., 0.)
        # Turn turret +90 deg CCW (toward world +Y) then drive W in turret frame.
        for _ in range(300):
            advance(w, 1, (*STOP, False, False, 1.0, 0., None))
            if c.telemetry(w.data)['gimbal']['joints']['yaw'] >= math.pi/2:
                break
        advance(w, 100)
        p0 = w.data.qpos[c.qpos_adr:c.qpos_adr+2].copy()
        advance(w, 400, (1., 0., 0., False, False, False, False, 0., 0., None, 0., 0., 'turret'))
        dp = w.data.qpos[c.qpos_adr:c.qpos_adr+2] - p0
        self.assertGreater(dp[1], 0.25)
        self.assertLess(abs(dp[0]), 0.08)

        # Spinning the chassis (Q) while pressing W in turret frame keeps world aim steady
        # and translates predominantly along the initial turret heading (+X).
        w.reset()
        place(w, 0, 0., 0.)
        advance(w, 50)
        p0 = w.data.qpos[c.qpos_adr:c.qpos_adr+2].copy()
        ch0 = world_yaw(w.data.qpos[c.qpos_adr+3:c.qpos_adr+7])
        aim0 = ch0 + c.telemetry(w.data)['gimbal']['joints']['yaw']
        advance(w, 750, (1., 0., 1., False, False, False, False, 0., 0., None, 0., 0., 'turret'))
        dp = w.data.qpos[c.qpos_adr:c.qpos_adr+2] - p0
        ch1 = world_yaw(w.data.qpos[c.qpos_adr+3:c.qpos_adr+7])
        aim1 = ch1 + c.telemetry(w.data)['gimbal']['joints']['yaw']
        aim_drift = abs((aim1 - aim0 + math.pi) % (2*math.pi) - math.pi)
        self.assertGreater(abs(ch1 - ch0), 0.4)
        self.assertLess(aim_drift, 0.08)
        self.assertGreater(dp[0], 0.25)
        self.assertLess(abs(dp[1]), 0.12)
