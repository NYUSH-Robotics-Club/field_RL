"""Mixed wheel contact, chassis control and room integration on the desktop."""
import json
from math import atan2, cos, hypot, pi, sin
from types import SimpleNamespace
import tempfile
import unittest

from aiohttp.test_utils import TestClient, TestServer
import mujoco as mj
import numpy as np

from arena import sentry, terrain
from arena.world import PERIOD, STOP, World
from server import PROFILES, Room, application


def single(spawn=(0., 0., .010, 0.), relief=False):
    """Keep the real UL3 surfaces. Change only the starting grid at build time."""
    field = SimpleNamespace(build=terrain.build, spawns=lambda *a, **k: [spawn])
    return World('ul3', field, profile='sentry', relief=relief)


def drive(world, move, ticks):
    commands = [move] + [STOP] * (len(world.carts) - 1)
    for _ in range(ticks):
        world.step(commands)


@unittest.skipUnless(sentry.INSTALLED, 'No local Sentry assembly')
class SentryPhysics(unittest.TestCase):
    def test_settled_cad_and_six_seat_idle(self):
        spec = sentry.definition()
        for relief in (False, True):
            w = World('ul3', profile='sentry', relief=relief)
            m, d = w.model, w.data
            self.assertEqual((len(w.carts), m.nu, d.ncon), (6, 66 if w.shooter else 36, 24))
            self.assertEqual((w.spawns[0][0], w.spawns[0][1], w.spawns[0][3]), (-4.75, 2.55 if relief else 2.72, -pi/2))
            for k, v in dict(spec['chassis'], wheels=spec['wheels'], odin1=spec['odin1']).items():
                self.assertEqual(w.chassis[k], v)
            self.assertEqual([v['corner'] for v in w.chassis['wheels']], ['FR', 'FL', 'RL', 'RR'])
            if sentry.SHOOTER_INSTALLED:
                self.assertIsNotNone(w.referee)
                self.assertIn('launcher', w.chassis)
                self.assertIn('gimbal', w.chassis)
            else:
                self.assertIsNone(w.referee)
            original = w.carts[0]
            w.set_vehicle(0, None)
            self.assertIs(w.carts[0], original)
            self.assertNotIn(str(0), w.vehicles)
            for i, car in enumerate(w.carts):
                self.assertAlmostEqual(m.body_subtreemass[car.body_id], w.chassis['mass_kg'])
                self.assertAlmostEqual(d.qpos[car.qpos_adr + 2], .003 - w.chassis['ground_z_m'], delta=.0002)
                np.testing.assert_allclose(d.qpos[car.slides], 0., atol=.0001)
                for j, wheel in enumerate(spec['wheels']):
                    geom = m.geom(f'cart_{i}_tread{j}')
                    self.assertAlmostEqual(geom.size[0], wheel['radius_m'])
                    self.assertAlmostEqual(d.geom_xpos[geom.id, 2] - geom.size[0], .003, delta=.0001)
                for box in spec['boxes']:
                    geom = m.geom(f'cart_{i}_{box["name"]}')
                    self.assertTrue(geom.contype[0])
                    np.testing.assert_allclose(geom.size, box['size'])
                    self.assertGreater(d.geom_xpos[geom.id, 2] - geom.size[2], .003 + .017)
            initial = d.qpos.copy()
            drive(w, STOP, 1000)
            np.testing.assert_allclose(d.qpos, initial, atol=.0005)
            self.assertLess(np.max(np.abs(d.qvel)), .001)

    def test_mass_properties(self):
        w = single()
        for name, group in w.default['groups'].items():
            if name != 'Frame' and not name.startswith(('Wheel', 'Carrier')):
                continue
            body = w.model.body('cart_0' if name == 'Frame' else 'cart_0_' + name.lower())
            if name == 'Frame' and w.shooter:
                moving = sentry._upper_moving_mass(w.shooter, w.gimbal)
                self.assertAlmostEqual(body.mass[0] + moving, group['mass_kg'], places=6)
                continue
            self.assertAlmostEqual(body.mass[0], group['mass_kg'])
            if name in ('Wheel0', 'Wheel2'):
                np.testing.assert_allclose(body.inertia, group['spin_inertia'])
                continue
            np.testing.assert_allclose(body.ipos, group['com_m'])
            # MuJoCo diagonalizes fullinertia at compile time.
            rotation = np.empty(9)
            mj.mju_quat2Mat(rotation, body.iquat)
            r = rotation.reshape(3, 3)
            tensor = r @ np.diag(body.inertia) @ r.T
            np.testing.assert_allclose(tensor[[0, 1, 2, 0, 0, 1], [0, 1, 2, 1, 2, 2]],
                                       group['inertia_kg_m2'], atol=1e-9)

    def test_encoder_and_pivot_geometry(self):
        w = single()
        car, d, m = w.carts[0], w.data, w.model
        move = (1., 0., .5, True, False)
        drive(w, move, 180)
        q, v = d.qpos.copy(), d.qvel.copy()
        angles = car.angles.copy()
        w.step([move])
        self.assertEqual(car.gyro_z, v[car.qvel_adr + 5])
        np.testing.assert_allclose(car.wheel_rates, d.actuator_velocity[car.motors])
        telemetry = w.frame()['cars'][0]['drive']
        np.testing.assert_allclose(telemetry['angle'], angles + PERIOD * car.wheel_rates, atol=1e-6)
        np.testing.assert_allclose(telemetry['rpm'], car.wheel_rates * (30/pi), atol=.001)
        np.testing.assert_allclose(telemetry['travel'], d.qpos[car.slides], atol=1e-6)
        # With referee enabled, World.step refreshes mj_kinematics after mj_step2,
        # so d.xpos/d.xmat align with post-step d.qpos rather than pre-step q.
        q_pose = d.qpos if w.referee is not None else q
        rotation = d.xmat[car.body_id].reshape(3, 3)
        for j, wheel in enumerate(w.chassis['wheels']):
            hub = np.array(wheel['hub_m'])
            hub[2] += q_pose[car.slides[j]]
            if j in (1, 3):
                pivot = np.array(wheel['steering_pivot_xy_m'])
                theta_step1 = q[m.joint(f'cart_0_steer{j}').qposadr[0]]
                self.assertAlmostEqual(car.steer_angles[j], theta_step1)
                theta = q_pose[m.joint(f'cart_0_steer{j}').qposadr[0]]
                c, s = cos(theta), sin(theta)
                turn = np.array([[c, -s], [s, c]])
                hub[:2] = pivot + turn @ (hub[:2] - pivot)
                axis = rotation.T @ d.xaxis[m.joint(f'cart_0_spin{j}').id]
                np.testing.assert_allclose(axis[:2], turn @ wheel['spin_axis'][:2], atol=1e-8)
            else:
                self.assertEqual(car.steer_angles[j], 0.)
                np.testing.assert_allclose(m.actuator_gear[car.motors.start+j, :3], wheel['spin_axis'])
            self.assertAlmostEqual(telemetry['steer'][j], car.steer_angles[j], delta=1e-6)
            actual = d.xpos[m.body(f'cart_0_wheel{j}').id]
            np.testing.assert_allclose(rotation.T @ (actual - d.xpos[car.body_id]), hub, atol=1e-8)

    def test_motor_effort_only(self):
        w = single()
        m, d, car = w.model, w.data, w.carts[0]
        mj.mj_step1(m, d)
        q, v = d.qpos.copy(), d.qvel.copy()
        car.drive(d, 1., 0., 0., True, False)
        np.testing.assert_array_equal(d.qpos, q)
        np.testing.assert_array_equal(d.qvel, v)
        body_dofs = car.projectile_dofs[0] if car.projectile_dofs else len(d.qfrc_applied)
        np.testing.assert_array_equal(d.qfrc_applied[:body_dofs], 0.)
        np.testing.assert_array_equal(d.xfrc_applied, 0.)
        self.assertTrue(np.all(d.ctrl[car.motors] > 0))
        mj.mj_step2(m, d)
        np.testing.assert_allclose(d.actuator_force[car.motors], d.ctrl[car.motors])
        self.assertTrue(np.all(d.ctrl <= m.actuator_ctrlrange[:, 1]))

    def test_directions_speed_tiers_and_brake_override(self):
        w = single()
        for boost in (False, True):
            for x, y in ((1, 0), (0, 1), (-1, 0), (0, -1), (1, 1), (-1, 1), (-1, -1), (1, -1)):
                with self.subTest(boost=boost, x=x, y=y):
                    w.reset()
                    d = w.data
                    drive(w, (x, y, 0., boost, False), 370)
                    desired = np.array([x, y]) * ((1.8 if boost else .9) / hypot(x, y))
                    np.testing.assert_allclose(d.qvel[:2], desired, atol=.045)
                    self.assertLess(abs(d.qvel[5]), .02)
                    self.assertGreater(d.qpos[:2] @ desired, .3)
                    start = d.qpos[:2].copy()
                    drive(w, (-x, -y, 1., True, True), 425)
                    self.assertLess(np.linalg.norm(d.qpos[:2] - start), .48)
                    self.assertLess(hypot(*d.qvel[:2]), .015)
                    self.assertLess(abs(d.qvel[5]), .01)
                    self.assertGreater(d.xmat[w.carts[0].body_id, 8], .999)

    def test_short_steering_and_reverse(self):
        w = single()
        car = w.carts[0]
        drive(w, (1., 0., 0., False, False), 300)
        forward = car.steer_angles.copy()
        self.assertLess(max(abs(forward)), pi/2)
        for j in (1, 3):
            x, y, _ = w.chassis['wheels'][j]['roll_direction']
            self.assertAlmostEqual(forward[j], -atan2(y, x), delta=.01)
        self.assertTrue(np.all(car.wheel_rates > 0))
        for _ in range(450):
            w.step([(-1., 0., 0., False, False)])
            self.assertLess(max(abs(car.steer_angles-forward)), .04)
        self.assertTrue(np.all(car.wheel_rates < 0))
        w.reset()
        np.testing.assert_allclose(w.frame()['cars'][0]['drive']['angle'], 0., atol=.001)

    def test_yaw_about_chassis_origin(self):
        w = single()
        for sign in (-1, 1):
            for boost in (False, True):
                w.reset()
                drive(w, (0., 0., sign, boost, False), 500)
                car = w.carts[0]
                self.assertAlmostEqual(car.gyro_z, sign * (2.4 if boost else 1.2), delta=.02)
                self.assertLess(hypot(*w.data.qpos[:2]), .01)
                np.testing.assert_array_equal(np.sign(car.wheel_rates), np.array([1, -1, -1, 1]) * sign)
                for j, wheel in enumerate(w.chassis['wheels']):
                    x, y, _ = wheel['hub_m']
                    self.assertAlmostEqual(abs(car.wheel_rates[j]) * wheel['radius_m'],
                                           abs(car.gyro_z) * hypot(x, y), delta=.012)
                drive(w, STOP, 250)
                self.assertLess(abs(w.data.qvel[5]), .01)

    def test_center_step(self):
        for relief in (False, True):
            for yaw, move, ticks in ((pi/2, (1., 0., 0., True, False), 590),
                                     (0., (0., 1., 0., False, False), 940),
                                     (-pi/4, (-.12, .12, 0., False, False), 5000)):
                with self.subTest(relief=relief, yaw=yaw):
                    w = single((-.7, -2.25, 0., yaw), relief)
                    d, m = w.data, w.model
                    pad = m.geom('center_pad').id
                    treads = {m.geom(f'cart_0_tread{j}').id for j in range(4)}
                    crossed = set()
                    for _ in range(ticks):
                        w.step([move])
                        for contact in d.contact:
                            pair = {contact.geom1, contact.geom2}
                            self.assertTrue(pair & treads, pair)
                            if pad in pair:
                                crossed.update(pair & treads)
                    self.assertEqual(crossed, treads)
                    self.assertGreater(d.qpos[1], -1.)
                    self.assertAlmostEqual(d.qpos[2], .1515, delta=.002)
                    self.assertAlmostEqual(d.qpos[0], -.7, delta=.06)

    def test_sustained_brake_on_grade(self):
        # Drive from a level start onto an incline beginning at x = 0.7 m.
        def ramp(field, bodies, mechanisms):
            x = .7 + 2 * cos(angle) + .1 * sin(angle)
            z = 2 * sin(angle) - .1 * cos(angle)
            return mj.MjModel.from_xml_string(f"""
                <mujoco><compiler angle="radian" autolimits="true"/>
                <option timestep=".002" integrator="implicitfast"/>
                <worldbody>
                  <geom type="box" size="2 2 .1" pos="-1.3 0 -.1"/>
                  <geom type="box" size="2 2 .1" pos="{x} 0 {z}" euler="0 {-angle} 0"/>
                  {bodies}
                </worldbody>{mechanisms}</mujoco>""")

        field = SimpleNamespace(build=ramp, spawns=lambda _: [(0., 0., 0., 0.)])
        for degrees in (4, -4, 8, -8):
            with self.subTest(degrees=degrees):
                angle = degrees * pi / 180
                w = World('ul3', terrain=field, profile='sentry')
                drive(w, (1., 0., 0., False, False), 1080)
                drive(w, STOP, 220)
                start = w.data.qpos[:3].copy()
                self.assertGreater(start[0], 1.4)
                drive(w, STOP, 450)
                self.assertLess(np.linalg.norm(w.data.qpos[:3] - start), .005 * 450 * PERIOD)
                self.assertLess(np.linalg.norm(w.data.qvel[:3]), .005)

    def test_wall_impact(self):
        w = World('ul3', profile='sentry')
        d, m = w.data, w.model
        wall = m.geom('red_side').id
        deepest = None
        for _ in range(1100):
            w.step([(-1., 0., 0., True, False)] + [STOP] * 5)
            for contact in d.contact:
                if wall in contact.geom:
                    deepest = contact.dist if deepest is None else min(deepest, contact.dist)
            self.assertGreater(d.xmat[w.carts[0].body_id, 8], .99)
        self.assertIsNotNone(deepest)
        self.assertGreater(deepest, -.004)
        self.assertAlmostEqual(d.qpos[1], 4. - .290, delta=.004)
        drive(w, STOP, 500)
        self.assertLess(hypot(*d.qvel[:2]), .01)
        self.assertFalse(any(warning.number for warning in d.warning))


@unittest.skipUnless(sentry.INSTALLED, 'No local Sentry assembly')
class SentryRoom(unittest.IsolatedAsyncioTestCase):
    def test_switch_and_replay(self):
        with tempfile.TemporaryDirectory() as folder:
            room = Room('ul1', folder)
            room.load()
            room.command('driver', dict(type='_join'), 0.)

            def switch(profile):
                room.command('driver', dict(type='profile', profile=profile), 1.)
                room.load()
                self.assertEqual(room.profile, profile)
                self.assertEqual(room.members['driver'], -1)

            switch('sentry')
            self.assertIn('sentry', PROFILES)
            room.command('driver', dict(type='seat', i=0), 1.)
            room.start_record()
            room.command('driver', dict(type='input', f=1, boost=True), 1.)
            room.advance(1.1, 100)
            room.finish_record()
            last = room.world.frame()['cars'][0]['drive']
            self.assertGreater(max(last['angle']), .1)
            switch('heavy')
            self.assertIsNone(room.archive)
            self.assertEqual(room.world.chassis['name'], '重装')
            switch('sentry')
            room.replay(True)
            room.advance(2., 150)
            room.publish()
            replay = json.loads(room.packet)
            self.assertEqual(replay['cars'][0]['drive'], last)
            self.assertEqual(replay['mode'], 'replay')
            self.assertEqual(replay['chassis']['name'], '哨兵')
            room.replay(False)
            self.assertEqual(room.world.tick, 0)

    async def test_status_and_asset_allowlist(self):
        with tempfile.TemporaryDirectory() as folder:
            room = Room('ul1', folder, profile='sentry')
            room.load()
            async with TestClient(TestServer(application(room, key='local'))) as client:
                async with client.get('/api/status?key=local') as response:
                    self.assertEqual(response.status, 200)
                    status = await response.json()
                    self.assertEqual(status['profile'], 'sentry')
                    self.assertEqual(status['chassis']['name'], '哨兵')
                    self.assertEqual(status['chassis'], room.world.chassis)
                self.assertEqual((await client.get('/local-models/sentry.glb')).status, 403)
                async with client.get('/local-models/sentry.glb?key=local') as response:
                    self.assertEqual(response.content_type, 'model/gltf-binary')
                    self.assertEqual((await response.read())[:4], b'glTF')
                for filename in ('sentry-model.json', 'sentry-budget.json', 'sentry.glb.bak'):
                    self.assertEqual((await client.get('/local-models/'+filename+'?key=local')).status, 404)


if __name__ == '__main__':
    unittest.main()
