"""In-place articulated drive updates in the normal UL3 mixed match."""
import asyncio
import base64
import json
from pathlib import Path
import tempfile
import unittest

from aiohttp.test_utils import TestClient, TestServer
import numpy as np

from arena import cross_gimbal, heavy
from arena.cart import parse_vehicle
from arena.flash import prepare
from arena.session import Room
from server import application
from tools.rmsim_cli import build

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT/'profiles/control/ethercat.cpp'
VEHICLE = json.loads((ROOT/'profiles/import-example.json').read_bytes())


def dynamics(world):
    m = world.model
    return [a.copy() for a in (m.body_mass, m.body_subtreemass, m.body_inertia, m.jnt_stiffness,
                               m.dof_damping, m.qpos_spring, m.actuator_ctrlrange)]


class MatchHTTP(unittest.IsolatedAsyncioTestCase):
    async def test_ethercat_and_twelve_revisions_per_model(self):
        folder = Path(self.enterContext(tempfile.TemporaryDirectory()))
        src = folder/'fast.cpp'
        src.write_text(SOURCE.read_text().replace('1.f : .5f', '1.f : .85f'))
        bundled = json.loads((ROOT/'profiles/ethercat.rmcar.json').read_bytes())
        fast = await asyncio.to_thread(build, src, bundled)
        self.assertEqual(fast['vehicle'], bundled['vehicle'])
        self.assertNotEqual(fast['wasm'], bundled['wasm'])
        room = Room('ul3', folder, profile='mixed')
        key = {'key': 'test-only'}
        app = application(room, key=key['key'], max_rooms=4)
        client = await self.enterAsyncContext(TestClient(TestServer(app)))
        async with asyncio.timeout(15):
            while room.loading:
                await asyncio.sleep(.02)
        self.assertEqual((await client.get('/api/flash/status')).status, 403)
        initial = await (await client.get('/api/flash/status', params=key)).json()
        world = room.world
        original = dynamics(world)
        q, v = world.data.qpos.copy(), world.data.qvel.copy()

        async def post(seat, actor='A', expected=200, **change):
            url = '/api/flash' if change else '/api/flash/rollback'
            headers = {'X-Debugger-Id': actor, 'X-Debugger-Token': actor*32}
            response = await client.post(url, params=key, headers=headers, json=dict(seat=seat, **change))
            self.assertEqual(response.status, expected, await response.text())
            return await response.json()

        heavy_bundle = await asyncio.to_thread(build, SOURCE.with_name('heavy_ethercat.cpp'))
        self.assertEqual(heavy_bundle['vehicle'], heavy.defaults().as_dict())
        for i, profile in [(1, 'cross'), (0, 'sentry'), (2, 'heavy')]:
            bundle = heavy_bundle if i == 2 else fast
            before = initial['seats'][i]
            updated = await post(i, bundle=bundle, run_check=True)
            self.assertEqual(updated['model_key'], 'profile:'+profile)
            self.assertEqual(updated['check']['failed'], 0)
            path = f"/api/flash/controller/{i}?revision={updated['revision']}"
            self.assertEqual(await (await client.get(path, params=key)).read(), base64.b64decode(bundle['wasm']))
            await post(i+3, 'B', 409, tune={'wheel_torque_nm': 2})
            await post(i, 'B', 409)
            await post(i, expected=400, tune={'max_linear_mps': 50})
            self.assertEqual(world.tuning(i+3), before['tuning'])
            cfg = bundle['vehicle']
            self.assertEqual(world.tuning(i)['max_linear_mps'], cfg['max_linear_mps'])
            car = world.carts[i]
            mass = (world.model.body_subtreemass[[car.body_id, car.head_id]].sum()
                    if i == 2 else world.model.body_mass[car.body_id])
            self.assertAlmostEqual(mass, cfg['chassis_mass_kg'])
            if i == 2:
                self.assertEqual(updated['cad'], heavy.definition()['hash'])
                blue = await post(5, bundle=build(ROOT/'profiles/heavy-ethercat.rmcar.json'))
                self.assertEqual(blue['model_key'], 'profile:heavy')
                self.assertIsNone((await post(5))['controller'])
            for level in range(1, 12):
                rev = await post(i, tune={'spring_n_per_m': 3200+level, 'chassis_mass_kg': 12+level/10})
                self.assertEqual(rev['rollback_depth'], level+1)
                self.assertEqual(rev['controller'], updated['controller'])
            for level in reversed(range(12)):
                rev = await post(i)
                self.assertEqual(rev['rollback_depth'], level)
                if level:
                    expected = cfg['spring_n_per_m'] if level == 1 else 3199+level
                    self.assertEqual(rev['tuning']['spring_n_per_m'], expected)
            self.assertIsNone(rev['controller'])
            self.assertEqual(rev['tuning'], before['tuning'])
            self.assertIs(room.world, world)
            np.testing.assert_array_equal(world.data.qpos, q)
            np.testing.assert_array_equal(world.data.qvel, v)
            for a, b in zip(original, dynamics(world)):
                np.testing.assert_array_equal(a, b)
            await post(i, expected=400)


class MixedDrive(unittest.TestCase):
    def setUp(self):
        self.room = Room('ul3', self.enterContext(tempfile.TemporaryDirectory()), profile='mixed')
        self.addCleanup(self.room.close_vision)
        self.room.load()
        self.world = self.room.world
        for i in (0, 1):
            self.send(i, '_join')
            self.send(i, 'seat', i=i)

    def send(self, driver, op='input', **fields):
        self.room.command(str(driver), dict(type=op, **fields), self.world.tick/500)

    def step(self, ticks):
        self.room.advance(self.world.tick/500, ticks)

    def flash(self, seat, **fields):
        return self.room.flash.apply(self.room, prepare(dict(seat=seat, **fields)))

    def test_heavy_tune_during_mount_and_rollback_during_detach(self):
        w = self.world
        self.send(2, '_join')
        self.send(2, 'seat', i=2)
        for i in (0, 1, 2):
            name = 'heavy-ethercat' if i == 2 else 'ethercat'
            self.flash(i, bundle=build(ROOT/f'profiles/{name}.rmcar.json'))
        car, blue = w.carts[2], w.carts[5]
        original = dynamics(w)
        self.send(2, 'heavy_head', action='toggle')
        self.step(heavy.PICK+200)
        q, v = w.data.qpos.copy(), w.data.qvel.copy()
        tune = dict(max_linear_mps=1.2, max_angular_radps=1.8, linear_accel_mps2=2.,
                    angular_accel_radps2=3., wheel_torque_nm=.6, chassis_mass_kg=22.,
                    spring_n_per_m=5300., damping_ns_per_m=160.)
        rev = self.flash(2, tune=tune)
        self.assertEqual(rev['tuning'], tune)
        self.assertEqual((car.phase, car.state), (heavy.PICK+200, 'LIFTING'))
        np.testing.assert_array_equal(w.data.qpos, q)
        np.testing.assert_array_equal(w.data.qvel, v)
        self.assertAlmostEqual(w.model.body_subtreemass[[car.body_id, car.head_id]].sum(), 22.)
        np.testing.assert_array_equal(w.model.jnt_stiffness[car.slide_ids], 5300.)
        np.testing.assert_array_equal(w.model.dof_damping[w.model.jnt_dofadr[car.slide_ids]], 160.)
        np.testing.assert_array_equal(abs(w.model.actuator_ctrlrange[car.motors]), .6)
        # A live flash must not defeat the workbench interlock.
        self.send(2, f=5, r=-12, velocity=True)
        self.step(10)
        np.testing.assert_allclose(car.controller.clock.command, [0., 0., 0.])
        self.send(2, velocity=True, brake=True)
        self.step(heavy.DURATION-car.phase)
        self.assertEqual(car.state, 'MOUNTED')
        self.send(2, 'heavy_head', action='toggle')
        self.step(400)
        restored = self.room.flash.apply(self.room, prepare(dict(seat=2), rollback=True))
        self.assertEqual(restored['controller'], rev['controller'])
        self.assertEqual((car.phase, car.state), (heavy.DURATION-400, 'DETACHING'))
        self.assertIs(self.room.world.carts[2], car)
        self.assertEqual((blue.state, blue.config), ('STOWED', heavy.defaults()))
        for a, b in zip(original, dynamics(w)):
            np.testing.assert_array_equal(a, b)
        self.step(car.phase)
        self.assertEqual(car.state, 'STOWED')
        # Exercise the same SI targets with the arm parked.
        self.flash(2, tune=tune)
        self.send(2, f=5, r=-12, velocity=True)
        self.step(10)
        np.testing.assert_allclose(car.controller.clock.command, [.04, 0., -.06])
        self.step(300)
        np.testing.assert_allclose(car.controller.clock.command, [1.2, 0., -1.8])
        self.assertLessEqual(abs(w.data.ctrl[car.motors]).max(), .6)
        self.assertFalse(any(x.number for x in w.data.warning))

    def test_keyboard_slew_torque_and_independent_reset(self):
        w = self.world
        original = dynamics(w)
        for i in (0, 1):
            self.flash(i, tune=dict(max_linear_mps=2.2, max_angular_radps=4., linear_accel_mps2=4.,
                                    angular_accel_radps2=9., wheel_torque_nm=.25))
            self.send(i, f=1, r=1)
        self.step(10)
        s, c = w.carts[:2]
        for car, velocity in [(s, (s.vx, s.vy, s.yaw)), (c, c.command.velocity)]:
            np.testing.assert_allclose(velocity, [.08, 0., .18])
            self.assertLessEqual(abs(w.data.ctrl[car.motors]).max(), .25)
        for i in (0, 1):
            self.send(i, f=1, r=1)
        self.step(200)
        for velocity in [(s.vx, s.vy, s.yaw), c.command.velocity]:
            np.testing.assert_allclose(velocity, [1.1, 0., 2.])
        for i in (0, 1):
            w.set_vehicle(i, parse_vehicle(VEHICLE))
            self.send(i, f=5, l=5, r=-12, velocity_mode=True)
        self.step(500)
        for velocity in [(s.vx, s.vy, s.yaw), c.command.velocity]:
            np.testing.assert_allclose(velocity, [1.5/np.sqrt(2), 1.5/np.sqrt(2), -2.4])
        for i in (0, 1):
            w.set_vehicle(i, None)
        for a, b in zip(original, dynamics(w)):
            np.testing.assert_array_equal(a, b)

    def test_turret_frame_and_live_pose_survive_retuning(self):
        w = self.world
        for i in (0, 1):
            self.send(i, velocity=True, f=.25, yaw=.6)
        self.step(150)
        q, v, tick = w.data.qpos.copy(), w.data.qvel.copy(), w.tick
        for i in (0, 1):
            car = w.carts[i]
            axes, launcher, referee = car.gimbal, car.shooter, car.referee
            self.flash(i, vehicle=VEHICLE)
            self.assertIs(w.carts[i], car)
            self.assertIs(car.gimbal, axes)
            self.assertIs(car.shooter, launcher)
            self.assertIs(car.referee, referee)
            self.assertEqual(w.tick, tick)
            np.testing.assert_array_equal(w.data.qpos, q)
            np.testing.assert_array_equal(w.data.qvel, v)
            self.send(i, velocity=True, brake=True)
        self.step(1)
        for i in (0, 1):
            self.send(i, velocity=True, f=.002, frame='turret')
        angles = [w.data.qpos[car.gimbal_actuators['yaw'][2]] for car in w.carts[:2]]
        self.step(1)
        s, c = w.carts[:2]
        for yaw, velocity in zip(angles, [(s.vx, s.vy), c.command.velocity[:2]]):
            self.assertGreater(abs(yaw), .05)
            np.testing.assert_allclose(velocity, .002*np.array([np.cos(yaw), np.sin(yaw)]))

    def test_physical_speed_posture_launch_and_odin1(self):
        w = self.world
        s, c = w.carts[:2]
        self.send(1, 'exchange', seat=1, lots=1)
        for i in (0, 1):
            self.flash(i, bundle=build(ROOT/'profiles/ethercat.rmcar.json'))
        self.step(300)
        np.testing.assert_allclose(w.data.qpos[s.slides], 0., atol=.0002)
        for posture, target in [('retract', cross_gimbal.RETRACTED), ('extend', cross_gimbal.EXTENDED)]:
            for _ in range(40):
                self.send(1, velocity=True, posture=posture)
                self.step(100)
                if c.gimbal.state()['posture'] == target:
                    break
            self.assertEqual(c.gimbal.state()['posture'], target)
        speeds = []
        for speed in (.75, 1.275):
            for _ in range(10):
                for i in (0, 1):
                    self.send(i, velocity=True, f=speed)
                self.step(50)
            speeds.append([row['v'] for row in w.frame()['cars'][:2]])
        self.assertTrue(np.all(np.subtract(speeds[1], speeds[0]) > .4), speeds)
        ammo = [w.referee.ammo[i] for i in (0, 1)]
        for _ in range(20):
            for i in (0, 1):
                self.send(i, velocity=True, brake=True, fire=True, feed=True, yaw=.15, pitch=.05)
            self.step(50)
            if all(w.referee.ammo[i] < ammo[i] for i in (0, 1)):
                break
        for i, car in enumerate((s, c)):
            self.assertLess(w.referee.ammo[i], ammo[i])
            self.assertGreater(car.launch_speed, 1.)
            self.assertEqual(len(car.gimbal_actuators), 2+i)
            self.assertGreater(abs(w.data.qpos[car.gimbal_actuators['yaw'][2]]), .01)
            self.assertEqual(len(car.armor_world(w.data)), 4)
        self.send(0, velocity=True)
        self.send(0, 'navigation', seat=0, enabled=True, mode='autonomous')
        driver = self.room.navigation.driver
        self.flash(0, tune={'max_linear_mps': 1.7})
        self.step(150)
        self.assertIs(self.room.navigation.driver, driver)
        self.assertIsNotNone(driver.board)
        self.assertGreater(driver.status()['returns'], 0)
        self.send(0, velocity=True, f=.4)
        self.assertIsNone(self.room.navigation.driver)
        self.assertFalse(any(x.number for x in w.data.warning))
