"""Independent AP214 axes, mode interlocks and the real companion transport."""
import asyncio
import os
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from aiohttp.test_utils import TestClient, TestServer
import mujoco as mj
import numpy as np

from arena import heavy_arm as kin
from arena.heavy_vr import RFU_TO_FLU
from arena.session import Room
from arena.world import World, STOP
from server import application
from tools.vr_heavy_bridge import run


class HeavyModes(unittest.TestCase):
    def setUp(self):
        self.w = World('ul1', profile='heavy', free=True)
        self.c = self.w.carts[0]

    def test_step_output_lines_and_independent_coordinates(self):
        c, d, m = self.c, self.w.data, self.w.model
        q = np.array(kin.EXPORTED)
        c.set_pose(q, c.head, 0.)
        d.qpos[c.arm_q] = c.pose
        mj.mj_forward(m, d)
        base = d.body('cart_0')
        R = base.xmat.reshape(3, 3)
        pivots = [[-190,-137,100.140], [-4.806,-125.351,53.683], [39.557,-127.875,58.985],
                  [179.338,-135.828,75.689], [173.630,-35.994,74.735],
                  [170.234,23.904,73.925], [166.555,88.794,73.047]]
        axes = [[-.05680,-.99839,0]]*2+[[.99135,-.05640,.11847], [-.11828,.00673,.99296],
                [-.05660,.99831,-.01351], [-.99840,-.05658,.00155], [.00124,-.04930,-.99878]]
        self.assertEqual([j['motor_path'] for j in c.arm['joints']],
                         [[316],[160],[131,247],[315,257],[195,0],[282,0],[253,0]])
        self.assertEqual(len(set(c.arm_q[:7])), 7)
        columns = []
        for i, joint in enumerate(c.arm['joints']):
            idx = m.dof_jntid[c.arm_v[i]]
            np.testing.assert_allclose(1000*R.T@(d.xanchor[idx]-base.xpos), pivots[i], atol=.001)
            np.testing.assert_allclose(R.T@d.xaxis[idx], axes[i], atol=1e-5)
            np.testing.assert_allclose(m.jnt_range[idx], kin.LIMITS[i])
            np.testing.assert_allclose(joint['exported_axis'], axes[i], atol=1e-5)
            # Keep the turntable and every other motor fixed.
            perturbed = q.copy()
            perturbed[i] += 1e-5
            def tool(v):
                return np.r_[kin.forward(c.arm, v), kin.frames(v)['Gripper'][1].ravel()]
            columns.append((tool(perturbed)-tool(q))/1e-5)
            self.assertGreater(np.linalg.norm(columns[-1]), .1)
        self.assertEqual(np.linalg.matrix_rank(columns, tol=1e-4), 6)

    def test_rotation_hold_wrap_reversal_home(self):
        c = self.c
        msg = dict(clutch=True, position=[0., 0., 0.], rotation=np.eye(3).tolist())
        c.vr.accept(c, msg, 0.)
        self.assertIsNone(c.vr.motion)
        c.set_control_mode('toggle')
        standby = c.pose.copy()
        start = kin.frames(standby)['Gripper'][1]
        samples = [standby[:7]]
        def advance(rot, ticks):
            for i in range(ticks):
                if i % 10 == 0:
                    msg['rotation'] = (RFU_TO_FLU.T@rot@RFU_TO_FLU).tolist()
                    c.vr.accept(c, msg, len(samples)*.002)
                c.prepare(self.w.data)
                samples.append(c.pose[:7])
        advance(np.eye(3), 10)
        for turn in (kin.rx, kin.ry, kin.rz):
            target = turn(.28)
            advance(target, 300)
            np.testing.assert_allclose(kin.frames(c.pose)['Gripper'][1], target@start, atol=1e-7)
            held = c.pose.copy()
            advance(target, 120)
            np.testing.assert_allclose(c.pose, held, atol=1e-10)
        for angle in np.linspace(.28, 3.45, 70):
            advance(kin.rz(angle), 20)
        self.assertGreater(c.vr.motion.unwrapped[-1], np.pi-1.)
        advance(kin.rz(2.), 40)
        c.set_control_mode('kb_mouse')
        self.assertTrue(c.arm_homing and c.drive_locked)
        advance(kin.rx(1.), 1400)
        self.assertFalse(c.arm_homing or c.drive_locked or c.vr.anchor)
        np.testing.assert_allclose(c.pose, standby, atol=1e-9)
        trace = np.array(samples)
        self.assertTrue(np.isfinite(trace).all())
        self.assertLessEqual(abs(np.diff(trace, axis=0)).max()*500, 3.)
        self.assertLessEqual(abs(np.diff(trace, 2, axis=0)).max()*250000, 90.)
        for values, (lo, hi) in zip(trace.T, kin.LIMITS):
            self.assertGreaterEqual(min(values), lo-1e-9)
            self.assertLessEqual(max(values), hi+1e-9)

    def test_mounted_plant_rejects_si_aim_and_shooter(self):
        c, d = self.c, self.w.data
        c.phase = kin.DURATION
        c._pose()
        for _ in range(550):
            self.w.step([STOP]*2)
        c.set_control_mode('vr_arm')
        target = c.gimbal.target.copy()
        ammunition = c.referee.ammo[c.index]
        def attack():
            c.drive(d, .7, .3, .6, True, False, True, True, 1., 1.,
                    yaw_step=.1, pitch_step=.1, frame='turret', velocity=True)
        for _ in range(100):
            attack()
            self.assertFalse(c.telemetry(d)['gimbal']['shooter_allowed'])
            self.assertEqual(c.controller.clock.command, (0., 0., 0.))
        self.assertEqual(c.gimbal.target, target)
        self.assertEqual(c.referee.ammo[c.index], ammunition)
        c.set_control_mode('kb_mouse')
        attack()
        self.assertGreater(c.controller.clock.command[0], 0.)
        self.assertNotEqual(c.gimbal.target, target)

    def test_refuse_drop(self):
        c = self.c
        c.set_control_mode('vr_arm')
        c.phase = kin.ABOVE
        c._pose()
        pose = c.pose.copy()
        with self.assertRaisesRegex(ValueError, '请先放下或锁紧模块'):
            c.set_control_mode('kb_mouse')
        self.assertEqual(c.control_mode, 'vr_arm')
        np.testing.assert_array_equal(c.pose, pose)


class Companion(unittest.IsolatedAsyncioTestCase):
    async def test_keyed_browser_keeps_red_03(self):
        async def source(args, client):
            for seq in range(42):
                yield dict(seq=seq, clutch=True, position=[0., 0., 0.],
                           rotation=kin.rz(min(.4, seq*.025)).tolist())
                await asyncio.sleep(.02)

        with tempfile.TemporaryDirectory() as folder, patch.dict(os.environ, RM_ROOM_KEY='private'):
            room = Room('ul3', folder, profile='mixed')
            async with TestClient(TestServer(application(room, key='private'))) as client, asyncio.timeout(20):
                async with client.ws_connect('/ws?key=private') as ws:
                    owner = (await ws.receive_json())['id']
                    async def until(test):
                        while True:
                            state = await ws.receive_json()
                            self.assertNotEqual(state['type'], 'error', state.get('message'))
                            if state.get('ready') and state.get('cars') and test(state['cars'][2]):
                                return state['cars'][2]
                    await until(lambda car: True)
                    await ws.send_json(dict(type='seat', i=2))
                    await until(lambda car: car['driver'] == owner)
                    args = SimpleNamespace(url=str(client.make_url('/')), seat=2, room='default',
                                           http=False, replay=None, mapper=None, gain=None)
                    with patch('tools.vr_heavy_bridge.packets', source):
                        async with asyncio.TaskGroup() as tasks:
                            bridge = tasks.create_task(run(args))
                            await asyncio.sleep(.12)
                            self.assertFalse(bridge.done())
                            await ws.send_json(dict(type='heavy_control_mode', mode='toggle'))
                            car = await until(lambda car: abs(car['drive']['arm']['tool_yaw_offset']) > .15)
                            self.assertEqual(car['driver'], owner)
                            self.assertFalse(car['drive']['gimbal']['shooter_allowed'])
                            self.assertNotEqual(room.arm_sources[2], owner)
                            self.assertTrue(room.debug_locks.status())
                    await until(lambda car: not car['drive']['arm']['vr']['connected'])
                    await ws.send_json(dict(type='heavy_control_mode', mode='kb_mouse'))
                    await until(lambda car: not car['drive']['arm']['drive_locked'])
                    self.assertEqual(room.debug_locks.status(), [])
                    self.assertEqual(room.members[owner], 2)
