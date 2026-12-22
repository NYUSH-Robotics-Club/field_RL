"""Calibrated-arm and seat tests. Never launch a tracker or touch live rooms."""
import asyncio
import os
import json
from itertools import product
from math import acos, atan2, cos, dist, hypot, pi, sin
from pathlib import Path
import struct
import tempfile
import time
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from aiohttp import web
from aiohttp.test_utils import TestClient, TestServer
import numpy as np

from arena import heavy
from arena.heavy_arm import forward, project, solve, workspace
from arena.heavy_vr import decode, relative_angles
from arena.session import Room
from arena.world import World, STOP
from server import application
from tools.vr_heavy_bridge import gained, mapper_packet, replay_packet, run

CAPTURE = Path(os.environ.get('HEAVY_VR_CAPTURE', ''))
I = [[1, 0, 0], [0, 1, 0], [0, 0, 1]]


def hand(pitch, yaw):
    c, s = cos(yaw), sin(yaw)
    u, v = cos(pitch), sin(pitch)
    return [[c, -s*u, s*v], [s, c*u, -c*v], [0, v, u]]


def records():
    if CAPTURE.is_file():
        with CAPTURE.open() as stream:
            for line in stream:
                row = json.loads(line)
                if row['topic'] == 'teleop_target':
                    yield row
    else:
        for i in range(180):
            yield dict(topic='teleop_target', received_unix=i/72, data=dict(
                schema_version='embodied.teleop_target/v1', seq=i, timestamp=i/72,
                gate_open=True, tracking_valid=True, gripper=-1, session_id='fixture',
                position=[.1, .1+i/2000, .2], rotation=I, source_metadata=dict(
                    calibration_valid=True, calibration_revision='one', raw_position=[.1, .2, .3])))


class RigidWorkspace(unittest.TestCase):
    def test_workbench_wall_top_and_wrist_sweeps(self):
        from arena import heavy_arm as kin
        from arena.heavy_vr import RFU_TO_FLU
        from tests.test_heavy_workbench import bench_pairs, clearance_mm
        w = World('ul3', profile='mixed', free=True)
        cars = w.heavies
        pairs = [bench_pairs(w, car) for car in cars]
        for car in cars:
            car.set_control_mode('vr_arm')
        start, via = np.array(cars[0].arm['workspace']['paths']['stow'][:2])
        low = np.inf

        def send(point, rotation, ticks):
            nonlocal low
            x, y, z = (point-start).tolist()
            packet = dict(clutch=True, position=[-y, x, z],
                          rotation=(RFU_TO_FLU.T@rotation@RFU_TO_FLU).tolist())
            for i in range(ticks):
                if i % 10 == 0:
                    for car in cars:
                        car.vr.accept(car, packet, w.tick*.002)
                w.step([STOP]*6)
                for car, pair in zip(cars, pairs):
                    low = min(low, clearance_mm(w, car, pair)[0])

        send(start, I, 40)
        for target in ([0., -.37, .18], [-.12, -.47, .265]):
            send(target, I, 300)
            for car in cars:
                arm = car.telemetry(w.data)['arm']
                self.assertTrue(arm['workspace_clamped'])
                self.assertEqual(arm['clamp_reason'], 'workbench')
                if target[0] == 0.:
                    self.assertGreater(arm['reference_m'][0], .165)  # stopped before box limit
                    self.assertLess(arm['reference_m'][0], .20)
            send(start, I, 300)
        box = cars[0].arm['workspace']['cells']['stow'][0]
        for corner in product(*zip(box['low'], box['high'])):
            send(corner, I, 200)
        for point in (start, .3*start+.7*via):
            send(point, I, 900)
            for turn in (kin.rx, kin.ry, kin.rz):
                for angle in (.65, -.65, 0.):
                    send(point, turn(angle), 380)
                    if angle:
                        for car in cars:
                            self.assertGreater(max(map(abs, car.vr.motion.angles)), .1)
        self.assertGreater(low, 5.)
        for car in cars:
            car.set_control_mode('kb_mouse')
        for _ in range(1500):
            w.step([STOP]*6)
            for car, pair in zip(cars, pairs):
                self.assertGreater(clearance_mm(w, car, pair)[0], 5.)
            if not any(c.arm_homing for c in cars):
                break
        self.assertFalse(any(c.drive_locked for c in cars))


class HeavyVR(unittest.TestCase):
    def setUp(self):
        self.world = World('ul1', profile='heavy')
        self.car = self.world.carts[0]
        self.arm, self.vr = self.car.arm, self.car.vr
        self.car.set_control_mode('vr_arm')
        self.start = self.arm['park_grip_m']
        self.now = 0
        self.trace = [self.car.pose[:7]]

    def step(self, n=1, physics=False):
        for _ in range(n):
            if physics:
                self.world.step([STOP]*len(self.world.carts))
            else:
                self.car.prepare(self.world.data)
            self.now += .002
            self.trace.append(self.car.pose[:len(self.arm['joints'])])

    def packet(self, point, closed=False, **kwargs):
        x, y, z = (v-s for v, s in zip(point, self.start))
        msg = dict(position=[-y, x, z], clutch=True, gripper=1 if closed else -1)
        self.vr.accept(self.car, {**msg, **kwargs}, self.now)

    def move(self, point, closed=False, physics=False):
        for i in range(650):
            self.packet(point, closed)
            self.step(10, physics)
            if (i > 9 and not self.vr.motion.remaining and
                    dist(self.vr.motion.tip, self.vr.target) < 1e-8):
                return
        self.fail(('did not settle', point, self.vr.motion.tip, self.vr.target))

    def check_limits(self):
        trace = np.array(self.trace)
        self.assertTrue(np.isfinite(trace).all())
        for j, q in zip(self.arm['joints'], trace.T):
            self.assertGreaterEqual(min(q), j['min_rad'])
            self.assertLessEqual(max(q), j['max_rad'])
            self.assertLessEqual(max(abs(np.diff(q)))*500, j['max_velocity_rad_s'])
            self.assertLessEqual(max(abs(np.diff(q, n=2)))*250000, j['max_acceleration_rad_s2'])

    def test_wrist_ik_and_clutch(self):
        import mujoco as mj
        q = solve(self.arm, self.start)
        self.assertEqual(q, solve(self.arm, self.start, 0., 0.))
        from arena.heavy_arm import frames
        from arena.heavy_vr import RFU_TO_FLU
        for pitch in [pi/2-.001, pi/2, pi/2+.001]:
            self.assertAlmostEqual(relative_angles(hand(pitch, .2), I, 0.)[1], .2)
        self.assertAlmostEqual(relative_angles(hand(0, -3.1), I, 3.1)[1], 2*pi-3.1)
        anchor = hand(-.3, .6)
        rotated = (np.array(hand(.08, -.09)) @ anchor).tolist()
        self.packet(self.start, rotation=anchor)
        for _ in range(12):
            self.packet(self.start, rotation=rotated)
            self.step(10)
        expected = RFU_TO_FLU @ hand(.08,-.09) @ RFU_TO_FLU.T @ frames(q)['Gripper'][1]
        np.testing.assert_allclose(frames(self.car.pose)['Gripper'][1], expected, atol=1e-9)
        d = self.world.data
        mj.mj_kinematics(self.world.model, d)
        tool, base = d.body('cart_0_Gripper'), d.body('cart_0')
        actual = tool.xpos+tool.xmat.reshape(3, 3)@self.arm['tcp_m']
        arm = self.vr.telemetry(self.car)
        self.assertTrue(arm['vr']['orientation'])
        np.testing.assert_allclose(arm['ee_m'], base.xmat.reshape(3, 3).T @ (actual-base.xpos))
        self.packet(self.start, following=False, clutch=False, gate_open=True, timestamp=0.)
        self.assertFalse(self.vr.lost)
        self.assertIsNone(self.vr.anchor)
        saved = self.car.pose.copy()
        self.packet(self.start, rotation=I)
        self.step(20)
        np.testing.assert_allclose(self.car.pose, saved)
        self.packet(self.start, rotation=hand(-1., 1.))
        self.step(76)
        self.assertTrue(self.vr.lost)
        stopped = self.car.pose.copy()
        self.step(40)
        np.testing.assert_array_equal(stopped, self.car.pose)
        self.check_limits()

    def test_orientation_rekeys_and_latches(self):
        self.packet(self.start, rotation=I)
        peak = 0.
        for mode, closed, end_mode in [('stow', False, 'stow'), ('stow', True, 'carry'),
                                       ('dock', True, 'carry'), ('dock', False, 'dock')]:
            seat = self.vr.seat_tip(mode)
            for _ in range(650):
                self.packet(seat, closed, rotation=hand(.35, .6))
                self.step(10, physics=True)
                peak = max(peak, abs(self.vr.motion.angles[2]))
                if (not self.vr.motion.remaining and dist(self.vr.motion.tip, seat) < 1e-9
                        and self.vr.mode == end_mode and not self.vr.align):
                    break
            else:
                self.fail((mode, closed, self.vr.mode))
            self.assertEqual(self.vr.motion.angles, (0., 0., 0.))
        self.assertGreater(peak, .2)
        self.assertTrue(self.car.head_mounted)
        self.check_limits()

    def test_reanchor_on_rise(self):
        self.packet(self.start, rotation=I)
        waypoint = self.vr.spec['paths']['stow'][1]
        point = [.4*a+.6*b for a, b in zip(self.start, waypoint)]
        for _ in range(40):
            self.packet(point, rotation=hand(.2, .4))
            self.step(10)
        saved = self.car.pose.copy()
        self.assertGreater(abs(self.vr.motion.angles[2]), .28)
        self.packet(point, clutch=False)
        for _ in range(12):
            self.packet(self.start, rotation=hand(-.4, .2))
            self.step(10)
        np.testing.assert_allclose(self.car.pose, saved, atol=1e-10)
        self.check_limits()

    def test_responsive_reversals(self):
        self.packet(self.start, rotation=I)
        high = self.vr.spec['paths']['stow'][1]
        for i in range(75):
            outward = i%12 < 8
            self.packet(high if outward else self.start, rotation=hand(.3, .6) if outward else hand(-.3, -.6))
            self.step(10)
            if i == 7:
                self.assertGreater(dist(self.vr.motion.tip, self.start), .044)
        self.check_limits()

    def test_recording(self):
        count = 0
        for row in records():
            if not count:
                start = row['received_unix']
            t = row['received_unix']-start
            self.step(round((t-self.now)/.002))
            frame = replay_packet(row, time.time(), self.now)
            self.vr.accept(self.car, frame, self.now)
            self.assertFalse(self.vr.lost)
            self.assertIsNotNone(self.vr.anchor)
            self.assertIsNone(project(self.arm, self.vr.mode, self.vr.motion.tip)[1])
            count += 1
        self.assertEqual(count, 4293 if CAPTURE.is_file() else 180)
        self.assertGreater(np.ptp(self.trace, axis=0).max(), .05)
        self.check_limits()

    def test_envelope(self):
        spec = self.arm['workspace']
        self.assertIs(heavy.info(self.car.spec)['arm']['workspace'], spec)
        self.assertEqual(workspace(self.arm)['cells'].keys(), spec['cells'].keys())
        # Every segment, including the actual floor approach, is checked
        # against FK, all hard stops and the elbow shell at 1 mm or finer.
        for mode, cells in spec['cells'].items():
            for cell in cells:
                if cell['kind'] == 'box':
                    points = product(*[np.linspace(lo, hi, 9) for lo, hi in zip(cell['low'], cell['high'])])
                else:
                    points = np.linspace(cell['start'], cell['end'], 601)
                for p in points:
                    q = solve(self.arm, p)
                    self.assertLess(dist(p, forward(self.arm, q)), 1e-9)
                    self.assertIsNone(project(self.arm, mode, p)[1])
                    wrist = np.array(p)+[0, -self.arm['tool_reach_m'], self.arm['tool_drop_m']]
                    radius = dist(wrist, self.arm['shoulder_m'])
                    self.assertTrue(spec['wrist_shell_m'][0] < radius < spec['wrist_shell_m'][1])
                    # The TCP is 127 mm above the sole at floor pickup.
                    self.assertGreater(p[2]-self.car.spec['chassis']['ground_z_m'],
                                       spec['ground_clearance_margin_m'])
            for point in np.random.default_rng(7).uniform(-.7, .7, (600, 3)):
                target, _ = project(self.arm, mode, point)
                self.assertLess(dist(target, forward(self.arm, solve(self.arm, target))), 1e-9)
                self.assertIsNone(project(self.arm, mode, target)[1])
        for tick in range(heavy.DURATION+1):
            self.trace.append(heavy.transfer(self.arm, tick*.002)[0][:7])
        self.check_limits()

    def test_keepouts(self):
        self.packet(self.start)
        for goal in [(2, -3, 3), (0, 0, -.5), (.14, -.34, .08), (.1, .17, .19), (-2, 1, 0)]:
            self.move(goal, physics=True)
            arm = self.car.telemetry(self.world.data)['arm']
            self.assertTrue(arm['workspace_clamped'])
            self.assertTrue(arm['clamp_reason'])
            self.assertLess(dist(arm['ee_m'], arm['target_m']), 1e-8)
            self.assertFalse(any(w.number for w in self.world.data.warning))
        self.check_limits()

    def test_clutch_loss_and_recovery(self):
        self.packet(self.start)
        self.move([.15, -.35, .22])
        self.packet(self.start, clutch=False)
        saved = self.car.pose.copy()
        self.step(30)
        self.packet([1, 1, 1])
        self.step(25)
        np.testing.assert_allclose(self.car.pose, saved, atol=1e-10)
        self.packet([1.1, 1, 1.1])
        self.step(76)
        self.assertTrue(self.vr.lost)
        stopped = self.car.pose.copy()
        self.packet(self.start)
        self.step(60)
        np.testing.assert_array_equal(stopped, self.car.pose)
        for bad in [dict(tracking_valid=False), dict(receive_age_ms=151),
                    dict(position=[0, 0, float('nan')]), dict(host_received_monotonic_ns=1),
                    dict(source_metadata={'raw_position': [0, 0, 0]}), dict(rotation=[[0]*3]*3)]:
            self.packet(self.start, clutch=False)
            self.packet(self.start)
            self.packet([1, 2, 3], **bad)
            self.assertTrue(self.vr.lost)
            self.step(15)
            np.testing.assert_array_equal(stopped, self.car.pose)
        self.check_limits()

    def test_mapper_and_recalibration(self):
        state = dict(position=[.1, .3, .2], rotation=I, gripper=-1., following=True,
                     gate_open=True, scale=.3, count=21, receive_age_ms=12)
        self.assertEqual(decode(state, 1)[2], (.3, -.1, .2))
        self.vr.accept(self.car, state, 0)
        self.vr.accept(self.car, dict(state, position=[.2, .4, .21], count=22), .02)
        np.testing.assert_allclose(self.vr.target, project(self.arm, 'stow', np.add(self.start,[.1,-.1,.01]))[0])
        self.vr.accept(self.car, dict(state, count=23, source_metadata={'calibration_revision':'new'}), .04)
        self.assertTrue(self.vr.lost)
        self.assertIsNone(self.vr.anchor)

    def test_round_trip(self):
        self.packet(self.start)
        cradle, dock = map(self.vr.seat_tip, ['stow', 'dock'])
        path = self.arm['workspace']['paths']['carry']
        for pickup, drop, mounted in [(cradle, dock, True), (dock, cradle, False)]:
            self.move(pickup, physics=True)
            self.move(pickup, True, True)
            self.assertEqual(self.vr.mode, 'carry')
            self.assertFalse(self.car.head_mounted)
            route = path if mounted else path[::-1]
            self.move(route[1], True, True)
            self.assertAlmostEqual(self.car.head[2], route[1][2]-self.arm['grip_offset_m'][2])
            self.move(route[1], False)
            self.assertEqual(self.car.clamp, 1)
            self.move(route[-2], True, True)
            self.move(drop, True, True)
            self.assertFalse(self.car.head_mounted)
            self.move(drop, False, True)
            self.assertEqual(self.car.head_mounted, mounted)
            if mounted:
                np.testing.assert_allclose(self.car.head, heavy.index(self.arm['dock_m']), atol=.0001)
            else:
                np.testing.assert_allclose(self.world.data.xpos[self.car.head_id], self.car.stage_xyz)
            self.assertFalse(any(w.number for w in self.world.data.warning))
        self.check_limits()

    def test_auto_handoff(self):
        self.assertFalse(self.car.heavy_head())
        self.car.set_control_mode('kb_mouse')
        self.assertTrue(self.car.heavy_head())
        self.step(heavy.PICK+700)
        self.packet(self.start, True)
        self.step(50)
        self.assertEqual(self.car.direction, 1)
        self.assertIsNone(self.vr.motion)
        with self.assertRaises(ValueError):
            self.car.set_control_mode('vr_arm')
        self.step(heavy.DURATION-self.car.phase)
        self.assertEqual(self.car.state, 'MOUNTED')
        self.car.set_control_mode('vr_arm')
        self.packet(self.start)
        self.move([.14, -.35, .2])
        self.car.set_control_mode('kb_mouse')
        self.assertTrue(self.car.arm_homing)
        self.assertFalse(self.car.heavy_head())
        self.step(2000)
        self.assertTrue(self.car.head_mounted)
        self.assertFalse(self.car.drive_locked)
        self.assertTrue(self.car.heavy_head())
        self.step(heavy.DURATION+2000)
        self.assertEqual(self.car.state, 'STOWED')
        self.check_limits()

    def test_mounted_head_clearance(self):
        """Cast reduced-link edges against the mounted head at boundary poses."""
        from embreex.mesh_construction import TriangleMesh
        from embreex.rtcore_scene import EmbreeScene
        import mujoco as mj
        glb = (heavy.LOCAL/'heavy.glb').read_bytes()
        n, = struct.unpack_from('<I', glb, 12)
        doc = json.loads(glb[20:n+20])

        def array(index, dtype):
            acc = doc['accessors'][index]
            offset = doc['bufferViews'][acc['bufferView']]['byteOffset']+28+n
            count = acc['count']*(3 if acc['type'] == 'VEC3' else 1)
            return np.frombuffer(glb, dtype, count, offset).reshape(-1, 3).copy()

        meshes = {}
        for mesh in doc['meshes']:
            if mesh['name'] in ('ArmLower', 'ArmUpper', 'ArmWrist', 'DetachHead'):
                part = mesh['primitives'][0]
                meshes[mesh['name']] = (array(part['attributes']['POSITION'], '<f4'),
                                        array(part['indices'], '<u2').astype('i'))
        scene = EmbreeScene()
        head = TriangleMesh(scene, *meshes.pop('DetachHead'))
        m, d = self.world.model, self.world.data
        for link, (vertices, faces) in meshes.items():
            edges = faces[:, [[0, 1], [1, 2], [2, 0]]].reshape(-1, 2)
            for cell in self.arm['workspace']['cells']['dock']:
                points = (product(*[np.linspace(lo, hi, 3) for lo, hi in zip(cell['low'], cell['high'])])
                          if cell['kind']=='box' else np.linspace(cell['start'], cell['end'], 31))
                self.car.phase = heavy.DURATION
                for p in points:
                    tip, _ = project(self.arm, 'dock', p)
                    self.car.set_pose(solve(self.arm, tip), self.arm['dock_m'], 0.)
                    self.car.prepare(d)
                    mj.mj_kinematics(m, d)
                    body, load = d.body('cart_0_'+link), d.body('cart_0_DetachHead')
                    world = vertices@body.xmat.reshape(3, 3).T+body.xpos
                    local = ((world-load.xpos)@load.xmat.reshape(3, 3)).astype('f')
                    start = local[edges[:, 0]]
                    distance = scene.run(start, local[edges[:, 1]]-start, query='DISTANCE')
                    self.assertFalse(((distance > 1e-5) & (distance < .99999)).any(), (link, tip))
        self.assertIsNotNone(head)

    def test_mounted_geometry_and_module_spec(self):
        geom = json.loads((heavy.LOCAL/'heavy-head-geometry.json').read_bytes())
        rules = json.loads((heavy.LOCAL/'heavy-shooter.json').read_bytes())
        self.assertTrue(heavy.SHOOTER_INSTALLED and rules['enabled'])
        self.assertEqual(geom['mounted']['translation_m'], self.arm['dock_m'])
        spec = heavy.shooter_definition()
        self.assertEqual(spec['projectile']['type'], 'large')
        self.assertEqual(spec['robot']['ammo_initial'], 100)
        for key, value in [('nominal_diameter_m', .0425), ('mass_kg', .0445), ('muzzle_speed_limit_mps', 16.5)]:
            self.assertEqual(rules['projectiles']['large'][key], value)
            self.assertEqual(spec['projectiles']['large'][key], value)
        for key, value in [('damage_base', 200), ('heat_per_shot', 100), ('muzzle_speed_limit_mps', 16.5)]:
            self.assertEqual(rules['scoring'][key]['large'], value)
            self.assertEqual(spec['scoring'][key]['large'], value)
        glb = (heavy.LOCAL/'heavy.glb').read_bytes()
        n, = struct.unpack_from('<I', glb, 12)
        doc = json.loads(glb[20:n+20])
        mesh = next(m for m in doc['meshes'] if m['name'] == 'DetachHead')
        acc = doc['accessors'][mesh['primitives'][0]['attributes']['POSITION']]
        offset = doc['bufferViews'][acc['bufferView']]['byteOffset']+28+n
        v = np.frombuffer(glb, '<f4', count=3*acc['count'], offset=offset).reshape(-1, 3)+self.arm['dock_m']
        np.testing.assert_allclose([v.min(0), v.max(0)], geom['mounted']['bounds_m'], atol=1e-8)


class HeavyEndpoint(unittest.IsolatedAsyncioTestCase):
    def test_gain_and_mapper_age(self):
        packet = dict(position=[.03, -.06, .09], scale=.3, rotation=I, following=True, receive_age_ms=12.)
        np.testing.assert_allclose(gained(packet, mapper=True)['position'], [.1, -.2, .3])
        self.assertIs(gained(packet), packet)
        target = gained(dict(topic='teleop_target', data=packet), 2.)['data']
        self.assertEqual(target['rotation'], I)
        self.assertEqual(target['position'], [.06, -.12, .18])
        rebased = mapper_packet(dict(packet, timestamp=0.), 4.)
        self.assertAlmostEqual(decode(rebased, 0., rebased['timestamp']+.016)[4], .016, places=5)
        with self.assertRaises(ValueError):
            decode(mapper_packet(packet, 140.), 0.)

    async def test_bridge_busy_expired_and_disconnect(self):
        attempts, seen = [], []
        async def simulator(request):
            ws = web.WebSocketResponse()
            await ws.prepare(request)
            attempts.append(len(attempts))
            await ws.send_json(dict(id='driver', debugToken='test'))
            self.assertEqual(await ws.receive_json(), dict(type='seat', i=0))
            if len(attempts) == 1:
                await ws.send_json(dict(type='error', message='该驾驶席已有人'))
            else:
                car = dict(driver='driver', drive=dict(arm=dict(state='STOWED')))
                await ws.send_json(dict(type='state', ready=True, cars=[car]))
                seen.append((await ws.receive_json())['seq'])
                await ws.send_json(dict(type='error', message='输入已过期'))
                seen.append((await ws.receive_json())['seq'])
                if len(attempts) == 3:
                    self.assertFalse((await ws.receive_json())['enabled'])
            await ws.close()
            return ws

        async def source(args, session):
            for seq in range(2):
                yield dict(seq=seq, position=[0., 0., 0.], rotation=I)
                await asyncio.sleep(.02)
            if len(attempts) == 2:
                await asyncio.Event().wait()

        app = web.Application()
        app.router.add_get('/ws', simulator)
        async with TestServer(app) as server, asyncio.timeout(5.):
            args = SimpleNamespace(url=str(server.make_url('/')), room='test', seat=0, http=False,
                                   replay=None, mapper=None, gain=None)
            with patch('tools.vr_heavy_bridge.packets', source):
                await run(args)
        self.assertEqual(attempts, [0, 1, 2])
        self.assertEqual(seen, [0, 1, 0, 1])

    async def test_driver_and_lease(self):
        with tempfile.TemporaryDirectory() as directory:
            room = Room('ul1', directory, profile='heavy')
            async with TestClient(TestServer(application(room, key='private'))) as client:
                path = '/api/vr-arm?key=private'
                self.assertEqual((await client.post('/api/vr-arm', json={})).status, 403)
                self.assertEqual((await client.post(path, json={})).status, 403)
                async with client.ws_connect('/ws?key=private') as ws:
                    hello = await ws.receive_json()
                    auth = {'X-Debugger-Id': hello['id'], 'X-Debugger-Token': hello['debugToken']}
                    msg = dict(type='vr_arm', position=[0, 0, 0], clutch=True)
                    async def until(predicate):
                        async with asyncio.timeout(10):
                            while True:
                                p = await ws.receive_json()
                                if p['type'] == 'state' and p.get('ready') and predicate(p['cars'][0]):
                                    return p['cars'][0]
                    await until(lambda c: True)
                    self.assertEqual((await client.get('/api/status')).status, 403)
                    status = await (await client.get('/api/status?key=private')).json()
                    self.assertEqual(status['cars'], 2)
                    self.assertEqual(set(status['heavySeats']), {'0', '1'})
                    for seat in status['heavySeats'].values():
                        self.assertEqual(seat['launcher']['projectile_type'], 'large')
                        self.assertEqual(seat['launcher']['ammo'], 200)
                        self.assertEqual(set(seat['gimbal']['joints']), {'yaw', 'pitch'})
                        self.assertFalse(seat['gimbal']['shooter_allowed'])
                        self.assertFalse(seat['arm']['head_mounted'])
                        self.assertEqual(seat['dock_load']['status'], 'UNMOUNTED')
                        self.assertEqual(seat['dock_load']['wrench'], [0.]*6)
                        self.assertFalse(seat['arm']['vr']['connected'])
                    self.assertEqual((await client.post(path, json=msg, headers=auth)).status, 400)
                    await ws.send_json(dict(type='seat', i=0))
                    await until(lambda c: c['driver'] == hello['id'])
                    self.assertEqual((await client.post(path, json=msg, headers=auth)).status, 400)
                    response = await client.post('/api/heavy-control-mode?key=private',
                                                 json=dict(mode='vr_arm'), headers=auth)
                    self.assertEqual(response.status, 200)
                    other = {'X-Debugger-Id':'tester', 'X-Debugger-Token':'a'*32}
                    for op, code in [('acquire', 409), ('release', 200)]:
                        response = await client.post('/api/debug-lock/'+op+'?key=private',
                                                     json=dict(model_key='profile:heavy'), headers=other)
                        self.assertEqual(response.status, 200)
                        self.assertEqual((await client.post(path, json=msg, headers=auth)).status, code)
                    await ws.send_json(dict(msg, position=[0, .08, .02]))
                    await until(lambda c: c['drive']['arm']['ee_m'][0] > .083)
                    await until(lambda c: c['drive']['arm']['vr']['tracking_lost'])
                    await ws.send_json(dict(type='seat', i=-1))
                    await until(lambda c: c['driver'] is None)
                    self.assertEqual(room.debug_locks.status(), [])
