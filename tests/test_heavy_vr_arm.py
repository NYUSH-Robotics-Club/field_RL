"""Calibrated-arm and seat tests. Never launch a tracker or touch live rooms."""
import asyncio
import json
from itertools import product
from math import acos, atan2, dist, hypot
from pathlib import Path
import struct
import tempfile
import time
import unittest

from aiohttp.test_utils import TestClient, TestServer
import numpy as np

from arena import heavy
from arena.heavy_arm import forward, project, solve, workspace
from arena.heavy_vr import decode
from arena.session import Room
from arena.world import World, STOP
from server import application
from tools.vr_heavy_bridge import replay_packet

CAPTURE = Path('/Users/jin/Documents/ChatGPT/VR/stage2-repo-20261001/target-stream-154057.jsonl')
I = [[1, 0, 0], [0, 1, 0], [0, 0, 1]]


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


class HeavyVR(unittest.TestCase):
    def setUp(self):
        self.world = World('ul1', profile='heavy')
        self.car = self.world.carts[0]
        self.arm, self.vr = self.car.arm, self.car.vr
        self.start = self.arm['park_grip_m']
        self.now = 0
        self.trace = [self.car.pose[:5]]

    def step(self, n=1, physics=False):
        for _ in range(n):
            if physics:
                self.world.step([STOP]*2)
            else:
                self.car.prepare(self.world.data)
            self.now += .002
            self.trace.append(self.car.pose[:5])

    def packet(self, point, closed=False, **kwargs):
        x, y, z = (v-s for v, s in zip(point, self.start))
        msg = dict(position=[-y, x, z], clutch=True, gripper=1 if closed else -1)
        self.vr.accept(self.car, {**msg, **kwargs}, self.now)

    def move(self, point, closed=False, physics=False):
        for i in range(240):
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
        # Interval enclosure of the *entire* radial/height rectangle. The
        # elbow cosine and the shoulder triangle angle are monotone in d.
        a, b = self.arm['lengths_m']
        low, high = spec['height_m']
        dz = self.arm['tool_drop_m']-self.arm['shoulder_m'][2]
        rs = np.linspace(*spec['radial_m'], 41)
        zs = np.linspace(low+dz, high+dz, 41)
        for r, R in zip(rs, rs[1:]):
            for z, Z in zip(zs, zs[1:]):
                d, D = hypot(r, z), hypot(R, Z)
                self.assertTrue(spec['wrist_shell_m'][0] < d < D < spec['wrist_shell_m'][1])
                e, E = [-acos((v*v-a*a-b*b)/(2*a*b)) for v in (d, D)]
                s = atan2(z, R)+acos((D*D+a*a-b*b)/(2*a*D))
                S = atan2(Z, r)+acos((d*d+a*a-b*b)/(2*a*d))
                for j, (u, v) in zip(self.arm['joints'][1:4], [(s, S), (e, E), (-S-E, -s-e)]):
                    self.assertTrue(j['min_rad'] <= u <= v <= j['max_rad'])
        keep = spec['keep_out']
        bottom = low-keep['tool_below_tcp_m']
        self.assertGreater(bottom, max(keep[key] for key in ('deck_top_m', 'armor_top_m', 'wheel_carrier_top_m')))
        for mode in spec['cells']:
            for point in np.random.default_rng(7).uniform(-.7, .7, (600, 3)):
                target, _ = project(self.arm, mode, point)
                angles = solve(self.arm, target)
                self.assertLess(dist(target, forward(self.arm, angles)), 1e-9)
                self.assertIsNone(project(self.arm, mode, target)[1])
                self.assertGreater(target[2]-keep['tool_below_tcp_m'], spec['ground_clearance_margin_m'])
                self.assertLess(target[1]+keep['tool_half_xy_m'][1], keep['light_min_y_m'])
                if mode == 'carry' and target[2] < keep['loaded_crossing_min_z_m']:
                    self.assertTrue(any(dist(target[:2], cone['apex'][:2]) <=
                                        cone['slope']*(target[2]-cone['apex'][2])+1e-10
                                        for cone in spec['cells'][mode] if cone['kind'] == 'cone'))
                r = hypot(target[0]+.19, target[1]+.21)
                self.assertTrue(spec['radial_m'][0]-1e-9 <= r <= spec['radial_m'][1]+1e-9)
                self.assertTrue(spec['azimuth_rad'][0]-1e-9 <= angles[0] <= spec['azimuth_rad'][1]+1e-9)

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
        np.testing.assert_allclose(self.vr.target, [.182, -.419, .168])
        self.vr.accept(self.car, dict(state, count=23, source_metadata={'calibration_revision':'new'}), .04)
        self.assertTrue(self.vr.lost)
        self.assertIsNone(self.vr.anchor)

    def test_round_trip(self):
        self.packet(self.start)
        cradle, dock = map(self.vr.seat_tip, ['stow', 'dock'])
        for pickup, drop, mounted in [(cradle, dock, True), (dock, cradle, False)]:
            self.move(pickup, physics=True)
            self.move(pickup, True, True)
            self.assertEqual(self.vr.mode, 'carry')
            self.assertFalse(self.car.head_mounted)
            self.move((*pickup[:2], .447), True, True)
            self.assertAlmostEqual(self.car.head[2], self.arm['lift_z_m'])
            self.move((*pickup[:2], .447), False)
            self.assertEqual(self.car.clamp, 1)
            self.move((*drop[:2], .447), True, True)
            self.move(drop, True, True)
            self.assertFalse(self.car.head_mounted)
            self.move(drop, False, True)
            self.assertEqual(self.car.head_mounted, mounted)
            self.assertEqual(self.car.head, self.arm['dock_m' if mounted else 'stow_m'])
            self.assertFalse(any(w.number for w in self.world.data.warning))
        self.check_limits()

    def test_auto_handoff(self):
        self.car.heavy_head()
        self.step(1900)
        self.packet(self.start, True)
        self.step(50)
        self.assertEqual(self.car.direction, 0)
        self.assertEqual(self.vr.mode, 'carry')
        self.assertTrue(self.car.heavy_head())
        self.step(3000)
        self.assertEqual(self.car.state, 'MOUNTED')
        self.packet(self.start, clutch=False)
        self.packet(self.start)
        self.move([.14, -.35, .2])
        self.vr.exit()
        self.assertTrue(self.car.heavy_head())
        self.step(6000)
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
            for cell in self.arm['workspace']['cells']['dock'][:2]:
                for p in product(*[np.linspace(lo, hi, 3) for lo, hi in zip(cell['low'], cell['high'])]):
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
                        self.assertEqual(seat['launcher']['ammo'], 0)
                        self.assertEqual(set(seat['gimbal']['joints']), {'yaw', 'pitch'})
                        self.assertFalse(seat['gimbal']['shooter_allowed'])
                        self.assertFalse(seat['arm']['head_mounted'])
                        self.assertFalse(seat['arm']['vr']['connected'])
                    self.assertEqual((await client.post(path, json=msg, headers=auth)).status, 400)
                    await ws.send_json(dict(type='seat', i=0))
                    await until(lambda c: c['driver'] == hello['id'])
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
