"""Offline Heavy asset, bench, mixed room and controller regression tests."""
import base64
import hashlib
import json
import math
import struct
import tempfile
import unittest
from types import SimpleNamespace

import mujoco as mj
import numpy as np

from arena import heavy, heavy_arm as kin
from arena.flash import check_drive
from arena.session import Room
from arena.world import World, STOP


class HeavyTests(unittest.TestCase):
    def test_cad(self):
        spec = heavy.definition()
        ledger = json.loads((heavy.LOCAL/'heavy-budget.json').read_bytes())
        glb = (heavy.LOCAL/'heavy.glb').read_bytes()
        self.assertEqual(hashlib.sha256(glb).hexdigest(), ledger['glb']['sha256'])
        magic, version, size, length = struct.unpack_from('<4sIII', glb)
        self.assertEqual((magic, version, size), (b'glTF', 2, len(glb)))
        self.assertLess(size, 3_000_000)
        nodes = {n['name'] for n in json.loads(glb[20:20+length])['nodes']}
        self.assertEqual(nodes, spec['groups'].keys())
        self.assertTrue({'ArmBase','ArmLower','ArmUpper','ArmWrist','DetachHead','JawA','JawB'} <= nodes)
        self.assertNotIn('HeadDock', nodes)
        self.assertEqual(ledger['added_kg'], 0.)
        digest = '15bcecadf4f1da72b109514947a921fb3796ec3a5051980f4261f3d525336487'
        self.assertEqual((ledger['hash'], spec['hash']), (digest, digest))
        self.assertEqual(len(nodes), 24)
        self.assertTrue(set(kin.NODES) | {'WristCoupler', 'ArmWrist'} <= nodes)
        self.assertEqual([j['name'] for j in spec['arm']['joints']], list(kin.JOINTS))
        self.assertEqual(len(kin.JOINTS), 8)
        self.assertAlmostEqual(spec['arm']['grasp_pitch_rad'], kin.GRASP_PITCH)
        for pid in (204, 266):
            self.assertAlmostEqual(sum(r['kg'] for r in ledger['instances'] if r['part'] == pid), .054)
        moving = sorted(r['part'] for r in ledger['instances'] if r['group'] == 'DetachHead')
        self.assertEqual(moving, [18,22,42,69,72,76,95,166,173,173,195,221,228,286])
        self.assertTrue({'PitchCradle', 'YawCradle'} <= nodes)
        self.assertAlmostEqual(spec['groups']['DetachHead']['mass_kg'], 1.86243141834)
        self.assertEqual(spec['arm']['grip_offset_m'], [.014, 0., .127])
        self.assertEqual(ledger['total']['mass_kg'], ledger['source']['mass_kg'])
        self.assertEqual(ledger['glb']['triangles'], 158487)
        self.assertEqual([r['path'] for r in ledger['excluded']], [[174, 265]])
        self.assertEqual(ledger['excluded'][0]['kg'], .07490931984)
        self.assertEqual(sum(r['part'] == 265 for r in ledger['instances']), 1)
        self.assertEqual(ledger['leaves'], 606)
        self.assertAlmostEqual(spec['chassis']['mass_kg'], 22.82588624541, places=10)
        for i, side in enumerate((-1, 1, 1, -1)):
            name = f'Wheel{i}'
            wheel = spec['groups'][name]
            parts = sorted(r['part'] for r in ledger['instances'] if r['group'] == name)
            self.assertEqual(parts, [98, 125, 170, 197])
            self.assertEqual(ledger['glb']['by_group'][name], 3584)
            self.assertEqual(wheel['mass_kg'], .50407020537)
            self.assertEqual(wheel['spin_inertia'], .00143124466)
            # The wheels have different roller clocking and mirrored hub offsets.
            np.testing.assert_allclose(wheel['com_m'], [0, side*.00327846172, 0], atol=1e-6)
            np.testing.assert_allclose(wheel['inertia_kg_m2'],
                                       [.000832305, .00143124466, .000832305, 0, 0, 0],
                                       atol=5e-9, rtol=0)
        self.assertFalse({'pickup','collar'} & {b['name'] for b in spec['boxes']})
        self.assertAlmostEqual(spec['arm']['dock_m'][2], .21813981443)
        self.assertEqual((len(ledger['catalog']), ledger['occurrences']), (335, 681))
        chassis = spec['chassis']
        self.assertAlmostEqual(chassis['mass_kg'], sum(g['mass_kg'] for g in spec['groups'].values()))
        self.assertAlmostEqual(heavy.defaults().chassis_mass_kg, chassis['mass_kg'])
        self.assertTrue(20 < chassis['mass_kg'] < 28)
        self.assertLess(np.linalg.norm(chassis['com_m'][:2]), .08)
        self.assertGreater(chassis['ground_clearance_m'], .05)
        for group in [chassis, *spec['groups'].values()]:
            a,b,c,d,e,f = group['inertia_kg_m2']
            x,y,z = np.linalg.eigvalsh([[a,d,e],[d,b,f],[e,f,c]])
            self.assertGreater(x, 0)
            self.assertLessEqual(z, x+y+1e-9)
        for w in spec['wheels']:
            self.assertAlmostEqual(w['hub_m'][2]-w['radius_m'], chassis['ground_z_m'])
            self.assertAlmostEqual(w['radius_m'], .077, places=4)
        self.assertGreater(min(heavy._preloads(spec)), 0)

    def test_cycle(self):
        drive = heavy.HeavyEthercatController()
        sample = heavy.RMSample
        for seq, age, elapsed, status in [(1,0,1000,2),(2,0,1000,0),(2,0,2000,5),
                                           (3,120001,2000,4),(4,0,120001,6)]:
            drive.advance(elapsed, sample(seq,age,1))
            self.assertEqual(drive.clock.status, status)
        self.assertEqual(drive.clock.ticks, 1)
        drive.step(.002, 0, 0, math.nan, 0, 0)
        self.assertEqual(drive.clock.status, 3)
        for _ in range(500):
            x, y, w = drive.step(.002, 1.3, -2.1, 1, 0, -1)
        np.testing.assert_allclose((x,y,w), (.7,0,-.9))
        self.assertEqual(drive.step(.002, 0, 0, 1, 1, 1, True, True), (0,0,0))
        pkg = json.loads((heavy.ROOT/'profiles/heavy-ethercat.rmcar.json').read_bytes())
        self.assertEqual(pkg['vehicle'], heavy.defaults().as_dict())
        result = check_drive(pkg['vehicle'], base64.b64decode(pkg['wasm']))
        self.assertEqual((result['combinations'], result['failed']), (128,0))

    def test_mobility(self):
        def floor(field, bodies, mechanisms):
            return mj.MjModel.from_xml_string(
                '<mujoco><compiler angle="radian"/><option timestep=".002" integrator="implicitfast"/>'
                '<worldbody><geom type="plane" size="5 5 .1"/>' + bodies + '</worldbody>'
                + mechanisms + '</mujoco>')
        lane = SimpleNamespace(build=floor, spawns=lambda _: [(0,0,0,0)])
        w = World('ul3', lane, profile='heavy', free=True)
        car, data = w.carts[0], w.data
        np.testing.assert_allclose(data.qpos[car.slides], 0., atol=.0002)
        self.assertAlmostEqual(w.model.body_mass[car.body_ids].sum(), car.config.chassis_mass_kg)
        for x,y,r,boost in [(1,0,0,False),(1,0,0,True),(-1,0,0,True),(0,1,0,True),
                            (0,-1,0,True),(1,-1,0,True),(0,0,1,True),(0,0,-1,True)]:
            w.reset()
            # Keep the reverse driving lane clear of the floor-staged head.
            car.phase = heavy.DURATION
            car._pose()
            for _ in range(300):
                w.step([STOP])
            for _ in range(550):
                w.step([(x,y,r,boost,False)])
            vx,vy,_ = data.xmat[car.body_id].reshape(3,3).T @ data.qvel[:3]
            if r:
                self.assertGreater(r*data.qvel[5], 1.85)
            else:
                self.assertAlmostEqual(math.hypot(vx,vy), 1.6 if boost else .8, delta=.12)
                self.assertLess(abs(vx*y-vy*x), .08)
                self.assertGreater(vx*x+vy*y, .6)
            for _ in range(400):
                w.step([STOP])
            self.assertLess(np.linalg.norm(data.qvel[:6]), .06)
        car.drive(data, .3, 0, .1, False, False, velocity_cmd=True)
        self.assertEqual(car.controller.clock.command, (.3, 0., .1))

    def test_turret_drive(self):
        w = World('ul1', profile='heavy', free=True)
        c, d = w.carts[0], w.data
        # The unlatched service angle is not a drivable yaw.
        c.drive(d, 1., 0., 0., False, False, frame='turret', velocity_cmd=True)
        np.testing.assert_allclose(c.controller.clock.command, (1., 0., 0.))
        c.phase = kin.DURATION
        c._pose()
        yaw = c.gimbal_actuators['yaw'][2]
        d.qpos[yaw] = math.pi/4
        c.drive(d, 1., 1., 0., False, False, frame='turret')
        self.assertEqual(c.controller.clock.status, 0)
        c.gimbal.target['yaw'] = math.pi/2
        for _ in range(500):
            w.step([STOP, STOP])
        self.assertAlmostEqual(d.qpos[yaw], math.pi/2, delta=.03)
        c.drive(d, 0., 1., 0., False, False, frame='turret', velocity_cmd=True)
        np.testing.assert_allclose(c.controller.clock.command, (-1., 0., 0.), atol=.03)
        w.step([STOP, STOP])
        start = d.xpos[c.body_id].copy()
        rotation = d.xmat[c.body_id].reshape(3, 3).copy()
        for _ in range(400):
            w.step([(1., 0., 0., False, False, False, False, 0., 0., None, 0., 0., 'turret'), STOP])
        x, y, _ = rotation.T @ (d.xpos[c.body_id]-start)
        self.assertGreater(y, .3)
        self.assertLess(abs(x), .06)
        with self.assertRaises(ValueError):
            c.arm_command('demo')
        self.assertTrue(d.eq_active[c.latch])

    def test_manual_arm_and_demo(self):
        w = World('ul1', profile='heavy', free=True)
        c, d = w.carts[0], w.data
        park = c.pose.copy()

        def step():
            last = c.pose
            w.step([STOP, STOP])
            self.assertLessEqual(abs(c.pose-last).max(), .002*2.2+1e-12)
            self.assertTrue(((kin.LIMITS[:,0] <= c.pose[:8]) & (c.pose[:8] <= kin.LIMITS[:,1])).all())
            self.assertTrue(np.array_equal(d.qpos[c.arm_q], c.pose))
            self.assertLess(np.linalg.norm(d.site('cart_0_pin').xpos-d.site('cart_0_rocker').xpos), 1e-8)
            self.assertFalse(c.head_mounted or c.carrying)

        offsets = np.array([-.15,.2,.1,.15,.1,.2,.35,.2])
        for axis, value in enumerate([*(park[:8]+offsets), 1.]):
            c.arm_command('joint', axis, float(value))
        for _ in range(400):
            step()
        arm = c.telemetry(d)['arm']
        self.assertTrue(arm['manual'])
        self.assertEqual(arm['clamp'], 1.)
        np.testing.assert_allclose(c.pose[:8]-park[:8], offsets)
        np.testing.assert_allclose([arm['coupler_rad'], arm['rocker_rad']], kin.linkage(c.pose[6])[:2])
        c.arm_command('demo')
        trace = []
        for _ in range(12000):
            step()
            if c.manual_arm and c.manual_arm.elapsed:
                trace.append(c.pose)
            if not c.manual_arm:
                break
        self.assertIsNone(c.manual_arm)
        self.assertTrue((np.ptp(trace, axis=0) > .1).all())
        np.testing.assert_allclose(c.pose, park, atol=1e-8)
        self.assertFalse(any(x.number for x in d.warning))
        c.arm_command('joint', 1, -.6)
        for _ in range(300):
            step()
        self.assertTrue(c.manual_arm.blocked)
        self.assertGreater(kin.forward(c.arm, c.pose)[2], c.spec['chassis']['ground_z_m'])
        c.arm_command('standby')
        for _ in range(400):
            step()
        np.testing.assert_allclose(c.pose, park, atol=1e-8)
        c.arm_command('exported')
        for _ in range(600):
            step()
        np.testing.assert_allclose(c.pose[:8], kin.EXPORTED)
        self.assertTrue(c.heavy_head())
        for _ in range(650):
            step()
            if not c.manual_arm:
                break
        self.assertEqual(c.state, 'PICKING')
        np.testing.assert_allclose(c.pose, park, atol=1e-8)

    def test_manual_seat(self):
        with tempfile.TemporaryDirectory() as tmp:
            room = Room('ul3', tmp, profile='mixed')
            room.load()
            c = room.world.carts[2]
            def send(op, **args):
                room.command('driver', dict(type=op, **args), 0.)
            send('_join')
            for i in (-1, 1, 2):
                send('seat', i=i)
                if i != 2:
                    with self.assertRaises(ValueError):
                        send('heavy_arm_manual', seat=i, action='demo')
            for axis, value in [(False, 0), (9, 1), (6, .399), (7, math.nan), (8, 1.1), (0, True)]:
                with self.assertRaises(ValueError):
                    send('heavy_arm_manual', seat=2, action='joint', axis=axis, value=value)
            self.assertIsNone(c.manual_arm)
            send('heavy_arm_manual', seat=2, action='demo')
            room.advance(0., 50)
            send('seat', i=-1)
            self.assertEqual(c.manual_arm.mode, 'exit')
            send('seat', i=2)
            room.advance(.1, 150)
            self.assertIsNone(c.manual_arm)
            send('heavy_arm_manual', seat=2, action='exported')
            room.advance(.4, 50)
            send('vr_arm', clutch=False)
            room.advance(.5, 400)
            self.assertIsNone(c.manual_arm)
            send('heavy_arm_manual', seat=2, action='demo')
            room.world.reset()
            self.assertIsNone(c.manual_arm)
            c.phase = kin.PICK
            with self.assertRaisesRegex(ValueError, '夹持'):
                send('heavy_arm_manual', seat=2, action='demo')
            c.phase = 0
            room.world.referee.hp[2] = 0
            with self.assertRaises(ValueError):
                send('heavy_arm_manual', seat=2, action='demo')

    def test_lifecycle(self):
        w = World('ul1', profile='heavy')
        c, d = w.carts[0], w.data
        base = c.body_id
        head = w.model.body('cart_0_DetachHead').id
        grip = w.model.body('cart_0_Gripper').id
        self.assertEqual(c.state, 'STOWED')
        for action, states, target in [('mount', ['PICKING','LIFTING','DOCKING','MOUNTED'], 'dock_m'),
                                        ('detach', ['DETACHING','STOWED'], 'stow_m')]:
            self.assertTrue(c.heavy_head(action))
            self.assertFalse(c.heavy_head('toggle'))
            observed, last = [], c.pose
            rear_compression = 0.
            for _ in range(heavy.DURATION):
                w.step([STOP]*2)
                if not observed or c.state != observed[-1]:
                    observed.append(c.state)
                self.assertLess(np.max(abs(c.pose-last)), .006)
                last = c.pose
                self.assertTrue(np.isfinite(d.qpos).all())
                if c.phase % 25 == 0:
                    matrix = d.xmat[base].reshape(3,3).T
                    np.testing.assert_allclose(matrix@(d.xpos[head]-d.xpos[base]), c.head, atol=1e-8)
                    if c.carrying:
                        hand = d.xmat[grip].reshape(3,3)
                        tip = d.xpos[grip]+hand @ c.arm['tcp_m']
                        np.testing.assert_allclose(d.xmat[head].reshape(3,3).T @ hand,
                                                   kin.ry(kin.GRASP_PITCH), atol=1e-8)
                        np.testing.assert_allclose(d.site('cart_0_pin').xpos,
                                                   d.site('cart_0_rocker').xpos, atol=1e-9, rtol=0)
                        np.testing.assert_allclose(d.xmat[head].reshape(3,3).T@(tip-d.xpos[head]), c.arm['grip_offset_m'], atol=1e-8)
                    self.assertGreater(c.head[2], -.145)
                    # The outboard pickup now loads the rear-right spring.
                    travel = d.qpos[c.slides]
                    if heavy.PICK-300 < c.phase < heavy.OVER:
                        rear_compression = max(rear_compression, travel[3])
                        self.assertGreater(min(travel), -.010)
                        self.assertLess(max(travel), .016)
                    else:
                        self.assertLess(max(abs(travel)), .006)
            self.assertGreater(rear_compression, .001)
            self.assertEqual(observed, states)
            if action == 'mount':
                np.testing.assert_allclose(c.head, c.arm[target], atol=.0001)
            else:
                np.testing.assert_allclose(d.xpos[head], c.stage_xyz, atol=1e-9)
            self.assertEqual(c.head_mounted, action == 'mount')
            self.assertFalse(any(x.number for x in d.warning))
        c.heavy_head()
        w.reset()
        self.assertEqual(c.phase, 0)

    def test_room(self):
        with tempfile.TemporaryDirectory() as tmp:
            room = Room('ul3', tmp, profile='mixed')
            room.load()
            w = room.world
            self.assertEqual(w.seat_profiles, ('sentry','cross','heavy')*2)
            room.command('driver', {'type':'_join'}, 0.)
            def request():
                room.command('driver', {'type':'heavy_head','action':'toggle'}, 0.)
            with self.assertRaises(ValueError):
                request()
            room.command('driver', {'type':'seat','i':2}, 0.)
            request()
            room.advance(0., 50)
            self.assertEqual(w.frame()['cars'][2]['drive']['arm']['state'], 'PICKING')
            self.assertEqual(w.carts[5].state, 'STOWED')
            c = w.carts[2]
            room.command('driver', dict(type='input', velocity_cmd=True, f=1.4, l=0., r=-.2), .1)
            room.advance(.1, 1)
            np.testing.assert_allclose(c.controller.clock.command, (0., 0., 0.))  # assembly brake
            self.assertEqual((w.referee.hp[2], w.power_limit(2), w.buffers[2]), (100,50,60))
            self.assertEqual(len(c.armor_world(w.data)), 4)
            self.assertEqual(len(c.led_geom_ids), 8)
            c.disable(w.data)
            self.assertTrue(c.disabled)
            c.enable()
            self.assertFalse(c.disabled)
            self.assertEqual(c.projectile_type, 'large')
            self.assertIsNotNone(c.gimbal)
            self.assertIsNotNone(c.shooter)

    def test_swept_clearance(self):
        """Cast actual arm triangle edges into the other CAD groups every 100 ms."""
        from embreex.mesh_construction import TriangleMesh
        from embreex.rtcore_scene import EmbreeScene
        blob = (heavy.LOCAL/'heavy.glb').read_bytes()
        size, = struct.unpack_from('<I', blob, 12)
        doc = json.loads(blob[20:20+size])

        def array(index, dtype):
            view = doc['bufferViews'][doc['accessors'][index]['bufferView']]
            return np.frombuffer(blob, dtype, count=view['byteLength']//np.dtype(dtype).itemsize,
                                 offset=28+size+view['byteOffset']).reshape(-1,3).copy()

        meshes = {}
        for mesh in doc['meshes']:
            prim = mesh['primitives'][0]
            v = array(prim['attributes']['POSITION'], '<f4')
            f = array(prim['indices'], '<u2').astype('i')
            scene = EmbreeScene()
            edges = np.unique(np.sort(f[:,[[0,1],[1,2],[2,0]]].reshape(-1,2),axis=1),axis=0)
            meshes[mesh['name']] = (v, edges, scene, TriangleMesh(scene, v, f))

        w = World('ul1', profile='heavy')
        c, d = w.carts[0], w.data
        for tick in range(0, heavy.DURATION+1, 50):
            c.phase = tick
            c._pose()
            c.prepare(d)
            mj.mj_kinematics(w.model,d)
            for link in ('ArmBase','ArmLower','ArmUpper','ArmWrist','Gripper','JawA','JawB','DetachHead'):
                body = d.body('cart_0_'+link)
                v, edges, _, _ = meshes[link]
                vertices = v@body.xmat.reshape(3,3).T + body.xpos
                for target in ('Frame','DetachHead','Carrier3','Wheel3','Carrier2','Wheel2',
                               'Carrier0','Wheel0','YawCradle','PitchCradle'):
                    if link == target:
                        continue
                    suffix = target.lower() if target[-1].isdigit() else target
                    suffix = {'YawCradle':'yaw', 'PitchCradle':'pitch'}.get(target, suffix)
                    other = d.body('cart_0' if target == 'Frame' else 'cart_0_'+suffix)
                    points, _, scene, _ = meshes[target]
                    local = ((vertices-other.xpos)@other.xmat.reshape(3,3)).astype('f')
                    if (np.any(points.max(0) <= local.min(0)+.0001) or
                            np.any(local.max(0) <= points.min(0)+.0001)):
                        continue  # Includes flush seating against the support.
                    start = local[edges[:,0]]
                    delta = local[edges[:,1]]-start
                    dist = scene.run(start, delta, query='DISTANCE')
                    hit = (dist>1e-5)&(dist<.99999)
                    if hit.any() and link in ('ArmBase','DetachHead') and target == 'Frame':
                        contacts = start[hit]+delta[hit]*dist[hit,None]
                        z = .01813981443 if link == 'ArmBase' else c.arm['dock_m'][2]
                        np.testing.assert_allclose(contacts[:,2], z, atol=.0001)
                    elif hit.any() and link == 'DetachHead' and target == 'PitchCradle':
                        # The seated block slides along two zero-clearance guide
                        # faces. No contact allowed at the hopper or the mast.
                        self.assertGreaterEqual(tick, heavy.OVER)
                        pts = start[hit]+delta[hit]*dist[hit,None]
                        self.assertTrue(np.all(pts >= [-.044, -.052, -.021]), pts.min(0))
                        self.assertTrue(np.all(pts <= [.091, .050, .074]), pts.max(0))
                    elif hit.any() and link.startswith('Jaw') and target == 'DetachHead' and c.clamp:
                        contacts = start[hit]+delta[hit]*dist[hit,None]
                        self.assertLess(np.linalg.norm(contacts-c.arm['grip_offset_m'], axis=1).max(), .03)
                    else:
                        self.assertFalse(hit.any(), (tick, link, target))
