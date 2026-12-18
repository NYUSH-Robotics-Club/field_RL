"""Local acceptance for the installed STEP-derived drive base."""
import hashlib
import json
import tempfile
import unittest
from pathlib import Path

from aiohttp.test_utils import TestClient, TestServer
import mujoco as mj
import numpy as np

from arena import cross
from arena.world import World,STOP
from arena.session import Room
from server import application


@unittest.skipUnless(cross.INSTALLED,'Team-local model is absent')
class CrossWorld(unittest.TestCase):
    def test_definition_manifest(self):
        root = cross.LOCAL / 'cross-definition'
        manifest = (root / 'SHA256SUMS').read_text().splitlines()
        entries = {path: digest for digest, path in (line.split('  ', 1) for line in manifest)}
        self.assertEqual(len(entries), len(manifest))
        self.assertIn('robot.json', entries)
        for name, expected in entries.items():
            with self.subTest(name=name):
                self.assertEqual(hashlib.sha256((root / name).read_bytes()).hexdigest(), expected)
        robot = json.loads((root / 'robot.json').read_text())
        chassis = World('ul1', profile='cross').chassis
        self.assertEqual(robot['name'], chassis['name'])
        self.assertAlmostEqual(robot['chassis']['mass_kg'], chassis['mass_kg'])
        self.assertAlmostEqual(robot['total_mass_kg'], chassis['total_mass_kg'])

    def test_mass_and_links(self):
        w = World('ul3',profile='cross')
        m = w.model
        # Four drive axes and the three launcher motors of every vehicle,
        # plus the three turret motors where the gimbal is installed.
        self.assertEqual(m.nu,(10 if cross.GIMBAL_INSTALLED else 7)*len(w.carts))
        budget = json.loads((cross.LOCAL/'cross-budget.json').read_text())
        items = budget['instances']
        self.assertEqual(len({item['id'] for item in items}),112)
        self.assertAlmostEqual(sum(i['kg'] for i in items if i['part']=='p71'),1.46)
        for i,cart in enumerate(w.carts):
            # The launcher and the turret are extra hardware on top of the CAD.
            launcher=m.body_subtreemass[m.body(f'cart_{i}_launcher').id]
            turret=sum(m.body_mass[m.body(f'cart_{i}_{part}').id] for part in ('yaw','lift','head'))
            self.assertAlmostEqual(sum(i['kg'] for i in items),m.body_subtreemass[cart.body_id]-launcher-turret)
            self.assertGreater(launcher,1.5)
            for j,code in enumerate(cross.WHEELS):
                a = m.actuator(f'cart_{i}_{code}')
                self.assertEqual(a.id,i*4+j)
                self.assertEqual(a.trnid[0],m.joint(f'cart_{i}_spin{j}').id)
                self.assertEqual(a.trntype[0],mj.mjtTrn.mjTRN_JOINTINPARENT)
                self.assertAlmostEqual(np.linalg.norm(a.gear),1.)
            slides = w.data.qpos[cart.slides]
            self.assertTrue(np.all((slides>0)&(slides<.02)))
            # A half turn of the CAD frame changes how the payload balances
            # the chassis. Check static force and moments, not a minimum tilt.
            loads = slides*w.default['suspension']['stiffness'] + 9.81*np.array([
                m.body_subtreemass[m.body(f'cart_{i}_carrier{j}').id] for j in range(4)])
            self.assertAlmostEqual(loads.sum(), 9.81*m.body_subtreemass[cart.body_id], delta=.03)
            origin = w.data.xpos[cart.body_id]
            rotation = w.data.xmat[cart.body_id].reshape(3, 3)
            com = (w.data.subtree_com[cart.body_id]-origin) @ rotation
            center = np.average(w.chassis['hubs'], axis=0, weights=loads)
            np.testing.assert_allclose(center[:2], com[:2], atol=.00015)
        original = w.carts[0]
        w.set_vehicle(0, None)
        self.assertIs(w.carts[0], original)
        self.assertNotIn(str(0), w.vehicles)

    def test_chassis_basis_and_contacts(self):
        raw = json.loads((cross.LOCAL/'cross-model.json').read_text())
        w = World('ul3',profile='cross')
        m, d = w.model, w.data
        self.assertEqual(w.chassis['hubs'], raw['chassis']['hubs'])
        sign = np.array([-1, -1, 1])
        np.testing.assert_allclose(w.chassis['com_m'], sign*raw['chassis']['com_m'])
        frame = raw['groups']['Frame']
        np.testing.assert_allclose(m.body('cart_0').ipos, sign*frame['com_m'])
        np.testing.assert_allclose(w.default['groups']['Frame']['inertia_kg_m2'],
                                   np.array([1,1,1,1,-1,-1])*frame['inertia_kg_m2'])
        for j, source in enumerate((2,3,0,1,4,5,6,7)):
            panel = m.geom(f'cart_0_panel{j}')
            box = raw['boxes'][source]
            np.testing.assert_allclose(panel.pos, sign*box['pos'])
            np.testing.assert_allclose(panel.size, box['size'])
            self.assertTrue(panel.contype[0] & m.geom('red_end').conaffinity[0])
        self.assertEqual(d.ncon, 24)
        for contact in d.contact:
            self.assertGreater(contact.dist, -.0002)
            self.assertTrue(any(m.geom(int(g)).name in ('red_pad','blue_pad') for g in contact.geom))

        # Put the guard exactly 1 mm inside each obstacle, then 1 mm clear.
        # Count unique meshes, since one convex pair can make several contacts.
        root = w.carts[0].qpos_adr
        for obstacle,x,direction in [('red_end',-5.7,-1),('red_platform',-3.8,1)]:
            for offset,count in ((.001,4),(-.001,0)):
                d.qpos[root:root+7] = [x+direction*offset,.4,.134,1,0,0,0]
                mj.mj_forward(m,d)
                guards = set()
                for contact in d.contact:
                    pair = [m.geom(int(g)).name for g in contact.geom]
                    if obstacle in pair and any('_guard' in name for name in pair):
                        guards.update(name for name in pair if '_guard' in name)
                        self.assertAlmostEqual(contact.dist, -.001, delta=1e-6)
                self.assertEqual(len(guards), count)

    def test_independent_torque(self):
        w = World('ul1',profile='cross')
        for j in range(4):
            d=mj.MjData(w.model)
            d.qpos[2]+=.4
            d.ctrl[j]=.12
            for _ in range(6):
                mj.mj_step(w.model,d)
            self.assertGreater(d.actuator_velocity[j],.5)
            # Free-body reaction can turn a passive wheel relative to its carrier.
            # Only the selected motor may exert effort. The other car must not move.
            np.testing.assert_allclose(np.delete(d.actuator_force,j),0.,atol=1e-10)
            np.testing.assert_allclose(d.actuator_velocity[4:8],0.,atol=1e-10)
            self.assertAlmostEqual(d.actuator_force[j],.12)
            np.testing.assert_allclose(d.qfrc_applied,0.)

    def test_motion_and_reset(self):
        w = World('ul3',profile='cross',relief=True)
        for axes,signs in [
            ((1,0,0),(1,1,1,1)), ((0,1,0),(1,-1,1,-1)), ((0,0,1),(1,-1,-1,1))
        ]:
            w.reset()
            if axes[1]:
                # Leave the starting row to avoid the actual adjacent car and wall.
                for _ in range(460):
                    w.step([(1,0,0,True,False)]+[STOP]*5)
                for _ in range(460):
                    w.step([STOP]*6)
            initial=np.array(w.frame()["cars"][0]["drive"]["angles"])
            plan=[(*axes,True,False)]+[STOP]*5
            for _ in range(450):
                w.step(plan)
            car=w.frame()['cars'][0]
            self.assertGreater(car['w'] if axes[2] else car['v'],.62)
            np.testing.assert_array_equal(np.sign(car['drive']['angles']-initial),signs)
            for key in ['targets','rates']:
                np.testing.assert_array_equal(np.sign(car['drive'][key]),signs)
            for _ in range(400):
                w.step([STOP]*6)
            stopped=w.frame()['cars'][0]
            # The launcher assembly adds 2.2 kg on the deck and the omni
            # wheels roll at 45 degrees, so the brake leaves a short
            # sideways scrub. It has to decay, not grow.
            self.assertLess(stopped['v'],.05)
            self.assertLess(abs(stopped['w']),.01)
            self.assertEqual(stopped['drive']['targets'],[0.]*4)
            for _ in range(400):
                w.step([STOP]*6)
            settled=w.frame()['cars'][0]
            self.assertLess(settled['v'],.01)
            self.assertLess(abs(settled['w']),.01)
        w.reset()
        np.testing.assert_allclose(w.frame()['cars'][0]['drive']['angles'],0.,atol=.01)

    def test_driving_into_side_wall(self):
        w = World('ul3', profile='cross')
        wall = w.model.geom('red_side').id
        peak = 0.0
        for _ in range(1050):
            w.step([(-1, 0, 0, True, False)] + [STOP]*5)
            for c in w.data.contact:
                if wall in c.geom:
                    peak = max(peak, -c.dist)
        self.assertGreater(peak, 0)
        self.assertLess(peak, .002)
        # Remain inside the field even under sustained drive.
        y = w.data.qpos[w.carts[0].qpos_adr + 1]
        self.assertAlmostEqual(y, 4 - .22701704 - .0765, delta=.003)

    def test_inter_vehicle_contact(self):
        w=World('ul3',profile='cross')
        before=w.frame()['cars'][2]['p'][0]
        contact=False
        for _ in range(400):
            w.step([(0,1,0,True,False)]+[STOP]*5)
            for pair in w.data.contact.geom:
                roots=w.model.body_rootid[w.model.geom_bodyid[pair]]
                if set(roots)=={w.carts[0].body_id,w.carts[2].body_id}:
                    contact=True
                    break
        self.assertTrue(contact)
        self.assertGreater(w.frame()['cars'][2]['p'][0],before+.002)
        self.assertEqual(w.frame()['cars'][2]['drive']['targets'],[0.]*4)

    def test_dual_seats(self):
        w=World('ul1',profile='cross',free=True)
        for _ in range(300):
            w.step([(1,0,0,False,False),(0,0,1,False,False)])
        a,b=w.frame()['cars']
        self.assertGreater(a['v'],.4)
        self.assertGreater(b['w'],.7)
        self.assertLess(abs(a['w']),.015)
        self.assertLess(b['v'],.015)
        self.assertIsNone(w.duration)
        w.step([STOP,(0,0,1,False,False)])
        a,b=w.frame()['cars']
        self.assertEqual(a['drive']['targets'],[0.]*4)
        self.assertGreater(b['drive']['targets'][0],3.)

    def test_room_reconfigures(self):
        with tempfile.TemporaryDirectory() as td:
            r=Room('ul1',Path(td))
            r.load()
            r.command('driver',dict(type='_join'),0)
            for name in ('cross','heavy','cross'):
                r.command('driver',dict(type='profile',profile=name),1.)
                r.load()
                r.publish()
                s=json.loads(r.packet)
                self.assertEqual(s['profile'],name)
                self.assertEqual(bool(s['chassis']),name in ('cross', 'heavy'))
                self.assertEqual('drive' in s['cars'][0],name in ('cross', 'heavy'))
                if name=='cross':
                    self.assertEqual(s['chassis']['order'],list(cross.WHEELS))


@unittest.skipUnless(cross.INSTALLED,'Team-local model is absent')
class CrossPrivacy(unittest.IsolatedAsyncioTestCase):
    async def test_room_key_and_asset_allowlist(self):
        with tempfile.TemporaryDirectory() as td:
            app=application(Room('ul1',Path(td),profile='cross'),key='test')
            async with TestClient(TestServer(app)) as client:
                for name in ('cross-budget.json','cross-model.json','cross-motion-linux-x86_64.so','frame.step',
                             'cross-definition/robot.json','cross-definition/SHA256SUMS',
                             'cross-gimbal.json','cross-shooter.json','cross-turret-assembly.json.bak'):
                    self.assertEqual((await client.get('/local-models/'+name+'?key=test')).status,404)
                for name in ('cross.glb', 'cross-turret-assembly.json'):
                    for query in ('', '?key=wrong'):
                        self.assertEqual((await client.get('/local-models/'+name+query)).status,403)
                async with client.get('/local-models/cross-turret-assembly.json?key=test') as r:
                    self.assertEqual(r.status,200)
                    self.assertEqual(r.content_type,'application/json')
                    self.assertEqual(await r.read(),(cross.LOCAL/'cross-turret-assembly.json').read_bytes())
                async with client.get('/local-models/cross.glb?key=test') as r:
                    self.assertEqual(r.status,200)
                    self.assertEqual((await r.read())[:4],b'glTF')
