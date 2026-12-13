"""Local acceptance for the installed STEP-derived drive base."""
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
            self.assertGreater(np.ptp(slides),.0005)
        with self.assertRaises(ValueError):
            w.set_vehicle(0,None)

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
            np.testing.assert_allclose(d.actuator_velocity[4:2*len(w.carts)],0.,atol=1e-10)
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
                self.assertEqual(bool(s['chassis']),name=='cross')
                self.assertEqual('drive' in s['cars'][0],name=='cross')
                if name=='cross':
                    self.assertEqual(s['chassis']['order'],list(cross.WHEELS))


@unittest.skipUnless(cross.INSTALLED,'Team-local model is absent')
class CrossPrivacy(unittest.IsolatedAsyncioTestCase):
    async def test_room_key_and_asset_allowlist(self):
        with tempfile.TemporaryDirectory() as td:
            app=application(Room('ul1',Path(td),profile='cross'),key='test')
            async with TestClient(TestServer(app)) as client:
                for name in ('cross-budget.json','cross-model.json','cross-motion-linux-x86_64.so','frame.step'):
                    self.assertEqual((await client.get('/local-models/'+name+'?key=test')).status,404)
                self.assertEqual((await client.get('/local-models/cross.glb')).status,403)
                async with client.get('/local-models/cross.glb?key=test') as r:
                    self.assertEqual(r.status,200)
                    self.assertEqual((await r.read())[:4],b'glTF')
