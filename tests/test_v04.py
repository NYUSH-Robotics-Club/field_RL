"""Multi-seat assembly changes, timing and non-destructive replay transitions."""
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np
from arena.session import Room
from arena.feeds import scene


class Sessions(unittest.TestCase):
    def setUp(self):
        root=Path(__file__).resolve().parents[1]
        self.definition=json.loads((root/'profiles/import-example.json').read_text())
        folder=tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.r=Room('ul3',folder.name)
        self.r.load()
        for uid,i in [('host',0),('guest',3)]:
            self.r.command(uid,dict(type='_join'),0)
            self.r.command(uid,dict(type='seat',i=i),0)

    def state(self):
        self.r.publish()
        return json.loads(self.r.packet)

    def test_ownership_and_momentum(self):
        r=self.r
        for uid in r.members:
            r.command(uid,dict(type='input',f=.9),0)
        r.advance(.15,100)
        s=self.state()
        before=r.world.data.qpos.copy(),r.world.data.qvel.copy()
        apply=dict(type='vehicle',seat=3,definition=self.definition)
        with self.assertRaises(ValueError):r.command('host',apply,.3)
        with self.assertRaises(ValueError):r.command('guest',dict(apply,definition=dict(self.definition,raw='code')),.3)
        r.command('guest',apply,.31)
        with self.assertRaises(ValueError):r.command('guest',apply,.33)
        after=self.state()
        for k in ('scores','t','zones','duration'):
            self.assertEqual(s[k],after[k])
        self.assertEqual(after['vehicles'],{'3':self.definition})
        self.assertEqual(after['vehicleRev'],{'3':1})
        self.assertNotIn('guest',r.controls)
        self.assertIn('host',r.controls)
        np.testing.assert_array_equal(before[0],r.world.data.qpos)
        np.testing.assert_array_equal(before[1],r.world.data.qvel)
        self.assertEqual(r.world.model.body_mass[r.world.carts[3].body_id],12)
        self.assertEqual(scene(r.packet)['motion'],after['vehicles'])
        self.assertEqual(len(scene(r.packet)['controlZones']),3)

    def test_recordings_and_modes(self):
        r=self.r
        regular=r.file()
        apply=dict(type='vehicle',seat=3,definition=self.definition)
        r.command('guest',apply,1.)
        path=r.file()
        self.assertNotEqual(path,regular)
        r.start_record()
        for _ in range(2):
            with self.assertRaises(ValueError):r.command('guest',apply,2.)
            r.advance(2.,75)
            r.replay(True)
        self.assertEqual(json.loads(path.read_text())['vehicles'],{'3':self.definition})
        self.assertEqual(self.state()['mode'],'replay')
        free=dict(type='timing',timing='free')
        with self.assertRaises(ValueError):r.command('guest',free,3.)
        r.command('host',free,3.)
        self.assertFalse(self.state()['hasReplay'])
        self.assertEqual(self.state()['vehicles'],{'3':self.definition})
        self.assertNotEqual(path,r.file())
        self.assertTrue(self.state()['free'])
        self.assertIsNone(self.state()['duration'])
        self.assertEqual(self.state()['scores'],[None,None])
        self.assertEqual(r.members,dict(host=0,guest=3))
        r.world.tick=150002
        r.advance(3.,2)
        self.assertGreater(self.state()['t'],300.)
        self.assertFalse(r.paused)
        r.command('host',dict(type='timing',timing='match'),4.)
        self.assertTrue(self.state()['hasReplay'])
        self.assertEqual(self.state()['scores'],[600,600])
        self.assertEqual(self.state()['duration'],300)
        r.command('guest',dict(apply,definition=None),5.)
        self.assertFalse(self.state()['hasReplay'])
        self.assertEqual(r.file(),regular)

    def test_legacy_display(self):
        r=self.r
        r.start_record()
        r.advance(.1,80)
        r.finish_record()
        r.archive['version']='0.3.0'
        r.archive['frames'][0].update(zones=[[0.,2.3,0,.76,0]],scores=[10,0])
        r.replay(True)
        self.assertEqual(self.state()['zones'],[])
        self.assertTrue(self.state()['legacy'])
        self.assertEqual(self.state()['scores'],[None,None])
        self.assertEqual(r.archive['frames'][0]['scores'],[10,0])

    def test_early_end(self):
        r=self.r
        r.world.league.scores['blue']=1
        r.world.league.zones[0].update(owner='red',red=5)
        r.start_record()
        r.advance(.2,510)
        self.assertTrue(r.paused)
        self.assertTrue(self.state()['ended'])
        self.assertEqual(self.state()['winner'],'red')
        self.assertEqual(self.state()['t'],1.)
        self.assertEqual(r.archive['frames'][-1]['scores'],[600,0])

    def test_practice_prop_never_crosses_into_match(self):
        r=self.r
        toggle=dict(type='practiceBall',value=True)
        with self.assertRaises(ValueError):r.command('host',toggle,0)
        r.command('host',dict(type='timing',timing='free'),1)
        with self.assertRaises(ValueError):r.command('guest',toggle,2)
        r.command('guest',dict(type='vehicle',seat=3,definition=self.definition),3)
        normal_path=r.file()
        r.command('host',toggle,4)
        self.assertNotEqual(r.file(),normal_path)
        self.assertEqual(r.members,dict(host=0,guest=3))
        self.assertEqual(self.state()['vehicles'],{'3':self.definition})
        self.assertEqual(self.state()['ball']['events'],[])
        r.advance(5.,500)
        events=self.state()['ball']['events']
        self.assertEqual(events[0]['other'],'地面')
        self.assertEqual(scene(r.packet)['ball']['events'],events)
        r.command('host',dict(type='timing',timing='match'),6)
        self.assertFalse(self.state()['free'])
        self.assertIsNone(self.state()['ball'])
        self.assertEqual(self.state()['scores'],[600,600])
        self.assertEqual(self.state()['vehicles'],{'3':self.definition})
        self.assertEqual(self.state()['t'],0)
