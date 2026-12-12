"""Checks for the static two-lidar desktop path."""
from concurrent.futures import ThreadPoolExecutor
import unittest

import numpy as np
from arena.fast_depth import distances
from arena.lidar import Scanner


class NativeDepth(unittest.TestCase):
    def test_vertical_rays(self):
        for field,height in [('ul1',.75),('ul3',.74),('uc',.250)]:
            with self.subTest(field=field):
                x=distances(field,[0,.6,.75],[[0,0,-2],[0,0,1]])
                self.assertAlmostEqual(x[0],height,delta=.001)
                self.assertTrue(np.isinf(x[1]))

    def test_grid_parity(self):
        for key in ('odin1','odin1-lite'):
            s=Scanner('ul3',key,native=True,accelerated=True)
            inp=0,1.0,[-4.75,2.72,.15],[.707106781,0,0,-.707106781]
            with ThreadPoolExecutor(2) as pool:
                samples=list(pool.map(lambda _:s.scan_pose(*inp,binary=True), range(2)))
            self.assertEqual(samples[0],samples[1])
            meta,raw=samples[0]
            self.assertEqual(len(raw),86400)
            frame=s.scan_pose(*inp,organized=True)
            depth=np.frombuffer(raw,dtype='<u2')
            self.assertEqual(np.count_nonzero(depth),meta['count'])
            np.testing.assert_array_equal(depth,frame['range_mm'])
            norm=np.linalg.norm(np.reshape(frame['xyz'],(-1,3)),axis=1)
            np.testing.assert_allclose(norm,depth[depth>0]/1000,atol=.00052)

    def test_invalid(self):
        for field,p,d in [('bad',[1,2,3],[[1,0,0]]),('ul3',[1,2,3],[[0,0,0]]),
                          ('ul3',[0,0,np.nan],[[1,0,0]])]:
            with self.assertRaises(ValueError):
                distances(field,p,d)
