"""Offline checks for the browser camera profiles. No camera SDK required."""
import json
import math
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[1]
CATALOG = json.loads((ROOT / 'profiles/camera/catalog.json').read_text(encoding='utf-8'))


class CameraProfiles(unittest.TestCase):
    def test_public_catalog(self):
        source = (ROOT / 'web/camera.js').read_text(encoding='utf-8')
        profiles, _ = json.JSONDecoder().raw_decode(source.split('export const cameraProfiles = ')[1])
        self.assertEqual(CATALOG, profiles)
        self.assertEqual('cs060-lab', profiles[0]['id'])
        self.assertEqual(len(profiles), len({p['id'] for p in profiles}))
        for p in profiles:
            self.assertEqual(set(p), {'id', 'name', 'width', 'height', 'fps', 'scale', 'mono', 'K', 'D'})
            self.assertEqual(p['width'] % p['scale'], 0)
            self.assertEqual(p['height'] % p['scale'], 0)
            self.assertEqual(len(p['D']), 5)
            fx, fy, cx, cy = p['K']
            self.assertGreater(min(fx, fy), 0)
            self.assertTrue(0 <= cx < p['width'] and 0 <= cy < p['height'])

    def test_overscan_and_inverse_residual(self):
        """Check the same number of fixed-point iterations as the shader."""
        for p in CATALOG:
            fx, fy, cx, cy = p['K']
            k1, k2, p1, p2, k3 = p['D']

            def coefficients(x, y):
                r2 = x*x + y*y
                radial = 1 + r2 * (k1 + r2 * (k2 + r2 * k3))
                tx = 2*p1*x*y + p2*(r2+2*x*x)
                ty = p1*(r2+2*y*y) + 2*p2*x*y
                return radial, tx, ty

            for u in range(17):
                for v in range(17):
                    x = xd = (u*(p['width']-1)/16 - cx) / fx
                    y = yd = (v*(p['height']-1)/16 - cy) / fy
                    for _ in range(5):
                        gain, dx, dy = coefficients(x, y)
                        x, y = (xd-dx) / gain, (yd-dy) / gain
                    gain, dx, dy = coefficients(x, y)
                    residual = math.hypot((x*gain+dx-xd)*fx, (y*gain+dy-yd)*fy)
                    self.assertLess(residual, .001)
                    shift = max(abs(x-xd)*fx, abs(y-yd)*fy) / p['scale']
                    self.assertLess(shift, 24)


if __name__ == '__main__':
    unittest.main()
