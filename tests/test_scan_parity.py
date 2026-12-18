"""Comparisons against the original full-batch ray and dense slab calculations."""
import math
import unittest

import mujoco as mj
import numpy as np

from arena.lidar import Scanner
from arena.nav_grid import GroundMap, STEP, _inflate
from arena.world import STOP, World


class SerialScanner(Scanner):
    def _cast_live(self, origin, vec, ids, dist, far):
        mj.mj_fwdPosition(self.model, self.data)
        mj.mj_multiRay(self.model, self.data, origin, vec, self._groups, True, -1,
                       ids, dist, None, len(ids), far)


class ScanParity(unittest.TestCase):
    def test_clipped_footprint_kernel_at_edges_and_overlaps(self):
        rng = np.random.default_rng(2027)
        for hard in (.52, 1.36):
            n = math.ceil((hard+.4)/STEP)
            i, j = np.ogrid[-n:n+1, -n:n+1]
            distance = np.hypot(i, j)*STEP - hard
            kernel = np.where(distance <= 0., np.inf, 1. + 2.8*np.exp(-9.*distance))
            for density in (0., .002, .1):
                occupied = rng.random((80, 80)) < density
                cost = rng.uniform(1., 1.65, occupied.shape)
                expected = np.pad(cost, n)
                for x, y in np.argwhere(occupied):
                    window = expected[x:x+2*n+1, y:y+2*n+1]
                    np.maximum(window, kernel, out=window)
                _inflate(cost, occupied, hard)
                np.testing.assert_array_equal(cost, expected[n:-n, n:-n])

    def test_live_scan_matches_single_batch(self):
        for profile in ('sample', 'mixed', 'sentry'):
            world = World('ul3', profile=profile)
            reference = SerialScanner(world, native=True, live=True, noise=False)
            actual = Scanner(world, native=True, live=True, noise=False)
            for seat in (0, 1, 0):
                for _ in range(20):
                    world.step([(1., 0., .25, False, False)] + [STOP]*5)
                with self.subTest(profile=profile, seat=seat, tick=world.tick):
                    expected = reference.scan_local(seat)
                    points = actual.scan_local(seat)
                    np.testing.assert_array_equal(points, expected)
                    self.assertFalse(points.flags.writeable)

    def test_sparse_slab_matches_dense_projection(self):
        class Pose:
            @staticmethod
            def project(points):
                return points + (.12, -.36)

        grid = GroundMap()
        mount = (.175, 0., .31)
        rng = np.random.default_rng(2027)
        for n in (0, 1, 43200):
            xyz = rng.uniform([-6., -4., -.1], [5., 4., .4], (n, 3))
            delta = xyz[xyz[:, 2] <= .23][::31] - mount
            length = np.hypot(delta[:, 0], delta[:, 1])
            steps = 1 + math.ceil(length.max(initial=0)/(.65*STEP))
            fraction = np.linspace(0., 1., steps)[:, None]
            rays = mount + fraction[:, :, None] * delta
            slab = rays[(rays[:, :, 2] >= .12) & (rays[:, :, 2] <= .20)
                        & ((1.-fraction)*length > .14)]
            expected = np.zeros_like(grid.seen)
            expected[grid._index(Pose.project(slab[:, :2]))] = True
            np.testing.assert_array_equal(grid._rays(xyz, mount, Pose), expected)
