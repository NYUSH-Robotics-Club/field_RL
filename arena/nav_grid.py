"""Blank rolling-evidence elevation grid and optimistic weighted A*."""
import heapq
import math

import numpy as np

from .nav_localization import level
from .nav_packet import MixedDriveCalibration, SensorPacket
from .nav_motion import Motion


STEP = .10
CURB = .052
CEILING = .65
_MOVES = ((1, 0), (0, 1), (-1, 0), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1))


def _inflate(cost, occupied, hard):
    """Maximum of radial footprint kernels, with a soft clearance fringe."""
    n = math.ceil((hard+.4)/STEP)
    i, j = np.ogrid[-n:n+1, -n:n+1]
    distance = np.hypot(i, j)*STEP - hard
    kernel = np.where(distance <= 0., np.inf, 1. + 2.8*np.exp(-9.*distance))
    for i, j in np.argwhere(occupied):
        a, b = max(i-n, 0), min(i+n+1, len(cost))
        c, d = max(j-n, 0), min(j+n+1, len(cost))
        window = cost[a:b, c:d]
        np.maximum(window, kernel[a-i+n:b-i+n, c-j+n:d-j+n], out=window)


class GroundMap:
    size = 256  # storage window only, no prior field bounds

    def __init__(self):
        self.radius = None
        self.motion = Motion()
        shape = (self.size, self.size)
        self.odds = np.zeros(shape)
        self.seen = np.zeros(shape, bool)
        self.height = np.full(shape, np.nan)
        self.overhead = np.zeros(shape, bool)
        self.faces = np.full((*shape, 2), np.nan)
        self.landmarks = np.zeros(shape, bool)
        self.cost = np.ones(shape)
        self.last = 0.
        self.confirm_isolated = False
        self.pending = np.zeros(shape, bool)
        self.floor = 0.
        self.clearance = math.inf
        self.nearby = np.empty((0, 2))

    def cell(self, point):
        return tuple(round(v/STEP) + self.size//2 for v in point)

    def cells(self, points):
        return np.rint(points / STEP).astype(int) + self.size//2

    def point(self, cell):
        return tuple(float(i - self.size//2)*STEP for i in cell)

    def inside(self, cell):
        return all(0 <= i < self.size for i in cell)

    def free(self, point):
        c = self.cell(point)
        return self.inside(c) and math.isfinite(self.cost[c])

    def segment(self, start, end, *, observed=False):
        n = max(1, math.ceil(math.dist(start, end)/(.4*STEP)))
        dx, dy = (end[0]-start[0])/n, (end[1]-start[1])/n
        for i in range(n+1):
            cell = self.cell((start[0]+i*dx, start[1]+i*dy))
            if not self.inside(cell) or not math.isfinite(self.cost[cell]):
                return False
            if observed and (not self.seen[cell] or self.cost[cell] >= 2.):
                return False
        return True

    def _index(self, points):
        cells = self.cells(points)
        cells = cells[((cells >= 0) & (cells < self.size)).all(axis=1)]
        return tuple(cells.T)

    def _vertical(self, local):
        # Collapse densely sampled vertical faces to one vote per column.
        z = local[:, 2]
        xy = local[(z > .07) & (z < .18), :2]
        bins = self.cells(xy)
        _, inverse, count = np.unique(bins[:, 0]*self.size + bins[:, 1],
                                      return_inverse=True, return_counts=True)
        means = np.column_stack([np.bincount(inverse, weights=v) for v in xy.T])
        return (means/count[:, None])[count >= 2]

    def _rays(self, xyz, mount, pose):
        # Sample rays through the body slab. Do not clear behind a first hit,
        # or use a high beam that might just be passing over a low obstacle.
        ends = xyz[xyz[:, 2] <= .23][::31]
        start = np.array((mount[0], mount[1], mount[2]+self.floor))
        delta = ends - start
        length = np.hypot(delta[:, 0], delta[:, 1])
        steps = 1 + math.ceil(length.max(initial=0)/(.65*STEP))
        fraction = np.linspace(0., 1., steps)[:, None]
        # Most samples are outside the slab. Expand XY only for retained
        # points, in the original row-major order and with the same fractions.
        z = start[2] + fraction * delta[:, 2]
        row, col = np.nonzero((z >= .12) & (z <= .20) & ((1.-fraction)*length > .14))
        slab = start[:2] + fraction[row] * delta[col, :2]
        through = np.zeros_like(self.seen)
        through[self._index(pose.project(slab))] = True
        return through

    def update(self, packet: SensorPacket, pose):
        self.radius = packet.calibration.footprint_radius_m
        xyz, self.floor = level(packet)
        faces = self._vertical(xyz)
        pose.align(faces, self)
        z = xyz[:, 2]
        hazard = ((z >= CURB) & (z <= CEILING)) | (z < -CURB)
        local = xyz[hazard]
        self.clearance = float(np.hypot(local[:, 0], local[:, 1]).min(initial=np.inf))
        hits = pose.project(local[:, :2])
        nearby = (local[:, 0]**2 + local[:, 1]**2 < 2.5**2) & (local[:, 2] >= .07)
        # Identify the outer columns in the actual mounted scan. Keep this
        # information even when a compact cluster shrinks to a few rays.
        azimuth = np.arctan2(packet.xyz[:, 1], packet.xyz[:, 0])
        self.motion.observe(packet.t, hits[nearby], azimuth[hazard][nearby],
                            azimuth.min(), azimuth.max(), pose.yaw, pose.speed)
        cells = self.cells(hits)
        valid = ((cells >= 0) & (cells < self.size)).all(axis=1)
        index = tuple(cells[valid].T)
        heights = local[valid, 2]
        through = self._rays(xyz, packet.mount, pose)
        floor = self._index(pose.project(xyz[np.abs(z) < CURB, :2]))
        clear = through.copy()
        clear[floor] = True
        clear[index] = False
        self.seen[clear] = self.seen[index] = True

        # One hit/miss per cell per exposure. Isolated hits age quickly,
        # repeated structures survive turns but clear on contradictory rays.
        dt = packet.t - self.last
        self.last = packet.t
        self.odds -= np.clip(self.odds, -dt, dt)
        self.odds[clear] = np.maximum(-1., self.odds[clear]-6.)
        self.odds[index] = np.minimum(18., self.odds[index]+1.8)
        low = np.zeros_like(through)
        low[tuple(cells[valid][heights < .21].T)] = True
        occupied = self.odds > .25
        if self.confirm_isolated:
            # A tiny airborne cluster may cross the scan in one frame.
            # Keep raw braking distance, but require another exposure before
            # changing the route for an unsupported elevated speck. A curb,
            # vertical face or extended ceiling always blocks immediately.
            high_hits = np.zeros_like(occupied)
            high_hits[index] = True
            high_hits[low] = False
            floating = np.zeros_like(occupied)
            for i, j in np.argwhere(high_hits):
                patch = occupied[max(0, i-2):i+3, max(0, j-2):j+3]
                if patch.sum() <= 2:
                    floating[i, j] = True
            unconfirmed = floating & ~self.pending & (self.odds < 2.)
            occupied[unconfirmed] = False
            self.odds[unconfirmed] = 0.
            self.pending = floating
        # Keep side and rear evidence even as a close return leaves the lens.
        cells_near = (np.argwhere(occupied) - self.size//2)*STEP
        offsets = cells_near - pose.xy
        self.nearby = cells_near[(offsets**2).sum(axis=1) < 2.]
        self.height[~occupied] = np.nan
        self.height[index] = -np.inf
        np.maximum.at(self.height, index, heights)
        self.overhead[~occupied] = False
        # A single ray skimming a vertical edge can fall in the same cell
        # as a high return. Reserve extra approach space for a supported
        # ceiling patch only. Confirmed points block the whole footprint.
        high = through & ~low & (self.height >= .22)
        candidates = np.argwhere(high)
        self.overhead[index] = False
        for i, j in candidates:
            if high[max(0, i-2):i+3, max(0, j-2):j+3].sum() >= 4:
                self.overhead[i, j] = True
        if isinstance(packet.calibration, MixedDriveCalibration):
            # Steering slip accumulates on repeated turns. Keep frequently
            # observed faces for alignment across return trips, until rays
            # contradict them. They never extend occupancy or track lifetime.
            self.landmarks[clear] = False
            self.landmarks[self.odds >= 12.] = True
        self.faces[~occupied & ~self.landmarks] = np.nan
        features = pose.project(faces)
        ij = self.cells(features)
        valid = ((ij >= 0) & (ij < self.size)).all(axis=1)
        ix = tuple(ij[valid].T)
        fresh = ~np.isfinite(self.faces[ix][:, 0])
        self.faces[tuple(ij[valid][fresh].T)] = features[valid][fresh]
        self.cost[:] = np.where(self.seen, 1., 1.65)
        _inflate(self.cost, occupied, self.radius + .125)
        if self.overhead.any():
            _inflate(self.cost, self.overhead, self.radius + .95)

    def can_turn(self, xy):
        # Only spin if both live and remembered returns clear the swept disc.
        margin = self.radius + .05
        return self.clearance > margin and all(math.dist(p, xy) > margin for p in self.nearby)

    def clear_to_spin(self, xy, margin):
        radius = self.radius + margin
        return (self.clearance > radius and self.free(xy)
                and all(math.dist(p, xy) > radius for p in self.nearby)
                and not any(t.moving > self.last - .6 for t in self.motion.tracks))

    def clear_exit(self, xy, end, margin):
        # The starting cell may overlap the conservative A* fringe. Check
        # the continuous swept disk instead, ending on observed free floor.
        return (self.free(end) and self.seen[self.cell(end)]
                and self.retreat_clear(xy, end, margin)
                and self.clearance > self.radius + margin)

    def retreat_clear(self, xy, end, margin=.09):
        """Allow leaving inflation, never approach a hazard already inside it."""
        if not self.free(end):
            return False
        return self.swept_clear(xy, end, margin)

    def swept_clear(self, xy, end, margin):
        delta = np.subtract(end, xy)
        offsets = self.nearby - xy
        approach = offsets @ delta
        fraction = np.clip(approach / max(1e-9, delta @ delta), 0., 1.)
        closest = offsets - fraction[:, None]*delta
        return bool(((approach <= 0.) | ((closest**2).sum(axis=1) >
                     (self.radius + margin)**2)).all())

    def plan(self, start, goal):
        """Eight neighbours with no diagonal squeezing through blocked cells."""
        if not self.free(start) or not self.free(goal):
            return []
        first, last = self.cell(start), self.cell(goal)
        parent = {first: None}
        best = {first: 0.}
        frontier = [(0., 0., first)]
        while frontier:
            _, g, cell = heapq.heappop(frontier)
            if cell == last:
                path = []
                while cell is not None:
                    path.append(self.point(cell))
                    cell = parent[cell]
                path.reverse()
                return [tuple(start), *path[1:-1], tuple(goal)]
            if g > best[cell]:
                continue
            x, y = cell
            for dx, dy in _MOVES:
                other = x+dx, y+dy
                if not self.inside(other) or not math.isfinite(self.cost[other]):
                    continue
                if dx and dy and not (math.isfinite(self.cost[x+dx, y]) and
                                      math.isfinite(self.cost[x, y+dy])):
                    continue
                score = g + (math.sqrt(2) if dx and dy else 1.) * self.cost[other]
                if score < best.get(other, math.inf):
                    best[other] = score
                    parent[other] = cell
                    heapq.heappush(frontier, (score + 1.14*math.dist(other, last), score, other))
        return []
