"""UL3 ground geometry, short-lived range observations and 8-connected search."""
import heapq
import math

import mujoco as mj
import numpy as np

from .terrain import UL3_GROUND_EXCLUSIONS


STEP = .10
GROUND = .025  # above all floor markings, below any platform
HALF_CELL = STEP / math.sqrt(2)


def _bounds(model, data, i):
    """World bounds of a contact proxy. Mesh AABBs in inertial axes can be loose."""
    pos = data.geom_xpos[i]
    rot = data.geom_xmat[i].reshape(3, 3)
    if model.geom_type[i] == mj.mjtGeom.mjGEOM_MESH:
        mesh = model.geom_dataid[i]
        start = model.mesh_vertadr[mesh]
        vertices = model.mesh_vert[start:start + model.mesh_vertnum[mesh]] @ rot.T + pos
        return vertices.min(axis=0), vertices.max(axis=0)
    center, half = model.geom_aabb[i].reshape(2, 3)
    center = pos + rot @ center
    half = np.abs(rot) @ half
    return center - half, center + half


def _cost(distance, radius):
    clearance = distance - radius
    return np.where(clearance <= 0, np.inf, 1. + 3. * np.exp(-clearance * 6.))


class GroundMap:
    """Grid coordinates are (x, y). Sensor clearing never edits static exclusions."""

    def __init__(self, world, radius):
        m = world.model
        self.radius = radius
        fixed = [(m.geom(i).name, _bounds(m, world.data, i)) for i in range(m.ngeom)
                 if m.body_weldid[m.geom_bodyid[i]] == 0]
        landmarks = dict(fixed)
        required = UL3_GROUND_EXCLUSIONS | {'track', 'center_pad', 'red_pad'}
        if not required <= landmarks.keys():
            raise ValueError('缺少 UL3 地面、通道或高台碰撞区域')
        lo, hi = landmarks['track']
        self.origin = lo[:2]
        self.shape = tuple(np.rint((hi[:2] - lo[:2]) / STEP).astype(int) + 1)
        x, y = np.ogrid[:self.shape[0], :self.shape[1]]
        x, y = lo[0] + x * STEP, lo[1] + y * STEP
        dist = np.minimum(np.minimum(x - lo[0], hi[0] - x), np.minimum(y - lo[1], hi[1] - y))
        for name, (a, b) in fixed:
            # The low passage has a traversable-looking floor. Ban its full
            # footprint, including the approaches on both sides of the bridge.
            if name not in UL3_GROUND_EXCLUSIONS and b[2] <= GROUND:
                continue
            dx = np.maximum(0, np.maximum(a[0] - x, x - b[0]))
            dy = np.maximum(0, np.maximum(a[1] - y, y - b[1]))
            np.minimum(dist, np.hypot(dx, dy), out=dist)
        self.center = tuple(np.mean(landmarks['center_pad'], axis=0)[:2])
        self.supply = tuple(world.spawns[0][:2])
        # Allow more room for the steering tires to align on direction changes.
        sentry = world.profile == 'sentry'
        cushion = .10 if sentry else .06
        self.static = _cost(dist, radius + HALF_CELL + cushion)
        self.hit_height = world.default['envelope']['height_m'] + GROUND if sentry else .45
        # Prefer clear approaches past the other marked starting bays. This
        # soft cost uses the field layout only, even when a bay is empty.
        for sx, sy, *_ in world.spawns[1:]:
            gap = np.hypot(x - sx, y - sy) - .6
            self.static += 6. * np.exp(-10. * np.maximum(gap, 0.))
        self.cost = self.static.copy()
        self.expires = np.zeros(self.shape)
        self._known = dist <= HALF_CELL
        # Both the beam endpoint and the cart pose are quantized.
        hard = radius + 2 * HALF_CELL + .01
        self._reach = n = math.ceil((hard + .5) / STEP)
        i, j = np.ogrid[-n:n+1, -n:n+1]
        if sentry:
            # Use the minimum distance between the two cell squares. Two
            # circumscribed circles overinflate axis-aligned gaps and close
            # the supply bay between the other two Sentries.
            dx = np.maximum(np.abs(i) - 1, 0)
            dy = np.maximum(np.abs(j) - 1, 0)
            self._kernel = _cost(np.hypot(dx, dy) * STEP, radius + .03)
        else:
            self._kernel = _cost(np.hypot(i, j) * STEP, hard)

    def cell(self, point):
        return (round((point[0] - self.origin[0]) / STEP),
                round((point[1] - self.origin[1]) / STEP))

    def point(self, cell):
        return (float(self.origin[0] + cell[0] * STEP), float(self.origin[1] + cell[1] * STEP))

    def inside(self, cell):
        return 0 <= cell[0] < self.shape[0] and 0 <= cell[1] < self.shape[1]

    def free(self, point, *, static=False):
        c = self.cell(point)
        return self.inside(c) and math.isfinite((self.static if static else self.cost)[c])

    def segment(self, start, end, *, static=False):
        n = max(1, math.ceil(math.dist(start, end) / (.4 * STEP)))
        dx, dy = (end[0] - start[0]) / n, (end[1] - start[1]) / n
        return all(self.free((start[0]+i*dx, start[1]+i*dy), static=static) for i in range(n+1))

    def update(self, scans, now):
        """Clear observed free space in the cart-height slab, then mark endpoints."""
        hits = []
        for sample in scans:
            p = np.asarray(sample['world_xyz']).reshape(-1, 3)
            origin = np.asarray(sample['origin'])
            # Use only returns at or below the shell top for free-space
            # evidence. Rays over a low obstacle cannot clear it.
            # Bound the free-space sweep to a preview grid. Keep all native
            # endpoints for marking, including thin obstacles between rays.
            low = p
            sx, sy = math.ceil(sample['width'] / 40), math.ceil(sample['height'] / 30)
            if sx > 1 or sy > 1:
                row, col = np.divmod(sample['ray_index'], sample['width'])
                low = p[(row % sy == sy//2) & (col % sx == sx//2)]
            low = low[low[:, 2] <= .25]
            if len(low):
                delta = low - origin
                length = np.linalg.norm(delta[:, :2], axis=1)
                n = math.ceil(length.max() / (.65 * STEP)) + 1
                t = np.linspace(0., 1., n)[:, None, None]
                beam = origin + t * delta
                slab = beam[(beam[:, :, 2] >= GROUND) & (beam[:, :, 2] <= .25)]
                clear = self._cells(slab)
                self.expires[tuple(clear.T)] = 0.
            hits.append(p[(p[:, 2] >= GROUND) & (p[:, 2] <= self.hit_height)])
        if hits:
            self.expires[tuple(self._cells(np.concatenate(hits)).T)] = now + .6
        self.expires[self.expires <= now] = 0.
        self.cost[:] = self.static
        n = self._reach
        for i, j in np.argwhere((self.expires > 0) & ~self._known):
            a, b = max(i-n, 0), min(i+n+1, self.shape[0])
            c, d = max(j-n, 0), min(j+n+1, self.shape[1])
            window = self.cost[a:b, c:d]
            np.maximum(window, self._kernel[a-i+n:b-i+n, c-j+n:d-j+n], out=window)

    def _cells(self, xyz):
        cells = np.rint((xyz[:, :2] - self.origin) / STEP).astype(int)
        return cells[((cells >= 0) & (cells < self.shape)).all(axis=1)]

    def plan(self, start, goal):
        """Cost-aware A*. Never snap an invalid endpoint to a legal neighbour."""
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
                    heapq.heappush(frontier, (score + math.dist(other, last), score, other))
        return []


_MOVES = ((1, 0), (0, 1), (-1, 0), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1))
