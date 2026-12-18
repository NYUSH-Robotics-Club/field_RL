"""Short-lived tracks of compact return clusters in the estimated frame."""
import math

import numpy as np


def clusters(points, edges):
    """Connect adjacent occupied columns. Keep subcell precision for motion."""
    if not len(points):
        return
    # Sort one integer per column, preserving lexicographic (x, y) order.
    x, y = np.rint(points/.09).astype(int).T
    start = int(y.min())
    stride = int(y.max()) - start + 1
    cells, labels = np.unique(x*stride + (y-start), return_inverse=True)
    rows, cols = np.divmod(cells, stride)
    remaining = {cell: i for i, cell in enumerate(zip(rows.tolist(), (cols+start).tolist()))}
    while remaining:
        cell, label = remaining.popitem()
        stack, component = [cell], [label]
        while stack:
            x, y = stack.pop()
            for i in range(x-1, x+2):
                for j in range(y-1, y+2):
                    neighbor = remaining.pop((i, j), None)
                    if neighbor is not None:
                        stack.append((i, j))
                        component.append(neighbor)
        if len(component) > 80:
            continue
        mask = np.isin(labels, component)
        group = points[mask]
        edge = int(np.sign(edges[mask].sum()))
        lo, hi = group.min(axis=0), group.max(axis=0)
        span = hi-lo
        compact = len(component) >= 3 and max(span) > .17 and min(span) > .07
        if max(span) < .85 and (compact or edge and len(group) >= 8):
            yield np.array((lo, hi)), edge, compact


class Track:
    def __init__(self, stamp, box):
        self.samples = [(stamp, box)]
        self.box = box
        self.extent = box[1]-box[0]
        self.edge_travel = 0.
        self.clipped = False
        self.checked = False
        self.monitor = False
        self.inspect_xy = None
        self.lane = None
        self.look_until = -math.inf
        self.velocity = np.zeros(2)
        self.moving = -math.inf
        self.moved = False

    def predict(self, now):
        stamp, _ = self.samples[-1]
        return self.box.mean(axis=0) + self.velocity*(now-stamp)

    def complete(self, box, inward):
        # Match by the visible extremum facing into the scan. Only
        # reconstruct the missing extent on the side outside the view.
        if inward is None:
            return box
        missing = np.maximum(0., self.extent - (box[1]-box[0]))
        lo = box[0] - np.where(inward > 0., missing, 0.)
        hi = box[1] + np.where(inward < 0., missing, 0.)
        return np.array((lo, hi))

    def observe(self, now, box, inward, ego_speed):
        # Use the completed bounds only for association and clearance.
        # Motion evidence must come from measured extremities.
        self.box = self.complete(box, inward)
        self.extent = self.box[1]-self.box[0]
        width = np.linalg.norm(self.extent)
        self.clipped = (len(self.samples) >= 4 and .30 < width < .85 and
                        np.linalg.norm(box[1]-box[0]) < .50*width)
        # Distinguish prolonged partial visibility while travelling from
        # a quick sweep past a fully observed object during a turn. Once
        # only a sliver remains it cannot establish this history itself.
        interval = now-self.samples[-1][0]
        if inward is None or interval > .15:
            self.edge_travel = 0.
        elif not self.clipped:
            self.edge_travel += interval*ego_speed
        self.samples = self.samples[-6:] + [(now, box)]
        if now - self.samples[0][0] < .25:
            return
        # At the edge of the field of view, clipping can shift just one
        # extremity. For each axis use the longest recent interval for
        # which both extremities of the cluster moved together.
        velocity = np.zeros(2)
        consistent = np.zeros(2, dtype=bool)
        for stamp, old in self.samples:
            dt = now - stamp
            if dt < .25 or consistent.all():
                break
            shift = box - old
            # Require closer agreement at a view boundary. An extremum
            # sliding along the last ray is not independent motion evidence.
            tolerance = .02 if inward is not None else .045
            stable = ~consistent & (np.abs(shift[0] - shift[1]) < tolerance)
            velocity[stable] = shift.mean(axis=0)[stable]/dt
            consistent |= stable
        speed = np.linalg.norm(velocity)
        if .085 < speed < 1.6:
            self.velocity = .7*velocity + .3*self.velocity
            self.moving = now
            self.moved = self.moved or bool(np.linalg.norm(self.velocity) > .18)
        elif speed <= .085 and consistent.all():
            self.velocity *= .3


class Motion:
    def __init__(self):
        self.tracks = []

    def observe(self, now, points, angles, low, high, yaw, ego_speed):
        edges = np.zeros(len(points), dtype=int)
        if high-low > 1.:
            edges[angles < low+.01] = -1
            edges[angles > high-.01] = 1
        # One-to-one association with a velocity gate. Brief absence from
        # the forward view does not indicate that the object disappeared.
        unmatched = [t for t in self.tracks if now-t.samples[-1][0] < 1.2]
        self.tracks = []
        for box, edge, compact in clusters(points, edges):
            inward = None
            if edge:
                angle = yaw + (high if edge > 0 else low) - edge*math.pi/2
                inward = np.array((math.cos(angle), math.sin(angle)))

            def distance(track):
                return math.dist(track.complete(box, inward).mean(axis=0), track.predict(now))

            track = min(unmatched, key=distance, default=None)
            if track is not None and distance(track) < .20:
                unmatched.remove(track)
                track.observe(now, box, inward, ego_speed)
            elif compact:
                track = Track(now, box)
            else:
                continue
            self.tracks.append(track)
        self.tracks.extend(unmatched)

    def watch(self, now, xy, heading):
        """Stay with a reobserved flank until it moves or we pass it."""
        forward = np.array((math.cos(heading), math.sin(heading)))
        for track in self.tracks:
            if not track.monitor or now < track.look_until:
                continue
            # Keep checking a pass against relative motion on its actual
            # heading. Dropping back to the original heading can cut in.
            if track.lane is not None:
                return track
            if track.moved or now-track.samples[-1][0] >= .35:
                continue
            offset = track.predict(now) - xy
            if offset @ forward > 0. and np.linalg.norm(offset) < 1.65:
                if track.inspect_xy is None:
                    track.inspect_xy = xy
                return track
        return None

    def incoming(self, now, xy):
        """Find a closing track that could reach a stationary chassis."""
        for track in self.tracks:
            if now-track.moving > .25:
                continue
            offset = track.predict(now) - xy
            v = track.velocity
            if offset @ offset > 2.05**2 or v @ v < .32**2 or offset @ v >= 0.:
                continue
            t = min(2., -(offset @ v)/(v @ v))
            if np.linalg.norm(offset + t*v) < .93:
                return track
        return None

    def unsafe_stop(self, now, xy, heading, speed, radius):
        """Will a moving cluster sweep through the braking endpoint?"""
        # Include a scan of reaction time and conservative coast-down.
        travel = speed/15 + speed**2/2
        stop = xy + travel*np.array((math.cos(heading), math.sin(heading)))
        for track in self.tracks:
            v = track.velocity
            if now-track.moving > .35 or v @ v < .18**2:
                continue
            offset = track.predict(now) - stop
            t = -(offset @ v)/(v @ v)
            if t <= 0.:
                continue
            closest = offset + min(t, 3.5)*v
            if np.linalg.norm(closest) < radius + .5*np.linalg.norm(track.extent) + .10:
                return True
        return False

    def crossing(self, now, xy, heading, speed, radius, measured_speed=0.):
        """Closest approach on the intended leg, including response time."""
        velocity = speed*np.array((math.cos(heading), math.sin(heading)))
        for track in self.tracks:
            center = track.predict(now)
            offset = center - xy
            # At speed a nearby cluster can leave view before enough
            # translation is observable. Request a single short look while
            # braking. Static observations cannot renew the request.
            if (track.clipped and track.edge_travel >= radius and not track.checked
                    and measured_speed > .35
                    and now-track.samples[-1][0] < .15 and np.linalg.norm(offset) < 1.55
                    and offset @ velocity > 0.):
                track.checked = True
                # Allow the slow approach only with another swept radius
                # in reserve. Otherwise stay with the inflated detour.
                margin = np.linalg.norm(offset) - radius - .5*np.linalg.norm(track.extent)
                track.monitor = margin > radius + .16
                track.look_until = now + .60
            if now < track.look_until:
                return center
            if now-track.moving > 1.2:
                continue
            # Yield on incipient closing motion before a steady velocity
            # estimate is available. A stationary recheck cannot renew this.
            if (track.monitor and track.lane is None and now-track.moving < .35
                    and track.velocity @ offset < -.06):
                return center
            relative = track.velocity - velocity
            t = np.clip(-(offset @ relative)/max(1e-6, relative @ relative), 0., 1.5)
            width = np.linalg.norm(track.extent)*.5
            if (np.linalg.norm(offset) < 1.65 and
                    np.linalg.norm(offset + t*relative) < radius + max(.25, width) + .18):
                return center
        return None


class ProgressWatch:
    """Accumulate absolute wrapped yaw until translation releases the latch."""

    def __init__(self):
        self.anchor = None
        self.rotation = 0.
        self.stalled = False

    def update(self, now, xy, yaw, limit):
        if self.anchor is None or math.dist(self.anchor, xy) >= .12:
            self.anchor, self.start = xy, now
            self.rotation = 0.
            self.stalled = False
        else:
            self.rotation += abs(math.remainder(yaw - self.yaw, math.tau))
            self.stalled |= self.rotation >= limit or now - self.start >= 3.
        self.yaw = yaw
        return self.stalled
