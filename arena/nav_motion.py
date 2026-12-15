"""Short-lived tracks of compact return clusters in the estimated frame."""
import math

import numpy as np


def clusters(points):
    """Connect adjacent occupied columns. Keep subcell precision for motion."""
    if not len(points):
        return
    cells, labels = np.unique(np.rint(points/.09).astype(int), axis=0, return_inverse=True)
    remaining = {tuple(cell): i for i, cell in enumerate(cells.tolist())}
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
        if not 3 <= len(component) <= 80:
            continue
        group = points[np.isin(labels, component)]
        lo, hi = group.min(axis=0), group.max(axis=0)
        if .17 < max(hi-lo) < .85 and min(hi-lo) > .07:
            yield np.array((lo, hi))


class Track:
    def __init__(self, stamp, box):
        self.samples = [(stamp, box)]
        self.velocity = np.zeros(2)
        self.moving = -math.inf

    def predict(self, now):
        stamp, box = self.samples[-1]
        return box.mean(axis=0) + self.velocity*(now-stamp)

    def observe(self, now, box):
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
            stable = ~consistent & (np.abs(shift[0] - shift[1]) < .045)
            velocity[stable] = shift.mean(axis=0)[stable]/dt
            consistent |= stable
        speed = np.linalg.norm(velocity)
        if .085 < speed < 1.6:
            self.velocity = .7*velocity + .3*self.velocity
            self.moving = now
        elif speed <= .085 and consistent.all():
            self.velocity *= .3


class Motion:
    def __init__(self):
        self.tracks = []

    def observe(self, now, points):
        # One-to-one association with a velocity gate. Brief absence from
        # the forward view does not indicate that the object disappeared.
        unmatched = [t for t in self.tracks if now-t.samples[-1][0] < 1.2]
        self.tracks = []
        for box in clusters(points):
            center = box.mean(axis=0)
            track = min(unmatched, key=lambda t: math.dist(center, t.predict(now)), default=None)
            if track is not None and math.dist(center, track.predict(now)) < .20:
                unmatched.remove(track)
                track.observe(now, box)
            else:
                track = Track(now, box)
            self.tracks.append(track)
        self.tracks.extend(unmatched)

    def crossing(self, now, xy, heading, speed, radius):
        """Closest approach on the intended leg, including response time."""
        velocity = speed*np.array((math.cos(heading), math.sin(heading)))
        for track in self.tracks:
            if now-track.moving > 1.2:
                continue
            center = track.predict(now)
            offset = center - xy
            relative = track.velocity - velocity
            t = np.clip(-(offset @ relative)/max(1e-6, relative @ relative), 0., 1.5)
            _, box = track.samples[-1]
            width = np.linalg.norm(box[1]-box[0])*.5
            if (np.linalg.norm(offset) < 1.65 and
                    np.linalg.norm(offset + t*relative) < radius + max(.25, width) + .18):
                return center
        return None
