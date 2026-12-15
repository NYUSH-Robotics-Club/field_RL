"""UC Power Rune: passive display for sample/heavy and interactive Big Rune for cross.

Geometry matches web/rune.js identically:
- Hub center: (0, 0, HUB_Z = 2.599)
- Rotor axis: AXIS = (sqrt(2)/2, -sqrt(2)/2, 0)
- Two faces offset along +/-AXIS by FACE_OFFSET = 0.348 m (side=+1 blue, side=-1 red)
- Five blades equally spaced at i * 2*pi/5, target bullseye at radius TARGET_RADIUS = 0.70 m,
  ring radius HIT_RADIUS = 0.165 m.
"""
from math import cos, pi, sin, sqrt
import numpy as np

TAU = 2.0 * pi
HUB_Z = 2.599
AXIS = np.array([sqrt(0.5), -sqrt(0.5), 0.0], dtype=float)
FACE_OFFSET = 0.348
TARGET_RADIUS = 0.70
HIT_RADIUS = 0.165
PLANE_TOL = 0.09

# Official RMUC Big Energy Mechanism sinusoidal angular velocity law:
# omega(t) = A * sin(W * t) + B  [rad/s]
BIG_RUNE_A = 0.780
BIG_RUNE_W = 1.884
BIG_RUNE_B = 1.305

# Decorative light sequence shared by the passive sample/heavy display.
_SCENES = ("10100", "11100", "01001", "01011", "11111", "00110", "10101", "10010")


def rune_display(field, profile, seconds):
    """Read-only UC scenery for sample/heavy (preserved for existing tests)."""
    if field != 'uc' or profile not in ('sample', 'heavy'):
        return None
    scene = _SCENES[int(seconds / 1.5) % len(_SCENES)]
    return {"panels": [lamp == "1" for lamp in scene]}


def big_rune_omega(t):
    """Instantaneous angular speed [rad/s] of the RMUC Big Energy Mechanism."""
    return BIG_RUNE_A * sin(BIG_RUNE_W * t) + BIG_RUNE_B


def big_rune_angle(t):
    """Exact integral of big_rune_omega from 0 to t [rad]."""
    return (-BIG_RUNE_A / BIG_RUNE_W) * (cos(BIG_RUNE_W * t) - 1.0) + BIG_RUNE_B * t


def _rot_axis(v, axis, angle):
    """Rodrigues rotation of vector v around unit axis by angle [rad]."""
    c, s = cos(angle), sin(angle)
    return v * c + np.cross(axis, v) * s + axis * float(np.dot(axis, v)) * (1.0 - c)


def _face_basis(side):
    """Match web/rune.js face.rotation.set(pi/2, 0, pi/4 + (side==1?0:pi), 'ZXY').

    In Three.js, Euler(rx=pi/2, ry=0, rz=psi, 'ZXY') maps local:
      +X_local -> (cos(psi), sin(psi), 0)
      +Y_local -> (0, 0, 1)  (panel radial arm at rotation.z = 0 points +Z!)
      +Z_local -> (sin(psi), -cos(psi), 0) = side * AXIS
    """
    psi = pi / 4.0 + (0.0 if side == 1 else pi)
    u = np.array([cos(psi), sin(psi), 0.0], dtype=float)
    v = np.array([0.0, 0.0, 1.0], dtype=float)
    n = AXIS * float(side)
    return u, v, n


class PowerRune:
    """Interactive RMUC Big Energy Mechanism with exact 3D panel hit detection."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.t = 0.0
        # Track activation per face: side=+1 (blue, team=1), side=-1 (red, team=0).
        self.faces = {
            -1: self._new_face(0),
            1: self._new_face(0),
        }

    @staticmethod
    def _new_face(first_idx):
        return dict(
            lit=[False] * 5,
            active=int(first_idx) % 5,
            hits=0,
            total_hits=0,
            activations=0,
            last_hit_t=-10.0,
            last_ring=0,
        )

    @staticmethod
    def side_for_position(pos):
        """Pick the face facing a robot at world position pos."""
        p = np.asarray(pos, dtype=float)
        return 1 if float(np.dot(p[:2], AXIS[:2])) >= 0.0 else -1

    def hub_center(self, side):
        """World 3D center of the R-logo hub on the chosen face."""
        return np.array([0.0, 0.0, HUB_Z], dtype=float) + AXIS * (float(side) * FACE_OFFSET)

    def panel_center(self, side, index, t=None):
        """World 3D center of target panel `index` (0..4) at time `t`."""
        sec = self.t if t is None else float(t)
        u0, v0, _ = _face_basis(side)
        # In web/rune.js: plate.rotation.z = side * i * TAU / 5, arm along +Y_local.
        # Rotation around +Z_local by phi maps (0, R, 0) -> (-R*sin(phi), R*cos(phi), 0).
        phi = float(side) * int(index) * TAU / 5.0
        local_arm = (-sin(phi) * u0 + cos(phi) * v0) * TARGET_RADIUS
        arm_world = _rot_axis(local_arm, AXIS, big_rune_angle(sec))
        return self.hub_center(side) + arm_world

    def active_target(self, side, t=None):
        """Return (panel_index, center_3d, hub_3d, normal_3d) for the active target blade."""
        face = self.faces[1 if side >= 0 else -1]
        idx = face['active']
        s = 1 if side >= 0 else -1
        return idx, self.panel_center(s, idx, t=t), self.hub_center(s), AXIS * float(s)

    def step(self, t):
        self.t = float(t)

    def check_segment(self, p0, p1, t=None):
        """Test a projectile flight segment p0->p1 against both faces' active target panels.

        Returns a hit dict if the segment intersects an active target panel, else None.
        """
        sec = self.t if t is None else float(t)
        a = np.asarray(p0, dtype=float)
        b = np.asarray(p1, dtype=float)
        seg = b - a
        seg_len2 = float(np.dot(seg, seg))
        if seg_len2 < 1e-12:
            return None
        for side in (-1, 1):
            face = self.faces[side]
            idx = face['active']
            center = self.panel_center(side, idx, t=sec)
            normal = AXIS * float(side)
            # Closest point on segment to target plane intersection or panel center.
            denom = float(np.dot(seg, normal))
            d0 = float(np.dot(a - center, normal))
            d1 = float(np.dot(b - center, normal))
            hit_pt = None
            if abs(denom) > 1e-6 and d0 * d1 <= 0.0:
                alpha = max(0.0, min(1.0, -d0 / denom))
                hit_pt = a + alpha * seg
            else:
                alpha = max(0.0, min(1.0, float(np.dot(center - a, seg)) / seg_len2))
                cand = a + alpha * seg
                if abs(float(np.dot(cand - center, normal))) <= PLANE_TOL:
                    hit_pt = cand
            if hit_pt is None:
                continue
            radial = float(np.linalg.norm((hit_pt - center) - np.dot(hit_pt - center, normal) * normal))
            if radial <= HIT_RADIUS:
                ring = max(1, min(10, int(round(10.0 * (1.0 - radial / HIT_RADIUS))) + 1))
                face['lit'][idx] = True
                face['hits'] += 1
                face['total_hits'] += 1
                face['last_hit_t'] = sec
                face['last_ring'] = ring
                if all(face['lit']):
                    face['activations'] += 1
                    face['lit'] = [False] * 5
                    face['hits'] = 0
                    face['active'] = (idx + 2) % 5
                else:
                    # Advance to next unlit panel deterministically.
                    for step_k in range(1, 6):
                        cand_idx = (idx + step_k * 2) % 5
                        if not face['lit'][cand_idx]:
                            face['active'] = cand_idx
                            break
                return dict(side=side, panel=idx, ring=ring, hits=face['hits'],
                            total_hits=face['total_hits'], activations=face['activations'])
        return None

    def scan_projectiles(self, data, carts, t):
        """Scan all flying projectiles from cross carts against the rotating Power Rune."""
        self.t = float(t)
        events = []
        for car in carts:
            if not getattr(car, 'ball_stage', None):
                continue
            for bi in list(car.flying()):
                p0 = car.ball_prev[bi]
                q = car.projectile_qpos[bi]
                p1 = data.qpos[q:q + 3]
                hit = self.check_segment(p0, p1, t=self.t)
                if hit is not None:
                    car.recycle(data, bi)
                    hit['shooter'] = car.index
                    events.append(hit)
        return events

    def state(self, side=1):
        """Compact JSON-serializable state compatible with web/rune.js & rune-view.js."""
        s = 1 if side >= 0 else -1
        face = self.faces[s]
        panels = [bool(face['lit'][i] or i == face['active']) for i in range(5)]
        red_face = self.faces[-1]
        blue_face = self.faces[1]
        return dict(
            interactive=True,
            angle=round(big_rune_angle(self.t), 5),
            omega=round(big_rune_omega(self.t), 4),
            panels=panels,
            activeIndex=face['active'],
            hits=face['hits'],
            totalHits=red_face['total_hits'] + blue_face['total_hits'],
            activations=red_face['activations'] + blue_face['activations'],
            lastRing=face['last_ring'],
            faces={
                'red': dict(active=red_face['active'], lit=list(red_face['lit']),
                            hits=red_face['hits'], totalHits=red_face['total_hits'],
                            activations=red_face['activations']),
                'blue': dict(active=blue_face['active'], lit=list(blue_face['lit']),
                             hits=blue_face['hits'], totalHits=blue_face['total_hits'],
                             activations=blue_face['activations']),
            },
        )
