"""A validated CAD assembly, reduced to a sprung rigid body and four rolling contacts.

All frame coordinates, including the origin on the nominal ground plane, are
FLU metres. No CAD identifier, file path, or user supplied XML enters MJCF.
"""
import math

import mujoco as mj
import numpy as np

from .cart import Cart, drive_target, parse_vehicle
from .fiducials import marker


def _vec(values):
    return ' '.join(f'{float(v):.14g}' for v in values)


def _plates(spec):
    plates = {p['side']: p for p in spec['armor']}
    for i, side in enumerate(Cart.sides):
        plate = plates.get(side, spec['collision_boxes'][0])
        normal = np.eye(3)[i % 2] * (1, -1, -1, 1)[i]
        half = plate['half_m']
        face = np.array(plate['center_m']) + half[i % 2] * normal
        yield i, normal, face, (half[1-i % 2], half[2]), plates.get(side)


def body(i, spawn, spec, team):
    x, y, floor, yaw = spawn
    name = f'cart_{i}'
    chassis, sus = spec['chassis'], spec['suspension']
    inertia = np.asarray(chassis['inertia_kg_m2'])
    full = inertia[[0, 1, 2, 0, 0, 1], [0, 1, 2, 1, 2, 2]]
    parts = [f"""
    <body name="{name}" pos="{_vec([x, y, floor + .005])}" euler="0 0 {yaw}">
      <freejoint name="{name}_root"/>
      <inertial mass="{float(chassis['mass_kg'])}" pos="{_vec(chassis['com_m'])}"
                fullinertia="{_vec(full)}"/>"""]

    def box(label, b):
        parts.append(f'<geom name="{name}_{label}" type="box" pos="{_vec(b["center_m"])}" '
                     f'size="{_vec(b["half_m"])}" mass="0" rgba=".22 .32 .41 1"/>')

    for j, b in enumerate(spec['collision_boxes']):
        box(f'box{j}' if j else 'shell', b)
    decals = []
    for j, normal, face, _, plate in _plates(spec):
        if plate:
            box(f'armor{j}', plate)
        decals.append(marker(f'{name}_marker{j}', team, face, normal))
    cam = spec['sensors'].get('CAMERA_MAIN', dict(pos_m=[.12, 0, .26], quat_wxyz=[1, 0, 0, 0]))
    rot = np.empty(9)
    mj.mju_quat2Mat(rot, np.array(cam['quat_wxyz'], dtype=float))
    # MuJoCo camera axes are right, up and backward.
    axes = np.r_[-rot[1::3], rot[2::3]]
    parts.append(f'<camera name="{name}_camera" pos="{_vec(cam["pos_m"])}" xyaxes="{_vec(axes)}"/>')
    travel = float(sus['travel_m'])
    for j, w in enumerate(spec['wheels']):
        parts.append(f"""
      <body name="{name}_wheel{j}" pos="{_vec(w['hub_m'])}">
        <joint type="slide" name="{name}_slide{j}" axis="0 0 1" limited="true"
               range="{-travel} {travel}" stiffness="{float(sus['spring_n_per_m'])}"
               damping="{float(sus['damping_ns_per_m'])}" springref="{-float(sus['preload_m'])}"/>
        <joint type="ball" damping=".0006"/>
        <geom type="sphere" size="{float(w['radius_m'])}" mass="{float(w['mass_kg'])}"
              priority="1" friction="1.15 .002 .0001" solref=".006 1" rgba=".07 .08 .09 1"/>
      </body>""")
    return ''.join(parts) + f'<body name="{name}_markers">{"".join(decals)}</body></body>'


class CustomCart(Cart):
    """Roller approximation shared with Cart, with per-wheel Jacobians.

    A mixed fork uses a rate-limited heading servo at the hub. It changes
    the driven contact axis, without modelling linkage backlash or scrub.
    """
    def __init__(self, model, seat, spec, config=None, *, team=0):
        super().__init__(model, seat, config or parse_vehicle(spec['vehicle']), team=team)
        self.spec = spec
        self.profile = 'custom:' + spec['id']
        wheels = spec['wheels']
        self.hubs = np.array([w['hub_m'] for w in wheels])
        self.radii = np.array([w['radius_m'] for w in wheels])
        self._axes = np.array([w['spin_axis'] for w in wheels], dtype=float)
        if spec['drive'] == 'mecanum':
            # X roller pattern, FR FL RL RR. Mesh axles remain along Y.
            self._axes[:] = np.array([[-1, 1, 0], [1, 1, 0], [-1, 1, 0], [1, 1, 0]]) / math.sqrt(2)
        self._forks = [(j, math.atan2(-ax, ay)) for j, (ax, ay, _) in enumerate(self._axes)
                       if wheels[j]['steer']]
        self._mix = np.empty((4, 3))
        self.angle = np.zeros(4)
        self.steer = np.zeros(4)
        self._update_geometry()
        self._slides = [model.joint(f'cart_{seat}_slide{j}').qposadr[0] for j in range(4)]
        self._plates = [(j, n, p, half, model.geom(f'cart_{seat}_armor{j}').id if plate else self.shell)
                        for j, n, p, half, plate in _plates(spec)]
        self.armor_radius = max(np.linalg.norm(p) + math.hypot(*half) for _, _, p, half, _ in self._plates)

    def info(self):
        return dict(name=self.spec['name'], total_mass_kg=self.spec['mass_kg'],
                    wheels=self.spec['wheels'], hubs=self.hubs.tolist(), drive=self.spec['drive'],
                    sha256=self.spec['sha256']['model.glb'], sensors=self.spec['sensors'])

    def _update_geometry(self):
        u, v = self._axes[:, 1], -self._axes[:, 0]
        self._mix[:] = np.column_stack((u, v, self.hubs[:, 0]*v - self.hubs[:, 1]*u)) / self.radii[:, None]
        self._slope = (self._mix[:, :2] * self.radii[:, None]**2 *
                       (.5 * self.model.body_subtreemass[self.body_id] * -self.model.opt.gravity[2]))

    def restore_wheels(self, previous):
        self.angle[:] = previous.angle
        self.steer[:] = previous.steer
        self._axes[:] = previous._axes
        self._update_geometry()

    def reset(self):
        super().reset()
        self.angle.fill(0.)
        self.steer.fill(0.)
        for j, rest in self._forks:
            self._axes[j] = (-math.sin(rest), math.cos(rest), 0.)
        self._update_geometry()

    def drive(self, data, *command):
        if self._forks:
            f, l, turn, boost, brake = command[:5]
            x, y, yaw = drive_target(f, l, turn, boost, self.config)
            limit = 8. * self.model.opt.timestep
            for j, rest in self._forks:
                u, v = x - yaw*self.hubs[j, 1], y + yaw*self.hubs[j, 0]
                if not brake and math.hypot(u, v) > 1e-5:
                    delta = math.remainder(math.atan2(v, u) - rest - self.steer[j], math.pi)
                    self.steer[j] += min(limit, max(-limit, delta))
                    angle = self.steer[j] + rest
                    self._axes[j] = (-math.sin(angle), math.cos(angle), 0.)
            self._update_geometry()
        super().drive(data, *command)
        self.angle += self.wheel_rates * self.model.opt.timestep

    def telemetry(self, data):
        return dict(rpm=(self.wheel_rates * (30/math.pi)).round(3).tolist(),
                    angle=self.angle.round(6).tolist(), steer=self.steer.round(6).tolist(),
                    travel=data.qpos[self._slides].round(6).tolist())

    def armor_world(self, data):
        origin = data.xpos[self.body_id]
        rotation = data.xmat[self.body_id].reshape(3, 3)
        return [dict(index=i, geom=gid, normal=rotation @ normal, face=origin + rotation @ face,
                     tangent=rotation[:, 1-i % 2], up=rotation[:, 2], half=half)
                for i, normal, face, half, gid in self._plates]
