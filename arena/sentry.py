"""Mixed-drive desktop chassis. CAD order FR, FL, RL, RR, local FLU axes.

The frame includes the fixed upper load. Each slide carries one rolling
contact at its leveled CAD hub. Steering tires have a constrained axle, while
an omni can also roll freely across its drive direction. Contact coefficients,
joint armatures and control gains are simulation parameters.
"""
from dataclasses import dataclass
import json
from math import atan2, cos, hypot, isfinite, pi, remainder, sin
from pathlib import Path

import numpy as np

from .cart import CAMERA_FOV, CAMERA_PITCH, CAMERA_POS

LOCAL = Path(__file__).resolve().parents[1] / 'local-models'
INSTALLED = all((LOCAL / name).is_file() for name in ('sentry-model.json', 'sentry.glb'))
MAX_LINEAR = 1.8
MAX_ANGULAR = 2.4
LINEAR_SLEW = 3.5
ANGULAR_SLEW = 7.
# Simulator torque limits (N m). The drive loop acts on tread speed in m/s.
DRIVE_LIMIT = 3.
STEER_LIMIT = 2.5


def definition():
    if not INSTALLED:
        raise ValueError('哨兵模型未安装')
    return json.loads((LOCAL / 'sentry-model.json').read_text(encoding='utf8'))


def info(spec):
    """Send placement and animation metadata, leaving the dynamics server-side."""
    return dict(spec['chassis'], wheels=spec['wheels'], odin1=spec['odin1'])


def _vec(values):
    return ' '.join(map(str, values))


def _inertial(group):
    return (f'<inertial mass="{group["mass_kg"]}" pos="{_vec(group["com_m"])}" '
            f'fullinertia="{_vec(group["inertia_kg_m2"])}"/>')


def _motor(name, transmission, limit):
    return (f'<motor name="{name}" {transmission} ctrllimited="true" '
            f'ctrlrange="{-limit} {limit}"/>')


def _boxes(name, spec, group, origin=(0, 0, 0)):
    # CAD boxes are expressed in the frame, even for hub-local carriers.
    parts = []
    for b in spec['boxes']:
        if b['group'] == group:
            pos = _vec(v - o for v, o in zip(b['pos'], origin))
            parts.append(f'<geom name="{name}_{b["name"]}" type="box" pos="{pos}" '
                         f'size="{_vec(b["size"])}" priority="1" friction=".45 .002 .0001" '
                         f'solref=".004 1" margin=".001" rgba=".27 .33 .41 1"/>')
    return ''.join(parts)


def _preloads(spec):
    """Rest lengths balancing weight and pitch/roll moments at CAD ride height."""
    chassis = spec['chassis']
    xy = np.asarray(chassis['hubs'])[:, :2]
    support = np.vstack((np.ones(4), xy.T))
    moment = chassis['mass_kg'] * np.array([1., *chassis['com_m'][:2]])
    loads = np.linalg.lstsq(support, moment, rcond=None)[0]
    # The wheels and carriers are already supported by the contact patches.
    for j in range(4):
        loads[j] -= sum(spec['groups'][f'{part}{j}']['mass_kg'] for part in ('Carrier', 'Wheel'))
    return loads * 9.81 / spec['suspension']['stiffness']


def _assembly(i, spawn, spec, preload):
    x, y, floor, yaw = spawn
    name = f'cart_{i}'
    groups, suspension = spec['groups'], spec['suspension']
    z = floor + spec['chassis']['nominal_origin_height_m'] + .002
    parts = [f"""
    <body name="{name}" pos="{x} {y} {z}" euler="0 0 {yaw}">
      <freejoint name="{name}_root"/>
      {_inertial(groups['Frame'])}
      {_boxes(name, spec, 'Frame')}
      <camera name="{name}_camera" pos="{_vec(CAMERA_POS)}"
              xyaxes="0 -1 0 {-sin(CAMERA_PITCH)} 0 {cos(CAMERA_PITCH)}" fovy="{CAMERA_FOV}"/>
    """]
    motors, steering, exclude = [], [], []
    stiffness = suspension['stiffness']
    for j, wheel in enumerate(spec['wheels']):
        hub = wheel['hub_m']
        group = groups[f'Wheel{j}']
        carrier = f'Carrier{j}'
        parts.append(f"""
        <body name="{name}_carrier{j}" pos="{_vec(hub)}">
          <joint name="{name}_slide{j}" type="slide" axis="{_vec(suspension['axis'])}"
                 range="{_vec(suspension['travel'])}" limited="true" springref="{-preload[j]}"
                 stiffness="{stiffness}" damping="{suspension['damping']}" solreflimit=".005 1"/>
          {_inertial(groups[carrier])}
          {_boxes(name, spec, carrier, hub)}
          <body name="{name}_wheel{j}">""")
        spin = f'{name}_spin{j}'
        axis = _vec(wheel['spin_axis'])
        if wheel['type'] == 'fixed_omni':
            # Give the roller proxy the CAD axial inertia in every direction.
            # Only the parent-fixed drive axis is powered. This keeps spin
            # inertia constant as the contact rolls transversely.
            inertia = _vec([group['spin_inertia']] * 3)
            parts.append(f'<joint name="{spin}" type="ball" damping=".0004"/>'
                         f'<inertial mass="{group["mass_kg"]}" pos="0 0 0" diaginertia="{inertia}"/>')
            drive = f'jointinparent="{spin}" gear="{axis} 0 0 0"'
        else:
            # Steering precedes spin. The offset pivot moves the hub on a
            # small arc while the suspension guides stay fixed in azimuth.
            pivot = _vec(p - h for p, h in zip(wheel['steering_pivot_xy_m'], hub))
            steer = f'{name}_steer{j}'
            parts.append(f'<joint name="{steer}" type="hinge" pos="{pivot} 0" '
                         f'axis="{_vec(wheel["steering_axis"])}" armature=".0025"/>'
                         f'<joint name="{spin}" type="hinge" axis="{axis}" armature=".0006" damping=".0003"/>'
                         + _inertial(group))
            steering.append(_motor(steer, f'joint="{steer}"', STEER_LIMIT))
            drive = f'joint="{spin}"'
        parts.append(f"""
            <geom name="{name}_tread{j}" type="sphere" size="{wheel['radius_m']}" priority="2"
                  friction="1.25 .002 .0001" solref=".004 1" solimp=".98 .99 .001" rgba=".07 .08 .09 1"/>
          </body>
        </body>""")
        motors.append(_motor(f'{name}_drive{j}', drive, DRIVE_LIMIT))
        exclude.append(f'<exclude body1="{name}" body2="{name}_wheel{j}"/>')
    # Keep the four drive channels contiguous in CAD order for sampling.
    return ''.join(parts) + '</body>', ''.join(motors + steering), ''.join(exclude)


def build(spawns, spec):
    preload = _preloads(spec)
    bodies, motors, exclude = zip(*(_assembly(i, s, spec, preload) for i, s in enumerate(spawns)))
    return ''.join(bodies), (f'<actuator>{"".join(motors)}</actuator>'
                             f'<contact>{"".join(exclude)}</contact>')


@dataclass(frozen=True, slots=True)
class _Steering:
    pos: int
    vel: int
    motor: int
    rest: float
    pivot_x: float
    pivot_y: float


def _limit(value, maximum):
    return max(-maximum, min(maximum, value))


class SentryCart:
    def __init__(self, model, i, spec):
        name = f'cart_{i}'
        self.camera_name = name + '_camera'
        self.body_id = model.body(name).id
        root = model.joint(name + '_root')
        self.qpos_adr = int(root.qposadr[0])
        self.qvel_adr = int(root.dofadr[0])
        self.dt = float(model.opt.timestep)
        start = model.actuator(name + '_drive0').id
        self.motors = slice(start, start + 4)
        self.slides = []
        self.wheels = []
        for j, w in enumerate(spec['wheels']):
            self.slides.append(int(model.joint(f'{name}_slide{j}').qposadr[0]))
            ax, ay, _ = w['roll_direction']
            x, y, _ = w['hub_m']
            steer = None
            if w['type'] == 'steerable_tire':
                joint = model.joint(f'{name}_steer{j}')
                steer = _Steering(int(joint.qposadr[0]), int(joint.dofadr[0]),
                                  model.actuator(joint.name).id, atan2(ay, ax), *w['steering_pivot_xy_m'])
            self.wheels.append((x, y, ax, ay, w['radius_m'], steer))
        self.wheel_rates = np.zeros(4)
        self.steer_angles = np.zeros(4)
        self.angles = np.zeros(4)
        self.gyro_z = 0.
        self.reset()

    def reset(self):
        self.vx = self.vy = self.yaw = 0.
        self.angles.fill(0.)
        self.goal = [0.] * 4
        self.integral = [0.] * 4
        self.brake_time = [0.] * 4

    def _slew(self, forward, left, turn, boost, brake):
        if brake or not (isfinite(forward) and isfinite(left) and isfinite(turn)):
            self.vx = self.vy = self.yaw = 0.
            return
        tier = 1. if boost else .5
        speed = MAX_LINEAR * tier / max(1., hypot(forward, left))
        dx, dy = forward * speed - self.vx, left * speed - self.vy
        scale = min(1., LINEAR_SLEW * self.dt / max(hypot(dx, dy), 1e-12))
        self.vx += scale * dx
        self.vy += scale * dy
        delta = MAX_ANGULAR * tier * _limit(turn, 1.) - self.yaw
        self.yaw += _limit(delta, ANGULAR_SLEW * self.dt)

    def drive(self, data, forward, left, turn, boost, brake):
        # All feedback is from the same mj_step1 sample, before applying effort.
        self.wheel_rates[:] = data.actuator_velocity[self.motors]
        self.gyro_z = float(data.qvel[self.qvel_adr + 5])
        self._slew(forward, left, turn, boost, brake)
        for j, (x, y, ax, ay, radius, steer) in enumerate(self.wheels):
            if steer:
                pos, vel = steer.pos, steer.vel
                theta = self.steer_angles[j] = float(data.qpos[pos])
                rate = float(data.qvel[vel])
                c, s = cos(theta), sin(theta)
                dx, dy = x - steer.pivot_x, y - steer.pivot_y
                rx, ry = c * dx - s * dy, s * dx + c * dy
                x, y = steer.pivot_x + rx, steer.pivot_y + ry
                ax, ay = c * ax - s * ay, s * ax + c * ay
            # Translation plus yaw crossed with the current hub position.
            u, v = self.vx - y * self.yaw, self.vy + x * self.yaw
            if steer:
                if hypot(u, v) > 1e-5:
                    # Headings pi apart are equivalent. Take the shorter turn
                    # and let the signed projection reverse the wheel.
                    self.goal[j] = theta + remainder(atan2(v, u) - steer.rest - theta, pi)
                effort = 22. * (self.goal[j] - theta) - .48 * rate
                data.ctrl[steer.motor] = _limit(effort, STEER_LIMIT)
                # Steering also rolls the tire around its eccentric pivot.
                u -= rate * ry
                v += rate * rx

            speed = ax * u + ay * v
            omega = float(self.wheel_rates[j])
            self.angles[j] += omega * self.dt
            error = speed - radius * omega
            # Keep the initial stop free of integral windup. After 100 ms
            # of slow rolling under brake, let the bounded integral resist
            # grade-induced creep even outside the initial 2 cm/s band.
            slow_brake = brake and abs(error) < .16
            self.brake_time[j] = self.brake_time[j] + self.dt if slow_brake else 0.
            holding = self.brake_time[j] >= .1
            if abs(speed) < .25 and abs(error) < (.02 if brake and not holding else .25):
                gain = 1200 if holding else 550
                self.integral[j] = _limit(self.integral[j] + gain * radius * error * self.dt, .9)
            else:
                self.integral[j] = 0.
            force = 110 * error
            if brake:
                # Cap longitudinal braking so the asymmetric traction still
                # leaves some authority to damp yaw at each rolling axis.
                force = _limit(force, 32.) - 470 * self.gyro_z * (x * ay - y * ax)
            effort = radius * force + self.integral[j]
            data.ctrl[self.motors.start + j] = _limit(effort, DRIVE_LIMIT)

    def telemetry(self, data):
        return dict(angle=self.angles.round(6).tolist(),
                    travel=data.qpos[self.slides].round(6).tolist(),
                    steer=self.steer_angles.round(6).tolist(),
                    rpm=(self.wheel_rates * (30 / pi)).round(3).tolist())
