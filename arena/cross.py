"""Four independent, chassis-fixed drive axes and four passive suspension slides."""
import json
from math import cos,sin,sqrt
from pathlib import Path

import numpy as np

from .cart import CAMERA_POS, CAMERA_PITCH, CAMERA_FOV, PROFILES
from .cross_motion import WHEELS, MAX_EFFORT, SOURCE_REVISION

LOCAL = Path(__file__).resolve().parents[1] / 'local-models'
INSTALLED = all((LOCAL/name).is_file() for name in ('cross-model.json','cross.glb'))
ROOM_PROFILES = (*PROFILES,'cross') if INSTALLED else PROFILES


def definition():
    if not INSTALLED:
        raise ValueError('未安装本地底盘')
    return json.loads((LOCAL/'cross-model.json').read_text(encoding='utf8'))


def vec(values):
    return ' '.join(format(float(v),'.12g') for v in values)


def inertial(group):
    return (f'<inertial mass="{float(group["mass_kg"])}" pos="{vec(group["com_m"])}" '
            f'fullinertia="{vec(group["inertia_kg_m2"])}"/>')


def assembly(i, spawn, spec):
    """Return body XML, actuator entries and excluded intra-vehicle pairs."""
    x,y,floor,yaw = map(float,spawn)
    g,c,s = spec['groups'],spec['chassis'],spec['suspension']
    name = f'cart_{i}'
    parts = [f"""
    <body name="{name}" pos="{x} {y} {floor+.17}" euler="0 0 {yaw}">
      <freejoint name="{name}_root"/>
      {inertial(g['Frame'])}
      <geom name="{name}_shell" type="box" size=".247 .247 .024" pos="0 0 -.059"
            rgba=".15 .20 .26 1" friction=".55 .005 .001"/>
      <camera name="{name}_camera" pos="{vec(CAMERA_POS)}"
              xyaxes="0 -1 0 {-sin(CAMERA_PITCH)} 0 {cos(CAMERA_PITCH)}" fovy="{CAMERA_FOV}"/>
    """]
    for box in spec['boxes']:
        parts.append(f'<geom type="box" pos="{vec(box["pos"])}" size="{vec(box["size"])}" rgba=".29 .36 .44 1"/>')
    actuators,exclude = [],[]
    for j,code in enumerate(WHEELS):
        hub = c['hubs'][j]
        axle = [-1/sqrt(2) if j%2==0 else 1/sqrt(2),1/sqrt(2),0]
        w = g[f'Wheel{j}']
        # A sphere rolls freely in the passive direction. Its angular inertia
        # is isotropic so its powered axis remains fixed in the carrier frame.
        parts.append(f"""
        <body name="{name}_carrier{j}" pos="{vec(hub)}">
          <joint name="{name}_slide{j}" type="slide" axis="0 0 1" limited="true"
                 range="{vec(s['travel'])}" stiffness="{float(s['stiffness'])}" damping="{float(s['damping'])}"/>
          {inertial(g[f'Carrier{j}'])}
          <body name="{name}_wheel{j}">
            <joint name="{name}_spin{j}" type="ball" damping=".0006"/>
            <inertial pos="0 0 0" mass="{float(w['mass_kg'])}" diaginertia="{vec([w['spin_inertia']]*3)}"/>
            <geom type="sphere" size="{float(c['radius_m'])}" priority="1" friction="1.15 .002 .0001"
                  solref=".006 1" rgba=".07 .08 .09 1"/>
          </body>
        </body>""")
        actuators.append(f'<motor name="{name}_{code}" jointinparent="{name}_spin{j}" '
                         f'gear="{vec(axle)} 0 0 0" ctrllimited="true" ctrlrange="{-MAX_EFFORT} {MAX_EFFORT}"/>')
        exclude.append(f'<exclude body1="{name}" body2="{name}_wheel{j}"/>')
    return ''.join(parts)+'</body>', ''.join(actuators), ''.join(exclude)


def build(spawns, spec):
    bodies,motors,contact = zip(*(assembly(i,s,spec) for i,s in enumerate(spawns)))
    return ''.join(bodies), '<contact>'+''.join(contact)+'</contact><actuator>'+''.join(motors)+'</actuator>'


class CrossCart:
    def __init__(self, model, i, spec):
        from .cross_native import new_controller
        self.controller = new_controller()
        self.dt = float(model.opt.timestep)
        name = f'cart_{i}'
        self.camera_name = name+'_camera'
        self.body_id = model.body(name).id
        root = model.joint(name+'_root')
        self.qpos_adr = int(root.qposadr[0])
        self.qvel_adr = int(root.dofadr[0])
        ids = [model.actuator(f'{name}_{k}').id for k in WHEELS]
        if ids != list(range(ids[0],ids[0]+4)):
            raise ValueError('Wheel actuators out of order')
        self.motors = slice(ids[0],ids[-1]+1)
        self.slides = [int(model.joint(f'{name}_slide{j}').qposadr[0]) for j in range(4)]
        self.angles = np.zeros(4)
        self.time = -1.
        self.command = None

    def drive(self, data, forward, left, turn, boost, brake):
        if data.time<=self.time:
            self.controller.reset()
            self.angles.fill(0.)
        self.time = data.time
        rates = data.actuator_velocity[self.motors]
        self.angles += self.dt*rates
        self.command = self.controller.step(self.dt,forward,left,turn,boost,brake,rates)
        data.ctrl[self.motors] = self.command.torques

    def telemetry(self, data):
        return dict(targets=[round(float(t),5) for t in self.command.targets],
                    torques=data.actuator_force[self.motors].round(5).tolist(),
                    rates=data.actuator_velocity[self.motors].round(5).tolist(),
                    angles=self.angles.round(5).tolist(), slides=data.qpos[self.slides].round(6).tolist(),
                    limited=bool(self.command.limited))

    def info(self,spec):
        return dict(spec['chassis'],revision=SOURCE_REVISION,
                    controller='C++' if self.controller.native else 'Python',
                    order=WHEELS)
