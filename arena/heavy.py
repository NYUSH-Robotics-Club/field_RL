"""Heavy CAD mecanum cart. Offline motion only, with an inert detachable load."""
from dataclasses import dataclass
from functools import lru_cache
import json
from math import cos, hypot, isfinite, pi, sin, sqrt
from pathlib import Path

import mujoco as mj
import numpy as np

from .cart import Cart, CAMERA_FOV, parse_vehicle
from .fiducials import MARKER_ASSET, led_geom_ids, marker, set_fiducial_lit
from .heavy_arm import transfer
from .heavy_vr import Teleop
from .sentry import _inertial, _motor, _preloads, _vec, SentryCart

ROOT = Path(__file__).resolve().parents[1]
LOCAL = ROOT/'local-models'
INSTALLED = all((LOCAL/name).is_file() for name in ('heavy.glb', 'heavy-model.json'))
SHOOTER_INSTALLED = False
PERIOD_US = 2000
FRAME_US = 120000
DURATION = 3900  # 7.8 seconds at 500 Hz


def definition():
    if not INSTALLED:
        raise ValueError('重装模型未安装')
    return json.loads((LOCAL/'heavy-model.json').read_bytes())


@lru_cache
def defaults():
    return parse_vehicle(json.loads((ROOT/'profiles/heavy-ethercat.json').read_bytes()))


def info(spec):
    return dict(spec['chassis'], name='重装', wheels=spec['wheels'], arm=spec['arm'],
                armor=spec['armor'], controller='Heavy EtherCAT', sha256=spec['hash'])


def rules(spec):
    return dict(robot=dict(hp=400, ammo_free=0, ammo_initial=0, heat_max=0, heat_cooling_per_s=0,
                           chassis_power_limit_w=100, chassis_power_buffer_j=60,
                           parking_brake=dict(wheel_damping_nm_s_rad=.3)),
                scoring={}, armor=spec['armor'])


@dataclass(slots=True)
class RMSample:
    sequence: int
    age_us: int = 0
    forward: float = 0.
    left: float = 0.
    ccw: float = 0.
    speed: float = 0.
    yaw_rate: float = 0.
    boost: bool = False
    brake: bool = False
    valid: bool = True


@dataclass(slots=True)
class RMClock:
    last_sequence: int = 0
    ticks: int = 0
    remainder_us: int = 0
    seen: bool = False
    status: int = 0
    command: tuple = (0., 0., 0.)
    valid: bool = False


@dataclass(slots=True)
class RMCycle:
    tick: int
    dt: float
    sample: RMSample
    previous: tuple


class HeavyEthercatController:
    """In-memory counterpart of cycle.h. Status codes are the RMStatus values."""
    def __init__(self, config=None):
        self.config = config or defaults()
        self.clock = RMClock()

    def mobility(self, cycle):
        cmd, cfg = cycle.sample, self.config
        x, y, w = cycle.previous
        tier = 1. if cmd.boost else .5
        norm = hypot(cmd.forward, cmd.left)
        goal = cfg.max_linear_mps*tier*min(1., norm)
        goal = max(0., goal-.2*max(0., cmd.speed-goal))
        k = goal/norm if norm else 0.
        dx, dy = cmd.forward*k-x, cmd.left*k-y
        bound = cfg.linear_accel_mps2*cycle.dt
        gain = bound/max(bound, hypot(dx, dy))
        turn = cmd.ccw*tier*cfg.max_angular_radps
        if cmd.yaw_rate > turn > 0:
            turn = max(0., turn-.2*(cmd.yaw_rate-turn))
        elif cmd.yaw_rate < turn < 0:
            turn = min(0., turn+.2*(turn-cmd.yaw_rate))
        limit = cfg.angular_accel_radps2*cycle.dt
        return x+gain*dx, y+gain*dy, w+max(-limit, min(limit, turn-w))

    def _clear(self, status):
        c = self.clock
        c.status, c.valid, c.remainder_us, c.command = status, False, 0, (0., 0., 0.)
        return c.command

    def advance(self, elapsed_us, sample):
        c, s = self.clock, sample
        if s is None:
            return self._clear(3)
        gap = (s.sequence-c.last_sequence) & 0xffffffff
        if c.seen and not 0 < gap <= 0x7fffffff:
            return self._clear(5)
        c.seen, c.last_sequence = True, s.sequence
        if not 0 < elapsed_us <= FRAME_US:
            return self._clear(6)
        if s.valid != 1 or not 0 <= s.age_us <= FRAME_US:
            return self._clear(4)
        if (not all(-1 <= x <= 1 for x in (s.forward, s.left, s.ccw)) or
                not isfinite(s.speed) or s.speed < 0 or not isfinite(s.yaw_rate)
                or s.boost not in (0, 1) or s.brake not in (0, 1)):
            return self._clear(3)
        count, c.remainder_us = divmod(c.remainder_us+elapsed_us, PERIOD_US)
        if s.brake:
            c.ticks = (c.ticks+count) & 0xffffffff
            c.command, c.valid, c.status = (0., 0., 0.), True, 1
            return c.command
        c.status = 0 if count else 2
        for _ in range(count):
            c.ticks = (c.ticks+1) & 0xffffffff
            v = self.mobility(RMCycle(c.ticks, .002, s, c.command))
            if not (v and v[0]**2+v[1]**2 <= 25 and -12 <= v[2] <= 12):
                return self._clear(7)
            c.command, c.valid = v, True
        return c.command

    def step(self, dt, speed, yaw_rate, forward, left, ccw, boost=False, brake=False):
        sample = RMSample((self.clock.last_sequence+1) & 0xffffffff, 0, forward, left, ccw,
                          speed, yaw_rate, boost, brake)
        return self.advance(int(dt*1e6+.5) if 0 < dt <= .12 else 0, sample)


def _assembly(i, spawn, team, spec, preload):
    name = f'cart_{i}'
    x, y, floor, yaw = spawn
    g, sus, arm = spec['groups'], spec['suspension'], spec['arm']
    z = floor - spec['chassis']['ground_z_m'] + .002
    parts = [f'<body name="{name}" pos="{x} {y} {z}" euler="0 0 {yaw}">'
             f'<freejoint name="{name}_root"/>{_inertial(g["Frame"])}'
             f'<camera name="{name}_camera" pos=".24 0 .20" xyaxes="0 -1 0 .139 0 .990" fovy="{CAMERA_FOV}"/>']
    motors, excludes, decals = [], [], []

    def boxes(group):
        for box in spec['boxes']:
            if box['group'] == group:
                parts.append(f'<geom name="{name}_{box["name"]}" type="box" pos="{_vec(box["pos"])}" '
                             f'size="{_vec(box["size"])}" friction=".45 .002 .0001" '
                             'solref=".004 1" rgba=".23 .3 .38 1"/>')

    boxes("Frame")
    for j, plate in enumerate(spec['armor']['plates']):
        normal, up = np.array(plate['normal']), np.array(plate['up'])
        width, thickness, height = plate['size']
        center = np.array(plate['center'])
        axes = _vec([*normal, *np.cross(up, normal)])
        parts.append(f'<geom name="{name}_panel{j}" type="box" pos="{_vec(center)}" xyaxes="{axes}" '
                     f'size="{thickness/2} {width/2} {height/2}" rgba=".12 .14 .18 1"/>')
        decals.append(marker(f'{name}_marker{j}', team, center+normal*thickness/2, normal, up))
    parts.append(f'<body name="{name}_markers">{"".join(decals)}</body>')
    for j, w in enumerate(spec['wheels']):
        carrier, spin = f'Carrier{j}', f'{name}_spin{j}'
        wheel = g[f'Wheel{j}']
        # The ball joint's diagonal axis transmits torque. The perpendicular
        # component rolls freely, representing the passive 45-degree rollers.
        axis = np.array([np.sign(w['roller_angle_deg']), 1., 0.])/sqrt(2)
        parts.append(f'<body name="{name}_carrier{j}" pos="{_vec(w["hub_m"])}">'
                     f'<joint name="{name}_slide{j}" type="slide" axis="0 0 1" limited="true" '
                     f'range="{_vec(sus["travel"])}" stiffness="{sus["stiffness"]}" '
                     f'damping="{sus["damping"]}" springref="{-preload[j]}"/>{_inertial(g[carrier])}')
        boxes(carrier)
        parts.append(f'<body name="{name}_wheel{j}"><joint name="{spin}" type="ball" damping=".0006"/>'
                     f'<inertial mass="{wheel["mass_kg"]}" pos="0 0 0" '
                     f'diaginertia="{_vec([wheel["spin_inertia"]]*3)}"/>'
                     f'<geom name="{name}_tread{j}" type="sphere" size="{w["radius_m"]}" priority="2" '
                     'friction="1.25 .002 .0001" solref=".004 1" solimp=".98 .99 .001" '
                     'rgba=".07 .08 .09 1"/></body></body>')
        motors.append(_motor(f'{name}_drive{j}', f'jointinparent="{spin}" gear="{_vec(axis)} 0 0 0"',
                             defaults().wheel_torque_nm))
        excludes.append(f'<exclude body1="{name}" body2="{name}_wheel{j}"/>')

    parts.append(f'<body name="{name}_HeadDock">{_inertial(g["HeadDock"])}</body>')
    for j, ref in zip(arm['joints'], arm['standby_rad']):
        node = j['node']
        quat = _vec([cos(ref/2), *(sin(ref/2)*np.array(j['axis']))])
        parts.append(f'<body name="{name}_{node}" pos="{_vec(j["pivot_m"])}" quat="{quat}">'
                     f'<joint name="{name}_{j["name"]}" axis="{_vec(j["axis"])}" limited="true" '
                     f'range="{_vec(j["range_rad"])}" ref="{ref}" armature=".1"/>{_inertial(g[node])}')
    for jaw, sign in [('JawA', -1), ('JawB', 1)]:
        parts.append(f'<body name="{name}_{jaw}"><joint name="{name}_{jaw}" type="slide" '
                     f'axis="{sign} 0 0" armature=".1"/>{_inertial(g[jaw])}</body>')
    parts.append('</body>'*len(arm['joints']))
    # Three chassis-relative translational constraints preserve the level key.
    parts.append(f'<body name="{name}_DetachHead" pos="{_vec(arm["stow_m"])}">')
    for code, axis in zip('xyz', np.eye(3)):
        parts.append(f'<joint name="{name}_head_{code}" type="slide" axis="{_vec(axis)}" armature="1"/>')
    parts.append(_inertial(g['DetachHead']))
    boxes("DetachHead")
    parts.append('</body></body>')
    return ''.join(parts), ''.join(motors), ''.join(excludes)


def build_parts(seats, spec, shooter=None, gimbal=None):
    preload = _preloads(spec)
    bodies, motors, excludes = zip(*(_assembly(i, spawn, team, spec, preload) for i, spawn, team in seats))
    return list(bodies), motors, excludes, ''


def build(spawns, spec=None):
    seats = [(i, s, int(i >= len(spawns)//2)) for i, s in enumerate(spawns)]
    bodies, motors, contact, _ = build_parts(seats, spec or definition())
    return ''.join(bodies), (MARKER_ASSET + '<contact>' + ''.join(contact) + '</contact>'
                             '<actuator>' + ''.join(motors) + '</actuator>')


class HeavyCart:
    """Independent per-seat motion, encoder and transfer clock."""
    profile = 'heavy'
    projectile_type = gimbal = None
    ball_stage = ()
    info = staticmethod(info)
    armor_vision = Cart.armor_vision
    armor_world = SentryCart.armor_world
    flying = Cart.flying
    projectiles = Cart.projectiles
    begin_flight_step = Cart.begin_flight_step
    enable = Cart.enable
    observe_disabled = Cart.observe_disabled

    def __init__(self, model, i, spec, shooter=None, gimbal=None, *, team=0):
        self.model, self.index, self.spec, self.team = model, i, spec, team
        self.referee = None
        self.disabled = self.limping = False
        self.config = defaults()
        self.dt = model.opt.timestep
        name = f'cart_{i}'
        self.camera_name = name+'_camera'
        self.body_id = model.body(name).id
        self.led_geom_ids = led_geom_ids(model, i)
        SentryCart._init_armor(self, name, spec)
        root = model.joint(name+'_root')
        self.qpos_adr, self.qvel_adr = int(root.qposadr[0]), int(root.dofadr[0])
        start = model.actuator(name+'_drive0').id
        self.motors = self.chassis_motors = slice(start, start+4)
        slides = [model.joint(f'{name}_slide{j}').id for j in range(4)]
        self.slide_ids = np.array(slides)
        self.body_ids = np.flatnonzero(model.body_rootid == self.body_id)
        self.stock_mass = model.body_mass[self.body_ids]
        self.stock_inertia = model.body_inertia[self.body_ids]
        self.slides = model.jnt_qposadr[slides]
        self.stock_refs = model.qpos_spring[self.slides]
        self.wheel_dofs = [int(model.jnt_dofadr[s])+k for s in slides for k in (1, 2, 3)]
        self.running_damping = model.dof_damping[self.wheel_dofs]
        rows = []
        for w in spec['wheels']:
            x, y, _ = w['hub_m']
            s = np.sign(w['roller_angle_deg'])
            rows.append(np.array([1., -s, -y-s*x])/(sqrt(2)*w['radius_m']))
        self.mix = np.array(rows)
        self.angles, self.wheel_rates = np.zeros(4), np.zeros(4)
        self.arm = spec['arm']
        joint = model.joint(name+'_arm_base_yaw')
        q, v = int(joint.qposadr[0]), int(joint.dofadr[0])
        self.arm_q, self.arm_v = slice(q, q+10), slice(v, v+10)
        self.reset()

    def reset(self):
        self.enable()
        self.controller = HeavyEthercatController(self.config)
        self.angles.fill(0.)
        self.wheel_rates.fill(0.)
        self.gyro_z = 0.
        self.phase = self.direction = 0
        self.vr = Teleop(self.arm, self.dt)
        self._pose()
        self.joint_rates = np.zeros_like(self.pose)

    def set_vehicle(self, cfg=None):
        """Scale complete mass uniformly, keeping CAD mass fractions and moments."""
        cfg = cfg or defaults()
        m = self.model
        stock = defaults()
        factor = cfg.chassis_mass_kg / stock.chassis_mass_kg
        # Scale from the immutable CAD baseline so repeated rollbacks are exact.
        m.body_mass[self.body_ids] = self.stock_mass * factor
        m.body_inertia[self.body_ids] = self.stock_inertia * factor
        m.jnt_stiffness[self.slide_ids] = cfg.spring_n_per_m
        m.dof_damping[m.jnt_dofadr[self.slide_ids]] = cfg.damping_ns_per_m
        m.qpos_spring[self.slides] = self.stock_refs * (factor * stock.spring_n_per_m / cfg.spring_n_per_m)
        m.actuator_ctrlrange[self.motors] = [-cfg.wheel_torque_nm, cfg.wheel_torque_nm]
        mj.mj_setConst(m, mj.MjData(m))
        self.config = self.controller.config = cfg

    def disable(self, data, *, limp=False):
        if not self.disabled or self.limping != limp:
            set_fiducial_lit(self.model, self.led_geom_ids, False, self.team)
            self.model.dof_damping[self.wheel_dofs] = self.running_damping if limp else .3
            self.controller = HeavyEthercatController(self.config)
            self.vr.exit()
            self.disabled, self.limping = True, limp
        data.ctrl[self.motors] = 0.

    @property
    def head_mounted(self):
        if self.vr.motion and not self.vr.coast:
            return self.vr.mode == "dock"
        return self.phase >= 2750

    @property
    def state(self):
        if self.direction < 0:
            return 'DETACHING'
        if not self.direction:
            if self.vr.motion and self.vr.mode == 'carry':
                return 'CARRYING'
            return 'MOUNTED' if self.head_mounted else 'STOWED'
        return 'PICKING' if self.phase < 1150 else 'LIFTING' if self.phase < 2250 else 'DOCKING'

    def heavy_head(self, action='toggle'):
        if action not in ('mount', 'detach', 'toggle'):
            raise ValueError('无效装头指令')
        if self.disabled or self.direction:
            return False
        if self.vr.motion:
            self.vr.resume(self, action)
            return True
        if action == ('mount' if self.head_mounted else 'detach'):
            return False
        self.direction = -1 if self.head_mounted else 1
        return True

    def _pose(self):
        self.set_pose(*transfer(self.arm, self.phase*.002))

    def set_pose(self, q, head, clamp):
        self.head, self.clamp = head, clamp
        gap = self.arm['finger_travel_m']*self.clamp
        delta = [x-y for x, y in zip(self.head, self.arm['stow_m'])]
        self.pose = np.array([*q, gap, gap, *delta])

    def prepare(self, data):
        # Prescribe joint positions before the contact solve. Supply the
        # derivative so moving masses contribute velocity-dependent forces.
        old = self.pose
        if self.vr.motion and not self.disabled:
            self.vr.step(self)
        elif self.direction and not self.disabled:
            self.phase += self.direction
            if self.phase in (0, DURATION):
                self.direction = 0
            self._pose()
        data.qpos[self.arm_q] = self.pose
        self.joint_rates = (self.pose-old)/self.dt
        data.qvel[self.arm_v] = self.joint_rates

    def constrain(self, data):
        data.qpos[self.arm_q] = self.pose
        data.qvel[self.arm_v] = self.joint_rates

    def drive(self, data, forward, left, turn, boost, brake, feed=False, fire=False,
              velocity_cmd=False, velocity=False):
        self.gyro_z = float(data.qvel[self.qvel_adr+5])
        cfg = self.config
        if velocity or velocity_cmd:
            # Live Worker targets use SI units. Preserve the older pre-ramped API.
            if brake or not all(map(isfinite, (forward, left, turn))):
                forward = left = turn = 0.
            k = cfg.max_linear_mps/max(cfg.max_linear_mps, hypot(forward, left))
            target = (forward*k, left*k, np.clip(turn, -cfg.max_angular_radps, cfg.max_angular_radps))
            if velocity and not brake:
                x, y, w = self.controller.clock.command
                dx, dy = target[0]-x, target[1]-y
                gain = min(1., cfg.linear_accel_mps2*self.dt / max(hypot(dx, dy), 1e-12))
                dw = cfg.angular_accel_radps2*self.dt
                target = (x+gain*dx, y+gain*dy, w+max(-dw, min(dw, target[2]-w)))
            self.controller.clock.command = target
        else:
            speed = hypot(*data.qvel[self.qvel_adr:self.qvel_adr+2])
            target = self.controller.step(self.dt, speed, self.gyro_z, forward, left, turn, boost, brake)
        rates = data.actuator_velocity[self.motors]
        self.wheel_rates[:] = rates*sqrt(2)
        self.angles += self.wheel_rates*self.dt
        error = self.mix@target - rates
        torque = (.36 if brake else .24)*error
        data.ctrl[self.motors] = np.clip(torque, -cfg.wheel_torque_nm, cfg.wheel_torque_nm)

    def telemetry(self, data):
        progress = self.phase/DURATION
        if self.direction < 0:
            progress = 1.-progress
        arm = dict(state=self.state, head_mounted=self.head_mounted, progress=progress,
                   joints={j['name']: float(a) for j, a in zip(self.arm['joints'], self.pose)},
                   clamp=self.clamp, head_pose_local=list(self.head), **self.vr.telemetry(self))
        return dict(angle=self.angles.round(6).tolist(), travel=data.qpos[self.slides].round(6).tolist(),
                    rpm=(self.wheel_rates*(30/pi)).round(3).tolist(), arm=arm,
                    ethercat=dict(status=self.controller.clock.status, ticks=self.controller.clock.ticks))
