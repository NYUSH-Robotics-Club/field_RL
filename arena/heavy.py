"""Heavy CAD mecanum cart with VR/auto arm docking and head-gated 42 mm launcher."""
import xml.etree.ElementTree as ET
from copy import deepcopy
from dataclasses import dataclass
from functools import lru_cache
from itertools import combinations
import json
from math import atan2, cos, dist, hypot, isfinite, pi, sin, sqrt
from pathlib import Path

import mujoco as mj
import numpy as np

from . import cross, sentry, sentry_gimbal
from .cart import Cart, CAMERA_FOV, parse_vehicle
from .fiducials import MARKER_ASSET, led_geom_ids, marker, set_fiducial_lit
from . import heavy_arm as kin
from .heavy_arm import SERVICE, index, STAGE_XY, DURATION, LATCH, PICK, OVER, forward, solve, transfer, workspace, reachable
from .heavy_vr import Teleop
from .heavy_clearance import Clearance
from .heavy_dock import Dock, ARM_SERVO, servo_constraints
from .sentry import _inertial, _motor, _vec, SentryCart

ROOT = Path(__file__).resolve().parents[1]
LOCAL = ROOT/'local-models'
INSTALLED = all((LOCAL/name).is_file() for name in ('heavy.glb', 'heavy-model.json', 'heavy-hulls.npz'))
SHOOTER_INSTALLED = INSTALLED and cross.SHOOTER_INSTALLED
PERIOD_US = 2000
FRAME_US = 120000


# Mounted head pivots from local-models/heavy-head-geometry.json (vehicle FLU).
HEAVY_YAW_PIVOT_M = (0., 0., .05813981443)
HEAVY_PITCH_PIVOT_M = (-.025, 0., .23813981443)
HEAVY_PITCH_RANGE_RAD = (-0.28, 0.52)
# Neutral p162 axis and end of p189 in the p19 pitch frame.
HEAVY_MUZZLE_TIP_LOCAL_M = (.29372451, -.001230633, .0375)
HEAVY_LAUNCHER_MOUNT_M = (-.113, -.001230633, -.0525)


def definition():
    if not INSTALLED:
        raise ValueError('重装模型未安装')
    return json.loads((LOCAL/'heavy-model.json').read_bytes())


def shooter_definition():
    if not SHOOTER_INSTALLED:
        return None
    spec = deepcopy(cross.shooter_definition())
    ref = json.loads((LOCAL/'heavy-shooter.json').read_bytes()) if (LOCAL/'heavy-shooter.json').is_file() else {}
    spec['name'] = '重装 42mm 模块化发射机构'
    spec['projectile']['type'] = 'large'
    spec['projectile']['count'] = 8
    # 4900 rpm at 30 mm friction wheel radius -> ~15.39 m/s (< 16.5 m/s RM 2027 42mm limit).
    spec['control']['friction_target_rpm'] = 4900
    spec['control']['feed_target_rpm'] = 1200
    spec['feed'].update(fire_speed_rpm=4890, nip_x_m=.248,
                        muzzle_x_m=HEAVY_MUZZLE_TIP_LOCAL_M[0]-HEAVY_LAUNCHER_MOUNT_M[0])
    spec['feed']['ball_pitch_m'] = 0.048
    robot_cfg = ref.get('robot', {})
    spec['robot'].update({
        'chassis_type': '重装四轮麦轮',
        'level': 1,
        'hp': float(robot_cfg.get('hp', 400)),
        'ammo_initial': int(robot_cfg.get('ammo_per_match', 100)),
        'ammo_free': 200,
        'chassis_power_limit_w': float(robot_cfg.get('chassis_power_limit_w', 100.0)),
        'chassis_power_buffer_j': float(robot_cfg.get('chassis_power_buffer_j', 60.0)),
        'launcher_type': '重装 42mm 模块化发射机构',
        'launcher_level': 1,
        'heat_max': float(robot_cfg.get('heat_max', 200)),
        'heat_cooling_per_s': float(robot_cfg.get('heat_cooling_per_s', 40)),
    })
    spec['armor']['plates'] = deepcopy(definition()['armor']['plates'])
    return spec


def gimbal_definition():
    g = deepcopy(sentry_gimbal.default_spec())
    g['name'] = '重装双轴云台'
    g['kinematics']['yaw_pivot_m'] = list(HEAVY_YAW_PIVOT_M)
    g['kinematics']['pitch_pivot_m'] = list(HEAVY_PITCH_PIVOT_M)
    g['kinematics']['launcher_mount_m'] = list(HEAVY_LAUNCHER_MOUNT_M)
    g['kinematics']['muzzle_tip_local_m'] = list(HEAVY_MUZZLE_TIP_LOCAL_M)
    for code, group in [('pitch', 'PitchCradle'), ('yaw', 'YawCradle')]:
        body = definition()['groups'][group]
        g['kinematics']['masses'][code].update(mass_kg=body['mass_kg'], com_m=body['com_m'],
                                               diaginertia_kg_m2=body['inertia_kg_m2'][:3])
    # Reflected drive inertia, independent of the CAD mass budget.
    g['kinematics']['masses']['rotor_inertia_kg_m2'] = .09
    for axis in g['axes'].values():
        axis.update(kp=38., kd=3.4)
    g['axes']['pitch']['joint_range_rad'] = list(HEAVY_PITCH_RANGE_RAD)
    return g


@lru_cache
def defaults():
    return parse_vehicle(json.loads((ROOT/'profiles/heavy-ethercat.json').read_bytes()))


def info(spec, shooter=None, gimbal=None, total_mass_kg=None):
    out = dict(spec['chassis'], name='重装', wheels=spec['wheels'], arm=spec['arm'],
               armor=spec['armor'], controller='Heavy EtherCAT', sha256=spec['hash'])
    if total_mass_kg is not None:
        out['total_mass_kg'] = float(total_mass_kg)
    if shooter:
        geo = cross.launcher_geometry(shooter, 0.30)
        out['launcher'] = dict(
            magazine=[geo['magazine_x'], 0., geo['ball_z']],
            chain=[geo['start'], geo['end']],
            nip=[geo['nip_x'], 0., geo['ball_z']],
            muzzle=[geo['muzzle_x'], 0., geo['ball_z']],
            height=geo['ball_z'],
            frame_bottom=geo['frame_bottom'],
            deck=geo['deck_z'],
            mount=list(geo['mount']),
            half=geo['half'],
            friction_radius=geo['wheel_radius'],
            friction_y=geo['wheel_y'],
            friction_half=geo['wheel_half'],
            sprocket_radius=geo['sprocket_radius'],
            link_count=geo['link_count'],
            link_length=geo['link_length'],
            link_width=geo['link_width'],
            link_thickness=geo['link_thickness'],
            projectile_radius=geo['radius'],
            projectile_count=geo['count'],
            projectile_type=geo['type'],
        )
    if gimbal:
        kin = gimbal['kinematics']
        out['gimbal'] = dict(
            yaw_pivot=list(kin['yaw_pivot_m']),
            pitch_pivot=list(kin['pitch_pivot_m']),
            launcher_mount=list(kin['launcher_mount_m']),
            muzzle_tip=list(kin['muzzle_tip_local_m']),
            axes={code: dict(axis=list(cfg['joint_axis']),
                             range=list(cfg['joint_range_rad']) if cfg['joint_range_rad'] else None)
                  for code, cfg in gimbal['axes'].items()},
        )
    return out


def rules(spec):
    return shooter_definition() or dict(
        robot=dict(hp=400, ammo_free=0, ammo_initial=0, heat_max=0, heat_cooling_per_s=0,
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


def _projectiles(name, spawn, shooter, geo, gimbal, ground_z):
    """Top-level free bodies for the 42 mm projectile pool."""
    x, y, floor, yaw = spawn
    z_base = floor - ground_z + .002
    pitch_pivot = gimbal['kinematics']['pitch_pivot_m']
    mount = gimbal['kinematics']['launcher_mount_m']
    sx = float(pitch_pivot[0]) + float(mount[0]) + geo['magazine_x']
    sy = float(pitch_pivot[1]) + float(mount[1])
    sz = float(pitch_pivot[2]) + float(mount[2]) + geo['ball_z']
    c, s = cos(yaw), sin(yaw)
    wx, wy, wz = x + c * sx - s * sy, y + s * sx + c * sy, z_base + sz
    friction = _vec(shooter['projectile']['friction'])
    return ''.join(
        f"""
    <body name="{name}_ball{index}" pos="{wx:.9g} {wy:.9g} {wz:.9g}">
      <freejoint name="{name}_ball{index}_root"/>
      <geom name="{name}_ball{index}" type="sphere" size="{geo['radius']:.6g}" mass="{geo['mass']:.6g}"
            condim="6" priority="2" group="3" contype="0" conaffinity="0"
            friction="{friction}" solref=".01 .5" rgba=".85 .95 1 1"/>
    </body>"""
        for index in range(geo['count'])
    )


def staging(spawns, profiles, field):
    """Reserve the inside lane next to each existing corner. Never move custom test grids."""
    stages = {}
    for team, sign in enumerate((1, -1)):
        seats = [i for i, p in enumerate(profiles) if p == 'heavy' and int(i >= len(profiles)//2) == team]
        if field == 'ul3' and seats:
            i = seats.pop(0)
            # Present the right side of the arm to the existing table.
            # Vacate the exit lane immediately south of the workbench.
            yaw = -sign*pi/2
            if i % 3 != 0:
                # Keep the centre driver's initial contact inside the
                # unmodified practice supply circle (radius 400 mm).
                centre = team*3
                _, lane, floor, _ = spawns[centre]
                if i % 3 == 1:
                    spawns[centre+2] = spawns[i]
                spawns[centre] = (-4.357*sign, lane, floor, yaw)
            spawns[i] = (-4.922*sign, 3.61*sign, .003, yaw)
            stages[i] = ((-5.412*sign, 3.74*sign, .403), yaw, True)
        for i in seats:
            if field == 'ul3':
                # Stage the extra module away from the west/east wall.
                x, y, z, _ = spawns[i]
                spawns[i] = (x, y, z, sign*pi/2 if x*sign < -5 else -sign*pi/2)
            if field == 'ul1':
                spawns[i] = (-1.90*sign, 1.58*sign, .001, -pi/4+team*pi)
            x, y, z, yaw = spawns[i]
            c, s = cos(yaw), sin(yaw)
            dx, dy = STAGE_XY
            px, py = x+dx*c-dy*s, y+dx*s+dy*c
            roll = 0.
            if field == 'uc':
                from .terrain import _UC_ANGLE, _UC_BANK
                z = -.001-abs(py)*_UC_BANK
                roll = -_UC_ANGLE if py*c > 0 else _UC_ANGLE
            stages[i] = ((px, py, z), yaw, False, roll)
    return stages


def constraints(i, spec, gimbal=True):
    """Only the engaged weld transmits payload weight and contact impulses."""
    arm = spec['arm']
    grip = kin.TCP-arm['grip_offset_m']
    name = f'cart_{i}'
    seat = np.subtract(arm['dock_m'], HEAVY_PITCH_PIVOT_M)
    return '<equality>'+''.join(
        f'<weld name="{name}_{key}" body1="{parent}" body2="{name}_DetachHead" '
        f'relpose="{_vec(offset)} 1 0 0 0" active="false" torquescale="3" {ARM_SERVO}/>'
        for key, parent, offset in [('latch', name+'_pitch', seat), ('grasp', name+'_Gripper', grip)]
    )+servo_constraints(name, arm, gimbal)+'</equality>'


def _preloads(spec):
    # The table or floor supports the separate upper assembly at reset.
    body, head = spec['chassis'], spec['groups']['DetachHead']
    m = body['mass_kg']-head['mass_kg']
    moment = (body['mass_kg']*np.array(body['com_m']) -
              head['mass_kg']*np.add(spec['arm']['dock_m'], head['com_m']))
    # At pickup the fixed gimbal is indexed toward the service lane.
    c, s = cos(SERVICE), sin(SERVICE)
    for key, pivot in [('YawCradle', HEAVY_YAW_PIVOT_M), ('PitchCradle', HEAVY_PITCH_PIVOT_M)]:
        group = spec['groups'][key]
        x, y, _ = np.add(group['com_m'], pivot)
        moment[:2] += group['mass_kg']*np.array([c*x-s*y-x, s*x+c*y-y])
    return sentry._preloads(dict(spec, chassis=dict(body, mass_kg=m, com_m=moment/m)))


def _debit(group, rotors):
    """Partition a CAD inertia at neutral without adding drive masses."""
    def shift(r):
        return (r @ r)*np.eye(3)-np.outer(r, r)

    mass = group['mass_kg']
    c = np.array(group['com_m'])
    xx, yy, zz, xy, xz, yz = group['inertia_kg_m2']
    inertia = np.array([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]]) + mass*shift(c)
    moment = mass*c
    for m, r, diag in rotors:
        moment -= m*r
        mass -= m
        inertia -= np.diag(diag)+m*shift(r)
    c = moment/mass
    inertia -= mass*shift(c)
    return dict(mass_kg=mass, com_m=c, inertia_kg_m2=inertia[[0,1,2,0,0,1], [0,1,2,1,2,2]])


def _drive_parts(name, shooter, dock, pitch, head):
    """Keep chain on receiver. Only the friction rotors travel with p162."""
    geo = cross.launcher_geometry(shooter, .30)
    mount = np.array(HEAVY_LAUNCHER_MOUNT_M)
    xml, actuators, _ = cross._launcher(name, shooter, geo, mount)
    start = mount + HEAVY_PITCH_PIVOT_M - dock
    launcher = []
    feeder = []
    moving, fixed = [], []
    for body in ET.fromstring(xml).findall('body'):
        # The shared Cross deck/cover/rail shapes are absent in Heavy.
        body.remove(body.find('geom'))
        pos = np.fromstring(body.get('pos'), sep=' ')
        inertial = body.find('inertial')
        diag = np.fromstring(inertial.get('diaginertia'), sep=' ')
        joint = body.find('joint')
        if joint.get('type') == 'hinge':
            # Retain the shared motor's full effective spin inertia. Reflected
            # drive inertia belongs on the shaft, not on the entire carrier.
            axis = np.fromstring(joint.get('axis'), sep=' ')
            joint.set('armature', str(diag @ (axis**2)-1e-5))
            inertial.set('diaginertia', '1e-5 1e-5 1e-5')
            inertial.set('mass', '.03')
            diag[:] = 1e-5
        mass = float(inertial.get('mass'))
        if '_friction' in body.get('name'):
            body.set('pos', _vec(start+pos))
            launcher.append(ET.tostring(body, encoding='unicode'))
            moving.append((mass, start+pos, diag))
        else:
            body.set('pos', _vec(mount+pos))
            feeder.append(ET.tostring(body, encoding='unicode'))
            fixed.append((mass, mount+pos, diag))
    return (_debit(pitch, fixed), _debit(head, moving), ''.join(feeder),
            ''.join(launcher), actuators)


@lru_cache
def _collision_assets():
    with np.load(LOCAL/'heavy-hulls.npz') as hulls:
        meshes = [f'<mesh name="heavy_{name}" vertex="{_vec(points.ravel())}"/>'
                  for name, points in hulls.items()]
    return '<asset>'+''.join(meshes)+'</asset>'


@lru_cache
def _guards(prefix, group):
    with np.load(LOCAL/'heavy-hulls.npz') as hulls:
        return ''.join(f'<geom name="{prefix}_{key}" type="mesh" mesh="heavy_{key}" '
                       'mass="0" contype="0" conaffinity="0" group="5" rgba="0 0 0 0"/>'
                       for key in hulls if key.startswith('guard_'+group))


def _hull(prefix, node):
    # Only the existing workbench and deck opt into this contact bit.
    # Explicit body inertias and the normal projectile masks stay unchanged.
    return (f'<geom name="{prefix}_hull_{node}" type="mesh" mesh="heavy_{node}" '
            'mass="0" contype="0" conaffinity="4096" rgba="0 0 0 0" solref=".004 1"/>')


def _assembly(i, spawn, team, spec, preload, shooter=None, gimbal=None):
    name = f'cart_{i}'
    x, y, floor, yaw = spawn
    g, sus, arm = spec['groups'], spec['suspension'], spec['arm']
    z = floor - spec['chassis']['ground_z_m'] + .002
    frame_group = g['Frame']
    camera = ('' if (shooter and gimbal) else
              f'<camera name="{name}_camera" pos=".24 0 .20" xyaxes="0 -1 0 .139 0 .990" fovy="{CAMERA_FOV}"/>')
    parts = [f'<body name="{name}" pos="{x} {y} {z}" euler="0 0 {yaw}">'
             f'<freejoint name="{name}_root"/>'
             f'{_inertial(frame_group)}'
             f'{camera}']
    motors, excludes, decals = [], [], []

    def boxes(group):
        parts.append(_guards(name, group))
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
        # A rolling sphere also spins about the passive roller axis. Keep
        # the measured axle offset on the carrier so it cannot orbit the hub.
        fixed = g[carrier]
        center = np.array(fixed['com_m'])+np.array(wheel['com_m'])*wheel['mass_kg']/fixed['mass_kg']
        # The ball joint's diagonal axis transmits torque. The perpendicular
        # component rolls freely, representing the passive 45-degree rollers.
        axis = np.array([np.sign(w['roller_angle_deg']), 1., 0.])/sqrt(2)
        parts.append(f'<body name="{name}_carrier{j}" pos="{_vec(w["hub_m"])}">'
                     f'<joint name="{name}_slide{j}" type="slide" axis="0 0 1" limited="true" '
                     f'range="{_vec(sus["travel"])}" stiffness="{sus["stiffness"]}" '
                     f'damping="{sus["damping"]}" springref="{-preload[j]}"/>{_inertial(fixed, com_override=center)}')
        boxes(carrier)
        parts.append(f'<body name="{name}_wheel{j}"><joint name="{spin}" type="ball" damping=".0006"/>'
                     f'<inertial mass="{wheel["mass_kg"]}" pos="0 0 0" '
                     f'diaginertia="{_vec([wheel["spin_inertia"]]*3)}"/>' +
                     _guards(name, f'Wheel{j}') +
                     f'<geom name="{name}_tread{j}" type="sphere" size="{w["radius_m"]}" priority="2" '
                     'friction="1.25 .002 .0001" solref=".004 1" solimp=".98 .99 .001" '
                     'rgba=".07 .08 .09 1"/></body></body>')
        motors.append(_motor(f'{name}_drive{j}', f'jointinparent="{spin}" gear="{_vec(axis)} 0 0 0"',
                             defaults().wheel_torque_nm))
        excludes.append(f'<exclude body1="{name}" body2="{name}_wheel{j}"/>')

    def hinge(node, joint, pivot, axis, limits, euler=0.):
        parts.append(f'<body name="{name}_{node}" pos="{_vec(pivot)}" '
                     f'euler="{euler} 0 0">{_inertial(g[node])}{_hull(name, node)}'
                     f'<joint name="{name}_{joint}" axis="{_vec(axis)}" limited="true" '
                     f'range="{_vec(limits)}" armature=".1"/>')

    for j in (arm['turntable'], *arm['joints'][:6]):
        hinge(j['node'], j['name'], j['pivot_m'], j['axis'], j['range_rad'])
    hinge('WristCoupler', 'arm_coupler', [.032, 0, 0], kin.Z, [-3.2, 3.2])
    parts.append('</body></body>')
    hinge('ArmWrist', 'arm_rocker', [.125, 0, 0], kin.Z, [-1.5, 1.5])
    hinge('Gripper', kin.JOINTS[-1], [0, 0, 0], kin.Z, kin.LIMITS[6], -pi/2)
    for jaw, sign in [('JawA', 1), ('JawB', -1)]:
        parts.append(f'<body name="{name}_{jaw}" pos="{_vec(arm["jaw_pivots_m"][jaw])}">'
                     f'<joint name="{name}_{jaw}" axis="{sign} 0 0" armature=".1"/>'
                     f'{_inertial(g[jaw])}{_hull(name, jaw)}</body>')
    parts.append('</body>'*8)
    head, pitch = g['DetachHead'], g['PitchCradle']
    dock = np.array(arm['dock_m'])
    feeder = launcher = extra_actuators = ''
    if shooter and gimbal:
        pitch, head, feeder, launcher, extra_actuators = _drive_parts(name, shooter, dock, pitch, head)
    # The p44 bearing, magazine, side guides and camera stay with the car.
    for code, group, pos, inertia in (
            ('yaw', 'YawCradle', HEAVY_YAW_PIVOT_M, g['YawCradle']),
            ('pitch', 'PitchCradle', np.subtract(HEAVY_PITCH_PIVOT_M, HEAVY_YAW_PIVOT_M), pitch)):
        parts.append(f'<body name="{name}_{code}" pos="{_vec(pos)}">{_inertial(inertia)}')
        if gimbal:
            cfg = gimbal['axes'][code]
            limit = cfg['effort_limit_nm']
            joint = f'{name}_gimbal_{code}'
            bounds = '' if code == 'yaw' else f'limited="true" range="{_vec(HEAVY_PITCH_RANGE_RAD)}"'
            rotor = gimbal['kinematics']['masses']['rotor_inertia_kg_m2']
            parts.append(f'<joint name="{joint}" axis="{_vec(cfg["joint_axis"])}" '
                         f'{bounds} armature="{rotor}" damping=".04"/>')
            motors.append(_motor(joint, f'joint="{joint}" gear="1"', limit))
        boxes(group)
    if shooter and gimbal:
        parts.append(f'<camera name="{name}_camera" pos=".05 0 .045" xyaxes="0 -1 0 0 0 1" fovy="{CAMERA_FOV}"/>')
    parts.append(feeder+'</body></body></body>')
    parts.append(f'<body name="{name}_DetachHead"><freejoint name="{name}_payload"/>{_inertial(head)}')
    boxes("DetachHead")
    parts.append(_hull(name, "DetachHead"))
    parts.append(launcher+'</body>')
    structure = [name, f'{name}_yaw', f'{name}_pitch', f'{name}_DetachHead']
    excludes.extend(f'<exclude body1="{a}" body2="{b}"/>' for a, b in combinations(structure, 2))
    return ''.join(parts), ''.join(motors) + extra_actuators, ''.join(excludes)


def build_parts(seats, spec, shooter=None, gimbal=None):
    preload = _preloads(spec)
    bodies, motors, excludes = zip(*(_assembly(i, spawn, team, spec, preload, shooter, gimbal)
                                     for i, spawn, team in seats))
    bodies = list(bodies)
    if shooter and gimbal:
        geo = cross.launcher_geometry(shooter, 0.30)
        ground_z = spec['chassis']['ground_z_m']
        for i, spawn, _ in seats:
            bodies.append(_projectiles(f'cart_{i}', spawn, shooter, geo, gimbal, ground_z))
    return bodies, motors, excludes, _collision_assets()


def build(spawns, spec=None, shooter=None, gimbal=None):
    spec = spec or definition()
    if shooter is None and SHOOTER_INSTALLED:
        shooter = shooter_definition()
    if gimbal is None and shooter:
        gimbal = gimbal_definition()
    seats = [(i, s, int(i >= len(spawns)//2)) for i, s in enumerate(spawns)]
    bodies, motors, contact, asset = build_parts(seats, spec, shooter, gimbal)
    return ''.join(bodies), (MARKER_ASSET + asset + '<contact>' + ''.join(contact) + '</contact>'
                             '<actuator>' + ''.join(motors) + '</actuator>' + ''.join(constraints(i, spec, bool(gimbal)) for i, _, _ in seats))


class HeavyCart:
    """Independent per-seat motion, encoder, arm docking and 42 mm launcher."""
    profile = 'heavy'
    armor_vision = Cart.armor_vision
    armor_world = SentryCart.armor_world
    stage = SentryCart.stage
    flying = SentryCart.flying
    projectiles = SentryCart.projectiles
    begin_flight_step = SentryCart.begin_flight_step
    recycle = SentryCart.recycle
    _may_fire = SentryCart._may_fire
    _estimated_speed = SentryCart._estimated_speed
    _drive_chain = SentryCart._drive_chain
    def _station(self, data, x):
        # The reserve stays with the fixed feeder on the p19 cradle.
        if x == self.geometry['magazine_x']:
            body, pos = self.magazine_body_id, HEAVY_LAUNCHER_MOUNT_M
        else:
            body, pos = self.head_id, self.bore
        return data.xpos[body]+data.xmat[body].reshape(3, 3) @ np.add(pos, [x, 0., self.geometry['ball_z']])

    _shoot = SentryCart._shoot
    _release = SentryCart._release

    def __init__(self, model, i, spec, shooter=None, gimbal=None, *, team=0):
        from .cross_shooter import build_controller as build_shooter
        self.model, self.index, self.spec, self.team = model, i, spec, team
        self.referee = None
        self.rune = None
        self.disabled = self.limping = False
        self.config = defaults()
        self.dt = model.opt.timestep
        name = f'cart_{i}'
        self.camera_name = name+'_camera'
        self.camera = model.camera(self.camera_name)
        self.camera_parent = self.camera.bodyid.copy()
        self.camera_offset = self.camera.pos.copy()
        self.body_id = model.body(name).id
        self.led_geom_ids = led_geom_ids(model, i)
        SentryCart._init_armor(self, name, spec)
        root = model.joint(name+'_root')
        self.qpos_adr, self.qvel_adr = int(root.qposadr[0]), int(root.dofadr[0])
        start = model.actuator(name+'_drive0').id
        self.motors = self.chassis_motors = slice(start, start+4)
        slides = [model.joint(f'{name}_slide{j}').id for j in range(4)]
        self.slide_ids = np.array(slides)
        self.head_id = model.body(name+'_DetachHead').id
        self.body_ids = np.flatnonzero(np.isin(model.body_rootid, [self.body_id, self.head_id]))
        self.payload = model.joint(name+'_payload').id
        self.latch = model.equality(name+'_latch').id
        self.grasp = model.equality(name+'_grasp').id
        self.stock_mass = model.body_mass[self.body_ids].copy()
        self.stock_inertia = model.body_inertia[self.body_ids].copy()
        self.slides = model.jnt_qposadr[slides]
        self.stock_refs = model.qpos_spring[self.slides].copy()
        self.slide_v = model.jnt_dofadr[self.slide_ids]
        self.wheel_dofs = [int(model.jnt_dofadr[s])+k for s in slides for k in (1, 2, 3)]
        rows = []
        for w in spec['wheels']:
            x, y, _ = w['hub_m']
            s = np.sign(w['roller_angle_deg'])
            rows.append(np.array([1., -s, -y-s*x])/(sqrt(2)*w['radius_m']))
        self.mix = np.array(rows)
        self.angles, self.wheel_rates = np.zeros(4), np.zeros(4)
        self.clearance = Clearance(model, name)
        self.arm = deepcopy(spec['arm'])
        self.spec = dict(spec, arm=self.arm)
        self.dock = Dock(self, name, bool(gimbal))
        ids = [model.joint(name+'_'+j).id for j in (*kin.JOINTS, 'arm_base_yaw',
                                                        'arm_coupler', 'arm_rocker', 'JawA', 'JawB')]
        self.arm_q, self.arm_v = model.jnt_qposadr[ids], model.jnt_dofadr[ids]

        self.shooter_spec = shooter
        self.gimbal_spec = gimbal
        self.shooter = None
        self.gimbal = None
        self.geometry = cross.launcher_geometry(shooter, 0.30) if shooter else None
        self.projectile_type = self.geometry['type'] if self.geometry else 'large'
        self.launcher_body_id = self.body_id
        self.gimbal_actuators = {}
        self.gimbal_rates = (0., 0.)
        self.shooter_actuators = {}
        self.projectile_bodies = []
        self.projectile_dofs = []
        self.projectile_qpos = []
        self.link_qpos = []
        self.link_dof = []
        self.ball_stage = []
        self.chain_phase = 0.
        self.supply_phase = None
        self.launch_speed = 0.

        if gimbal:
            self.gimbal = sentry_gimbal.SentryGimbalController(gimbal)
            self.gimbal_rates = (float(gimbal['input']['room_yaw_rate_rad_s']),
                                 float(gimbal['input']['room_pitch_rate_rad_s']))
            for code in ('yaw', 'pitch'):
                act = model.actuator(f'{name}_gimbal_{code}')
                jnt = model.joint(f'{name}_gimbal_{code}')
                self.gimbal_actuators[code] = (int(act.id), int(jnt.dofadr[0]), int(jnt.qposadr[0]))

        self.gimbal_dofs = [dof for _, dof, _ in self.gimbal_actuators.values()]
        self.brake_dofs = self.wheel_dofs + self.gimbal_dofs
        self.brake_joints = model.dof_jntid[self.gimbal_dofs]
        self.brake_angles = model.jnt_qposadr[self.brake_joints]
        self.running_damping = model.dof_damping[self.brake_dofs].copy()
        self.running_springs = model.jnt_stiffness[self.brake_joints].copy()
        self.running_refs = model.qpos_spring[self.brake_angles].copy()

        if shooter and gimbal:
            self.launcher_body_id = self.head_id
            self.magazine_body_id = model.body(name+'_pitch').id
            self.bore = np.add(HEAVY_PITCH_PIVOT_M, HEAVY_LAUNCHER_MOUNT_M)-self.dock.origin
            self.shooter = build_shooter(shooter)
            for code in ('feed', 'frictionL', 'frictionR'):
                act = model.actuator(f'{name}_{code}')
                jnt = model.joint(f'{name}_{code}')
                self.shooter_actuators[code] = (int(act.id), int(jnt.dofadr[0]))
            self.sprocket_qpos = int(model.joint(f'{name}_feed').qposadr[0])
            self.sprocket_dof = int(model.joint(f'{name}_feed').dofadr[0])
            self.idler_qpos = int(model.joint(f'{name}_idler').qposadr[0])
            self.idler_dof = int(model.joint(f'{name}_idler').dofadr[0])
            for index in range(self.geometry['link_count']):
                jnt = model.joint(f'{name}_link{index}')
                self.link_qpos.append(int(jnt.qposadr[0]))
                self.link_dof.append(int(jnt.dofadr[0]))
            for index in range(self.geometry['count']):
                body = model.body(f'{name}_ball{index}')
                self.projectile_bodies.append(int(body.id))
                self.projectile_dofs.append(int(body.dofadr[0]))
                self.projectile_qpos.append(int(model.joint(f'{name}_ball{index}_root').qposadr[0]))
            count = len(self.projectile_bodies)
            self.ball_prev = np.zeros((count, 3))
            self.flight_age = np.zeros(count)
            self.flight_distance = np.zeros(count)
        self.reset()

    def info(self, spec):
        return info(spec, self.shooter_spec, self.gimbal_spec,
                    total_mass_kg=float(self.model.body_mass[self.body_ids].sum()))

    def reset(self):
        self.enable()
        self.controller = HeavyEthercatController(self.config)
        self.angles.fill(0.)
        self.wheel_rates.fill(0.)
        self.gyro_z = 0.
        self.hold_angles = None
        self.payload_velocity = np.zeros(3)
        self.transfer_damping = 0.
        self.stage_delta = np.zeros(3)
        self.grip_error = np.zeros(3)
        self.grasp_ready = False
        self.dock.reset()
        self.phase = self.direction = 0
        self.at_stage = False
        self.hint = ''
        self.control_mode = 'kb_mouse'
        self.just_parked = False
        self.arm_homing = False
        self.vr = Teleop(self.arm, self.dt)
        self._pose()
        self.joint_rates = np.zeros_like(self.pose)
        if self.gimbal is not None:
            self.gimbal.reset()
        if self.shooter is not None:
            self.shooter.reset()
            self.ball_stage = [cross.MAGAZINE] * len(self.projectile_bodies)
            self.flight_age.fill(0.)
            self.flight_distance.fill(0.)
            self.ball_prev.fill(0.)
            self.supply_phase = None
            self.launch_speed = 0.

    def enable(self):
        if self.disabled or self.limping:
            set_fiducial_lit(self.model, self.led_geom_ids, True, self.team)
            self.model.dof_damping[self.brake_dofs] = self.running_damping
            if len(self.brake_joints):
                self.model.jnt_stiffness[self.brake_joints] = self.running_springs
                self.model.qpos_spring[self.brake_angles] = self.running_refs
            self.disabled = self.limping = False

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
            if self.shooter is not None:
                self.shooter.reset()
            self.model.dof_damping[self.wheel_dofs] = (
                self.running_damping[:len(self.wheel_dofs)] if limp else .3
            )
            if self.gimbal_dofs and self.shooter_spec is not None:
                brake = self.shooter_spec['robot']['parking_brake']
                self.model.dof_damping[self.gimbal_dofs] = brake['gimbal_damping_nm_s_rad']
                self.model.qpos_spring[self.brake_angles] = data.qpos[self.brake_angles]
                self.model.jnt_stiffness[self.brake_joints] = brake['gimbal_stiffness_nm_rad']
            self.controller = HeavyEthercatController(self.config)
            self.vr.exit()
            self.disabled, self.limping = True, limp
        data.ctrl[self.motors] = 0.
        for actuator, *_ in (*self.gimbal_actuators.values(), *self.shooter_actuators.values()):
            data.ctrl[actuator] = 0.

    def observe_disabled(self, data):
        now_ms = int(round(data.time * 1000))
        if self.shooter is not None:
            for code, (actuator, dof) in self.shooter_actuators.items():
                reduction = float(self.shooter_spec['motors'][code]['reduction'])
                rpm = data.qvel[dof] * 60. / (2 * pi) * reduction
                current = data.actuator_force[actuator] / cross.TORQUE_PER_AMP * cross.TICKS_PER_AMP
                self.shooter.update_feedback(code, rpm, current, now_ms)
        if self.gimbal is not None:
            for code, (actuator, dof, qpos_adr) in self.gimbal_actuators.items():
                self.gimbal.update_feedback(
                    code, data.qpos[qpos_adr], data.qvel[dof], data.actuator_force[actuator]
                )

    @property
    def head_mounted(self):
        if self.vr.motion:
            return self.vr.mode == "dock"
        return self.phase >= LATCH

    @property
    def state(self):
        if self.arm_homing:
            return 'MOUNTED' if self.head_mounted else 'STOWED'
        if self.direction < 0:
            return 'DETACHING'
        if not self.direction:
            if self.vr.motion and self.vr.mode == 'carry':
                return 'CARRYING'
            return 'MOUNTED' if self.head_mounted else 'STOWED'
        return 'PICKING' if self.phase < PICK else 'LIFTING' if self.phase < OVER else 'DOCKING'

    @property
    def carrying(self):
        if self.vr.motion:
            return self.vr.mode == 'carry'
        return PICK <= self.phase < LATCH

    def configure_stage(self, point, yaw, bench, roll=0.):
        self.stage_xyz = np.array(point)
        self.park_quat = np.empty(4)
        self.stage_quat = np.empty(4)
        mj.mju_mulQuat(self.park_quat, np.array([cos(yaw/2), 0., 0., sin(yaw/2)]),
                       np.array([cos(roll/2), sin(roll/2), 0., 0.]))
        matrix = np.empty(9)
        mj.mju_mulQuat(self.stage_quat, self.park_quat, np.array([cos(SERVICE/2), 0., 0., sin(SERVICE/2)]))
        mj.mju_quat2Mat(matrix, self.park_quat)
        self.support_frame = matrix.reshape(3, 3)
        self.support_normal = self.support_frame[:, 2]
        foot = self.model.geom(f'cart_{self.index}_headBase')
        self.foot = foot.pos, foot.size
        self.banked = bool(roll)
        if self.banked:
            # UC has thin overlapping collision sheets on the bank. A
            # centre ray misses seams under the edge of the CAD foot.
            probe = mj.MjData(self.model)
            probe.joint(self.payload).qpos[:] = [*self.stage_xyz, *self.stage_quat]
            mj.mj_fwdPosition(self.model, probe)
            sole = self.model.geom(f'cart_{self.index}_headBase').id
            lift = max((-p.dist/abs(p.frame[2]) for p in probe.contact
                        if sole in p.geom and abs(p.frame[2]) > .95
                        and 0 in self.model.geom_bodyid[p.geom]), default=0.)
            self.stage_xyz[2] += max(0., lift)
        self.bench = bench
        self.arm['stage_height_m'] = self.spec['chassis']['ground_z_m']+(.400 if bench else 0.)
        self.stage_hint = ('请先开到己方 3v3 装配区工作台旁再装头或拆头' if bench
                           else '请先返回出生点旁的取放位置')

    def locate(self, data, reset=False):
        if reset and not self.bench and not self.banked:
            # A custom start grid can include chassis drop clearance. Seat
            # the module on the actual static floor at its own XY instead.
            origin = self.stage_xyz + [0., 0., .04]
            surface = np.full(1, -1, dtype=np.int32)
            gap = mj.mj_ray(self.model, data, origin, np.array([0., 0., -1.]),
                            None, True, self.head_id, surface)
            if 0 <= gap < .08 and self.model.geom_bodyid[surface[0]] == 0:
                self.stage_xyz[2] = origin[2]-gap
        q = data.qpos[self.qpos_adr:self.qpos_adr+7]
        rotation = np.empty(9)
        mj.mju_quat2Mat(rotation, q[3:])
        rotation = rotation.reshape(3, 3)
        self.clearance.origin, self.clearance.rotation = q[:3].copy(), rotation
        self.local_stage = rotation.T @ (self.stage_xyz-q[:3])
        # Keep the solver's per-seat route fixed during a stroke. Recheck
        # the actual stage before either ownership change.
        self.at_stage = (abs(q[3:] @ self.park_quat) > .9999 and
                         np.linalg.norm(self.local_stage-[*STAGE_XY, self.arm['stage_height_m']]) < .036)
        if not self.direction and not self.vr.motion and self.at_stage:
            if reset or np.linalg.norm(self.local_stage-self.arm['stow_m']) > .0005:
                self.at_stage = reachable(self.arm, self.local_stage)
                if self.at_stage:
                    self.arm['stow_m'] = self.local_stage.tolist()
                    self.arm['workspace'] = workspace(self.arm)
                    self.vr.spec = self.arm['workspace']
        elif self.direction or self.vr.motion:
            # Judge departure by heading and footprint on the support,
            # independently of pitch/roll under a cantilevered load.
            r = self.support_frame.T @ rotation
            local = self.support_frame.T @ (self.stage_xyz-q[:3])
            self.at_stage = (r[2, 2] > .998 and r[0, 0] > 0 and abs(r[1, 0]) < .028 and
                             np.linalg.norm(local-self.arm['stow_m']) <= .030 and
                             np.linalg.norm(local-[*STAGE_XY, self.arm['stage_height_m']]) < .036)
        if self.dock.blocked:
            self.hint = '结合部未对准或接近过快，保持夹持' if self.carrying else '握把未对准，暂停取件'
        elif self.at_stage:
            self.hint = ''
        if not self.head_mounted and self.shooter is not None:
            # Mechanical transport locks keep the gimbal and feeder indexed
            # while on the table and in transit. No unloaded PID drift.
            data.qpos[self.brake_angles] = [SERVICE, 0.]
            data.qvel[self.gimbal_dofs] = 0.
            data.qpos[self.sprocket_qpos] = data.qpos[self.idler_qpos] = 0.
            data.qvel[self.sprocket_dof] = data.qvel[self.idler_dof] = 0.
            data.qpos[self.link_qpos] = 0.
            data.qvel[self.link_dof] = 0.
        root = data.joint(self.payload)
        # The operator uses the forward chassis view until the module locks.
        # Switch only the ego camera mount, including for the RGB renderer.
        if reset or bool(data.eq_active[self.latch]) != self.head_mounted:
            self.camera.bodyid[:] = self.camera_parent if self.head_mounted else self.body_id
            self.camera.pos[:] = self.camera_offset if self.head_mounted else [.24, 0., .20]
        data.eq_active[self.latch] = self.head_mounted
        data.eq_active[self.grasp] = self.carrying
        data.eq_active[self.dock.servos] = self.carrying
        if self.gimbal and not self.head_mounted:
            data.eq_active[self.dock.servos.start+10:self.dock.servos.stop] = True
        if self.head_mounted or self.carrying:
            local, spin = self.dock.pose(self, data)
            if self.head_mounted:
                self.head = local[0].tolist()
            root.qpos[:3] = q[:3]+rotation @ self.head
            mj.mju_mulQuat(root.qpos[3:], q[3:], local[1])
            twist = data.qvel[self.qvel_adr:self.qvel_adr+6]
            root.qvel[3:] = local[2].T @ (twist[3:]+spin[1])
            root.qvel[:3] = twist[:3]+rotation @ (np.cross(twist[3:], self.head)+spin[0])
            if self.carrying:
                root.qvel[:3] += rotation @ self.payload_velocity
        else:
            self.head = self.local_stage.tolist()
            root.qpos[:3] = self.stage_xyz
            root.qpos[3:] = self.stage_quat
            root.qvel[:] = 0.

    @property
    def drive_locked(self):
        return self.control_mode == 'vr_arm' or self.arm_homing or bool(self.direction)

    def set_control_mode(self, mode):
        if mode == 'toggle':
            mode = 'kb_mouse' if self.control_mode == 'vr_arm' else 'vr_arm'
        if mode not in ('kb_mouse', 'vr_arm'):
            raise ValueError('无效重装控制模式')
        if mode == self.control_mode:
            return
        if mode == 'kb_mouse' and self.carrying:
            raise ValueError('请先放下或锁紧模块后再切回键鼠模式')
        if self.direction or self.arm_homing:
            raise ValueError('请等待机械臂完成自动动作')
        if mode == 'kb_mouse' and self.vr.motion:
            self.vr.exit()
            self.direction = 1 if self.head_mounted else -1
            self.arm_homing = True
        else:
            self.vr.exit()
            self.vr.rearm = False
        self.control_mode = mode
        self.controller.clock.command = (0., 0., 0.)
        self.hold_angles = self.angles.copy()

    def heavy_head(self, action='toggle'):
        if action not in ('mount', 'detach', 'toggle'):
            raise ValueError('无效装头指令')
        if self.disabled or self.drive_locked:
            return False
        if not self.at_stage:
            self.hint = self.stage_hint
            return False
        if action == ('mount' if self.head_mounted else 'detach'):
            return False
        self.direction = -1 if self.head_mounted else 1
        return True

    @property
    def servicing(self):
        if self.vr.motion:
            return bool(self.vr.anchor or self.arm_homing or self.vr.motion.rotating or
                        any(self.vr.motion.angles) or dist(self.vr.motion.tip, self.arm['park_grip_m']) > .001)
        # Keep the hopper indexed until the upper arm clears its swept volume.
        return self.direction < 0 or (self.direction > 0 and self.phase < DURATION-240)

    def _pose(self):
        self.set_pose(*transfer(self.arm, self.phase*.002))

    def set_pose(self, q, head, clamp):
        self.head, self.clamp = head, clamp
        self.pose = self.joint_pose(q, clamp)

    def joint_pose(self, q, clamp):
        """Resolve dependent links without mutating the active servo state."""
        rocker, coupler = kin.linkage(q[5])
        # The square bar spans more of the pad gap at an oblique pickup.
        roll = kin.guide(self.arm, kin.forward(self.arm, q))[2] if clamp else 0.
        gap = self.arm['finger_angle_rad']*clamp*(1-.19*abs(roll))
        return np.array([*q[:8], coupler, rocker, gap, gap])

    def stage_correction(self, tip):
        weight = max(0., 1.-dist(tip, self.vr.seat_tip('stow'))/.065)
        return weight*weight*(3-2*weight)*self.stage_delta if self.at_stage and weight else None

    def _check_grasp(self, data):
        """Measure the actual p42 bar against the two closing p27 pads."""
        q = data.qpos[self.qpos_adr:self.qpos_adr+7]
        h = data.joint(self.payload).qpos
        base, head = np.empty(9), np.empty(9)
        mj.mju_quat2Mat(base, q[3:])
        mj.mju_quat2Mat(head, h[3:])
        R = head.reshape(3, 3)
        r = base.reshape(3, 3)
        a = data.qpos[self.arm_q]
        tip = q[:3]+r @ forward(self.arm, a)
        self.grip_error = R.T @ (tip-h[:3])-self.dock.grip
        ex, ey, ez = abs(self.grip_error)
        tool = kin.frames(a)['Gripper'][1]
        aligned = R.T @ r @ tool
        axis = aligned[:, 0]
        roll = kin.guide(self.arm, forward(self.arm, a))[2]
        if abs(atan2(aligned[2, 1], aligned[2, 2])-roll) > .03:
            return False
        # 45 mm straight half-span, TCP biased 14 mm toward the muzzle.
        # Check the outer plates and the full rubber pad, not just its centre.
        return (ex+.0274+.014 < .045 and ey+.0244*abs(axis[1]) < .0018
                and ez+.0244*abs(axis[2]) < .004 and axis[0] > .999
                and min(a[-2:]) > .97*self.arm['finger_angle_rad']*(1-.19*abs(roll))
                and max(abs(self.joint_rates[:7])) < .12)

    def prepare(self, data):
        # Prescribe joint positions before the contact solve. Supply the
        # derivative so moving masses contribute velocity-dependent forces.
        old, old_head = self.pose, self.head
        old_phase, old_direction, old_clamp = self.phase, self.direction, self.clamp
        manual = self.vr.motion
        if manual:
            last_mode, last_align = self.vr.mode, self.vr.align
            self.vr.motion = manual.copy()
        was_moving = bool(self.direction)
        was_carrying = self.carrying
        self.seat_ready = (was_carrying and (self.phase == LATCH-1 or self.vr.motion is not None)
                           and self.dock.alignment(self, data))
        self.dock.blocked = False
        self.grasp_ready = not was_carrying and self.clamp > .96 and self._check_grasp(data)
        pickup = (self.direction > 0 and self.phase == PICK-1 or self.direction < 0 and self.phase == LATCH)
        if self.direction and not self.at_stage and not self.arm_homing:
            self.hint = self.stage_hint
        elif pickup and not self.vr.motion and not self.grasp_ready:
            self.hint = '握把未对准，暂停取件'
            self.dock.blocked = True
        elif (self.direction > 0 and not self.vr.motion and self.phase == LATCH-1
              and not self.seat_ready):
            self.dock.blocked = True
        elif self.vr.motion and not self.disabled:
            self.vr.step(self, data, manual)
            if self.vr.motion is None:
                self.arm_homing = False
        elif self.direction and not self.disabled:
            self.phase += self.direction
            if self.phase in (0, DURATION):
                self.direction = 0
            self._pose()
        self.transfer_damping = 0.
        if self.at_stage and self.pose is not old and (self.direction or self.vr.motion):
            # Compensate suspension deflection near the world-fixed pickup.
            # Fade out above the table, before the lateral transfer.
            delta = self.local_stage-self.arm['stow_m']
            # As the sprung chassis pitches, raise the inclined lowest
            # corner of the existing CAD sole clear of its support.
            matrix = np.empty(9)
            mj.mju_quat2Mat(matrix, data.qpos[self.qpos_adr+3:self.qpos_adr+7])
            normal = self.support_normal @ matrix.reshape(3, 3)
            pos, half = self.foot
            local_normal = [normal @ index(a) for a in np.eye(3)]
            delta[2] += (np.abs(local_normal) @ half-local_normal @ pos)/normal[2]
            delta[2] += .00012  # preload the compliant pads above the sole by 0.12 mm
            if not self.carrying:
                # The unloaded tool need not follow a suspension rebound instantly.
                delta = self.stage_delta + .08*(delta-self.stage_delta)
            else:
                delta = self.stage_delta + .14*(delta-self.stage_delta)
            self.stage_delta = delta
            tip = forward(self.arm, self.pose)
            u = np.clip((.125-dist(tip, self.vr.seat_tip('stow')))/.075, 0., 1.)
            self.transfer_damping = 1800.*u*u*(3.-2.*u)
            correction = self.stage_correction(tip)
            if correction is not None:
                self.set_pose(solve(self.arm, np.add(tip, correction), reference=tip), self.head, self.clamp)
                if self.carrying:
                    self.head = np.add(self.head, correction).tolist()
        if self.pose is not old:
            # Check the actual filtered motors after suspension correction,
            # before committing a phase change, latch or grasp to MuJoCo.
            reason = self.clearance.check(self, data, self.pose)
            if reason:
                self.pose, self.head, self.clamp = old, old_head, old_clamp
                self.phase, self.direction = old_phase, old_direction
                if manual:
                    self.vr.motion, self.vr.mode = manual, last_mode
                    self.vr.clamp, self.vr.align = old_clamp, last_align
                    self.arm_homing = bool(old_direction)
                self.vr.reason = reason
                self.dock.blocked = True
            elif not manual:
                self.vr.reason = None
        if self.carrying:
            # Keep the weld datum on p42 as the compliant grip rolls about
            # the bar. Only the relative pose changes, never payload ownership.
            tool = kin.frames(self.pose)['Gripper'][1]
            rel = tool.T@kin.KEY
            weld = self.model.eq_data[self.grasp]
            weld[:3] = self.dock.grip
            weld[3:6] = kin.TCP
            mj.mju_mat2Quat(weld[6:10], rel.ravel())
        self.just_parked = was_moving and not self.direction
        self.payload_velocity = (np.subtract(self.head, old_head)/self.dt
                                 if was_carrying and self.carrying else np.zeros(3))
        self.locate(data)
        data.qpos[self.arm_q] = self.pose
        rates = (self.pose-old)/self.dt
        self.joint_accel = (rates-self.joint_rates)/self.dt
        self.joint_rates = rates
        data.qvel[self.arm_v] = self.joint_rates
        if self.shooter is not None:
            self._drive_chain(data)
            q, v = self.projectile_qpos[0], self.projectile_dofs[0]
            count = len(self.ball_stage)
            positions = data.qpos[q:q + 7 * count].reshape(count, 7)
            velocities = data.qvel[v:v + 6 * count].reshape(count, 6)
            parked = slice(None)
            if cross.FLIGHT in self.ball_stage:
                parked = [i for i, stage in enumerate(self.ball_stage) if stage != cross.FLIGHT]
            positions[parked, :3] = self._station(data, self.geometry['magazine_x'])
            positions[parked, 3:] = data.xquat[self.launcher_body_id]
            velocities[parked] = 0.
            weight = self.geometry['mass'] * -float(self.model.opt.gravity[2])
            qfrc = data.qfrc_applied[v:v + 6 * count].reshape(count, 6)
            qfrc[parked, :2] = 0.
            qfrc[parked, 2] = weight
            if cross.NIP in self.ball_stage:
                positions[self.ball_stage.index(cross.NIP), :3] = self._station(data, self.geometry['nip_x'])

    def apply_transfer_brake(self):
        # The load moves beyond the right wheels. Use the existing slide
        # dampers only near pickup and use the parking brake on UC's bank.
        # Install before step1 so passive force AND implicit derivative agree.
        self.braked = self.banked and self.at_stage and bool(self.direction or self.vr.motion)
        if self.braked:
            self.saved_wheels = self.model.dof_damping[self.wheel_dofs]
            self.model.dof_damping[self.wheel_dofs] = .3
        if self.transfer_damping:
            self.saved_slides = self.model.dof_damping[self.slide_v]
            self.model.dof_damping[self.slide_v] += self.transfer_damping

    def release_transfer_brake(self):
        if self.braked:
            self.model.dof_damping[self.wheel_dofs] = self.saved_wheels
        if self.transfer_damping:
            self.model.dof_damping[self.slide_v] = self.saved_slides

    def constrain(self, data):
        self.locate(data)
        data.qpos[self.arm_q] = self.pose
        data.qvel[self.arm_v] = self.joint_rates

    def drive(self, data, forward, left, turn, boost, brake, feed=False, fire=False,
              yaw=0., pitch=0., posture=None, yaw_step=0., pitch_step=0., frame='chassis',
              vision=False, velocity_cmd=False, velocity=False):
        self.gyro_z = float(data.qvel[self.qvel_adr+5])
        # Enforce at the plant as well as at session ingress, including SI commands.
        if self.drive_locked:
            yaw = pitch = yaw_step = pitch_step = 0.
            boost = feed = fire = vision = False
            frame = 'chassis'
            forward = left = turn = 0.
            brake = True
        turret_drive = frame == 'turret' and self.gimbal is not None and self.head_mounted
        if turret_drive and (forward or left):
            _, _, yaw_q = self.gimbal_actuators['yaw']
            theta = float(data.qpos[yaw_q])
            c, s = cos(theta), sin(theta)
            forward, left = forward * c - left * s, forward * s + left * c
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
        torque = (.36 if brake else .32)*error
        if brake and (self.drive_locked or self.banked):
            if self.hold_angles is None:
                self.hold_angles = self.angles.copy()
            torque += 6.*(self.hold_angles-self.angles)
        else:
            self.hold_angles = None
        data.ctrl[self.motors] = np.clip(torque, -cfg.wheel_torque_nm, cfg.wheel_torque_nm)

        mounted = self.head_mounted
        if self.gimbal is not None:
            for code, (actuator, dof, qpos_adr) in self.gimbal_actuators.items():
                self.gimbal.update_feedback(
                    code, data.qpos[qpos_adr], data.qvel[dof], data.actuator_force[actuator]
                )
            if not self.drive_locked and self.phase == DURATION and self.gimbal.target['yaw'] == SERVICE and self.just_parked:
                self.gimbal.target['yaw'] = 0.
            if mounted and (not self.drive_locked or self.control_mode == 'vr_arm' and not self.servicing):
                yaw_delta = float(yaw) * self.gimbal_rates[0] * self.dt + float(yaw_step)
                if turret_drive and abs(self.gyro_z) > .01:
                    yaw_delta -= self.gyro_z * self.dt
                pitch_delta = float(pitch) * self.gimbal_rates[1] * self.dt + float(pitch_step)
            else:
                # Hold turret centered until the robotic arm docks and latches the head.
                self.gimbal.target['yaw'] = SERVICE if self.servicing or not mounted else 0.
                self.gimbal.target['pitch'] = 0.0
                yaw_delta = pitch_delta = 0.0
            # The raised park pose puts the hopper behind ArmLower and
            # the muzzle beside the forearm. Limit the target before the
            # PD loop, including discrete mouse steps, to avoid wind-up.
            target = self.gimbal.target
            pitch_goal = min(HEAVY_PITCH_RANGE_RAD[1], target['pitch']+pitch_delta)
            limit = min(.045, .010-.27*pitch_goal)
            yaw_delta = max(-.91, min(limit, target['yaw']+yaw_delta))-target['yaw']
            output = self.gimbal.step(self.dt, yaw_delta, pitch_delta)
            # Counter the off-axis feeder's gravity torque within the motor limit.
            for code, (actuator, dof, _) in self.gimbal_actuators.items():
                limit = self.gimbal_spec['axes'][code]['effort_limit_nm']
                bias = data.qfrc_bias[dof]
                if mounted:
                    # The payload is across an equality, outside the gimbal subtree.
                    jid = self.model.dof_jntid[dof]
                    r = data.subtree_com[self.head_id]-data.xanchor[jid]
                    weight = -self.model.body_subtreemass[self.head_id]*self.model.opt.gravity
                    bias += np.cross(r, weight) @ data.xaxis[jid]
                output[code] = min(limit, max(-limit, output[code]+bias))
                data.ctrl[actuator] = output[code] if mounted else 0.

        if self.shooter is not None:
            allowed = bool(mounted and not self.disabled and not self.drive_locked)
            self._shoot(data, bool(feed) and allowed, bool(fire) and allowed)
            if allowed and self._release(data):
                self.dock.launch(self, data)
                return True
        return False

    def telemetry(self, data):
        progress = self.phase/DURATION
        if self.direction < 0:
            progress = 1.-progress
        arm = dict(control_mode=self.control_mode, arm_homing=self.arm_homing, drive_locked=self.drive_locked,
                   state=self.state, head_mounted=self.head_mounted, progress=progress,
                   joints={j['name']: float(a) for j, a in zip(self.arm['joints'], self.pose)},
                   turntable_rad=float(self.pose[7]), coupler_rad=float(self.pose[8]),
                   rocker_rad=float(self.pose[9]), jaw_rad=float(self.pose[10]),
                   clamp=self.clamp, grip_error_mm=(1000*self.grip_error).tolist(),
                   head_pose_local=list(self.head),
                   head_world=data.xpos[self.head_id].tolist(), stage_world=self.stage_xyz.tolist(),
                   stage_quat=self.stage_quat.tolist(), stage_local=self.local_stage.tolist(),
                   at_stage=bool(self.at_stage), hint=self.hint, **self.vr.telemetry(self))
        state = dict(angle=self.angles.round(6).tolist(), travel=data.qpos[self.slides].round(6).tolist(),
                     rpm=(self.wheel_rates*(30/pi)).round(3).tolist(), arm=arm, dock_load=self.dock.telemetry(self),
                     ethercat=dict(status=self.controller.clock.status, ticks=self.controller.clock.ticks))
        if self.shooter is not None:
            state['shooter'] = self.shooter.state()
            shooter = state['shooter']
            state['launcher'] = dict(
                projectile_type=self.projectile_type, stage=self.stage, in_flight=self.ball_stage.count(cross.FLIGHT),
                ammo=self.referee.ammo[self.index] if self.referee else None,
                ammo_max=(self.referee.match.seats[self.index].total_allowance if self.referee and self.referee.match
                          else self.referee.capacity[self.index] if self.referee else None),
                friction1_rpm=round(float(shooter['friction1_rpm']), 1),
                friction2_rpm=round(float(shooter['friction2_rpm']), 1),
                launch_speed=round(self.launch_speed, 4),
                chain_phase=round(float(self.chain_phase % self.geometry['run']), 6),
                chain_speed=round(float(data.qvel[self.sprocket_dof]) * self.geometry['sprocket_radius'], 5),
                feed_rpm=round(float(shooter['feed_rpm']), 1),
                friction_rpm=round(float(shooter['friction1_rpm']), 1),
                head_mounted=self.head_mounted,
            )
        if self.gimbal is not None:
            state['gimbal'] = self.gimbal.state()
            if self.drive_locked:
                state['gimbal']['shooter_allowed'] = False
            if self.disabled or not self.head_mounted:
                state['gimbal'].update(
                    enabled=not self.disabled,
                    shooter_allowed=False,
                    posture='retracted' if not self.head_mounted else 'extended',
                    state='DETACHED' if not self.head_mounted else 'EXTENDED',
                )
            if self.disabled:
                state['gimbal'].update(enabled=False, manual=False)
                for axis in state['gimbal']['axes'].values():
                    axis['effort'] = 0.
            state['gimbal']['joints'] = {
                code: round(float(data.qpos[q]), 5)
                for code, (_, _, q) in self.gimbal_actuators.items()
            }
        return state
