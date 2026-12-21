"""Mixed-drive desktop chassis with 2-axis gimbal and 17 mm launcher.

CAD order FR, FL, RL, RR, local FLU axes. Each slide carries one rolling
contact at its leveled CAD hub. Steering tires have a constrained axle, while
an omni can also roll freely across its drive direction. When the packaged
17 mm launcher assets are available, the Sentry mounts a continuous-yaw and
bounded-pitch turret reusing the competition launcher control law and referee
rules while preserving the whole-vehicle CAD mass and wheel balance.
"""
from copy import deepcopy
from dataclasses import dataclass
from itertools import combinations
import json
from math import atan2, cos, hypot, isfinite, pi, remainder, sin
from pathlib import Path

import numpy as np

from . import cross, sentry_gimbal
from .fiducials import MARKER_ASSET, PROXY_ASSET, led_geom_ids, sentry_markers, set_fiducial_lit
from .nav_packet import MixedDriveCalibration, Wheel
from .cart import CAMERA_FOV, CAMERA_PITCH, CAMERA_POS
from .cross_motion import DriveLimits
from .cross_vision import RuneVisionTracker

LOCAL = Path(__file__).resolve().parents[1] / 'local-models'
INSTALLED = all((LOCAL / name).is_file() for name in ('sentry-model.json', 'sentry.glb'))
SHOOTER_INSTALLED = cross.SHOOTER_INSTALLED
MAX_LINEAR = 1.8
MAX_ANGULAR = 2.4
LINEAR_SLEW = 3.5
ANGULAR_SLEW = 7.
# Simulator torque limits (N m). The drive loop acts on tread speed in m/s.
DRIVE_LIMIT = 3.
STEER_LIMIT = 2.5

# Legacy practice defaults (formal attributes live in rmul.py) and CAD-measured AM02 armor
# plates (15 deg inward tilt, mapped to panel0/3/2/1 in sentry-model.json).
SENTRY_ROBOT_OVERRIDES = {
    'chassis_type': '哨兵全向舵轮',
    'level': 1,
    'hp': 400,
    'ammo_initial': 750,
    'ammo_free': 750,
    'chassis_power_limit_w': 100.0,
    'chassis_power_buffer_j': 60.0,
    'launcher_type': '哨兵 17mm 发射机构',
    'launcher_level': 1,
    'heat_max': 240,
    'heat_cooling_per_s': 40,
}

# Measured from sentry.STEP AM02 plates (see local-models/sentry-upper-geometry.json).
SENTRY_ARMOR_PLATES = [
    {
        'name': 'front', 'type': 'small', 'box_name': 'panel0',
        'center': [0.2340293162, 0.0, 0.0203291872],
        'normal': [0.9659258263, 0.0, 0.2588190451],
        'up': [-0.2588190451, 0.0, 0.9659258263],
        'size': [0.141, 0.019, 0.129965],
    },
    {
        'name': 'right', 'type': 'small', 'box_name': 'panel3',
        'center': [0.0, -0.2340293162, 0.0203291872],
        'normal': [0.0, -0.9659258263, 0.2588190451],
        'up': [0.0, 0.2588190451, 0.9659258263],
        'size': [0.141, 0.019, 0.129965],
    },
    {
        'name': 'rear', 'type': 'small', 'box_name': 'panel2',
        'center': [-0.2340293162, 0.0, 0.0201495041],
        'normal': [-0.9659258263, 0.0, 0.2588190451],
        'up': [0.2588190451, 0.0, 0.9659258263],
        'size': [0.141, 0.019, 0.129965],
    },
    {
        'name': 'left', 'type': 'small', 'box_name': 'panel1',
        'center': [0.0, 0.2340293162, 0.0201495041],
        'normal': [0.0, 0.9659258263, 0.2588190451],
        'up': [0.0, -0.2588190451, 0.9659258263],
        'size': [0.141, 0.019, 0.129965],
    },
]


def definition():
    if not INSTALLED:
        raise ValueError('哨兵模型未安装')
    return json.loads((LOCAL / 'sentry-model.json').read_text(encoding='utf8'))


def shooter_definition():
    if not SHOOTER_INSTALLED:
        return None
    spec = deepcopy(cross.shooter_definition())
    spec['name'] = '哨兵 17mm 发射机构'
    spec['robot'].update(SENTRY_ROBOT_OVERRIDES)
    spec['armor']['plates'] = deepcopy(SENTRY_ARMOR_PLATES)
    return spec


def gimbal_definition():
    return sentry_gimbal.default_spec()


def _upper_moving_mass_and_moment(shooter, gimbal):
    """Total mass and first mass moment (in Frame coords) of articulated upper bodies."""
    if not shooter or not gimbal:
        return 0.0, np.zeros(3)
    kin = gimbal['kinematics']
    masses = kin['masses']
    yaw_p = np.array(kin['yaw_pivot_m'], dtype=float)
    pitch_p = np.array(kin['pitch_pivot_m'], dtype=float)
    mount = pitch_p + np.array(kin['launcher_mount_m'], dtype=float)

    items = [
        (float(masses['yaw']['mass_kg']), yaw_p + np.array(masses['yaw']['com_m'], dtype=float)),
        (float(masses['pitch']['mass_kg']), pitch_p + np.array(masses['pitch']['com_m'], dtype=float)),
    ]
    drive = shooter['drive']
    geo = cross.launcher_geometry(shooter, 0.28)
    frame_m = float(drive['frame_mass_kg']) + 3.0 * float(drive['esc_mass_kg'])
    items.append((frame_m, mount + np.array([0.15, 0.0, 0.035])))
    for index in range(geo['link_count']):
        x0 = geo['start'] + index * geo['link_length']
        items.append((0.01, mount + np.array([x0, 0.0, geo['link_z']])))
    motor_m = float(drive['motor_mass_kg'])
    sprocket_z = geo['chain_top'] - geo['link_thickness'] - geo['sprocket_radius']
    items.append((motor_m + float(drive['feeder']['mass_kg']), mount + np.array([geo['start'], 0.0, sprocket_z])))
    idler_z = geo['chain_top'] - geo['link_thickness'] - geo['idler_radius']
    items.append((0.05, mount + np.array([geo['end'], 0.0, idler_z])))
    fric_m = motor_m + float(drive['friction']['mass_kg'])
    for side in (1.0, -1.0):
        items.append((fric_m, mount + np.array([geo['nip_x'], side * geo['wheel_y'], geo['ball_z']])))

    total_m = sum(m for m, _ in items)
    moment = sum(m * p for m, p in items)
    return total_m, moment


def _upper_moving_mass(shooter, gimbal):
    return _upper_moving_mass_and_moment(shooter, gimbal)[0]


def info(spec, shooter=None, gimbal=None, total_mass_kg=None):
    """Send placement and animation metadata, leaving the dynamics server-side."""
    out = dict(spec['chassis'], wheels=spec['wheels'], odin1=spec['odin1'])
    if total_mass_kg is not None:
        out['total_mass_kg'] = float(total_mass_kg)
    if shooter:
        geo = cross.launcher_geometry(shooter, 0.28)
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


def _vec(values):
    return ' '.join(map(str, values))


def _inertial(group, mass_override=None, com_override=None):
    mass = group['mass_kg'] if mass_override is None else mass_override
    com = group['com_m'] if com_override is None else com_override
    return (f'<inertial mass="{mass}" pos="{_vec(com)}" '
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
            # The visual child draws the actual tilted panels and split rim.
            proxy = b['name'].startswith(('panel', 'rim')) and b['name'] != 'rim'
            material = 'material="sentry_proxy"' if proxy else ''
            parts.append(f'<geom name="{name}_{b["name"]}" type="box" pos="{pos}" '
                         f'size="{_vec(b["size"])}" priority="1" friction=".45 .002 .0001" '
                         f'solref=".004 1" margin=".001" {material} rgba=".27 .33 .41 {0 if proxy else 1}"/>')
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


def _turret(name, gimbal, launcher_xml):
    """Build the 2-axis Sentry turret nested inside the chassis body."""
    kin = gimbal['kinematics']
    axes = gimbal['axes']
    masses = kin['masses']
    yaw_pivot = [float(v) for v in kin['yaw_pivot_m']]
    pitch_pivot = [float(v) for v in kin['pitch_pivot_m']]
    pitch_rel = [pitch_pivot[k] - yaw_pivot[k] for k in range(3)]
    rotor = float(masses['rotor_inertia_kg_m2'])
    yaw_m, pitch_m = masses['yaw'], masses['pitch']
    pitch_rng = sentry_gimbal.PITCH_MECH_RANGE_RAD

    body = f"""
    <body name="{name}_yaw" pos="{_vec(yaw_pivot)}">
      <joint name="{name}_gimbal_yaw" type="hinge" axis="{_vec(axes['yaw']['joint_axis'])}"
             armature="{rotor:.6g}" damping=".04"/>
      <inertial mass="{float(yaw_m['mass_kg']):.6g}" pos="{_vec(yaw_m['com_m'])}"
                diaginertia="{_vec(yaw_m['diaginertia_kg_m2'])}"/>
      <body name="{name}_pitch" pos="{_vec(pitch_rel)}">
        <joint name="{name}_gimbal_pitch" type="hinge" axis="{_vec(axes['pitch']['joint_axis'])}"
               limited="true" range="{_vec(pitch_rng)}" armature="{rotor:.6g}" damping=".04"/>
        <camera name="{name}_camera" pos=".05 0 .045" xyaxes="0 -1 0 0 0 1" fovy="{CAMERA_FOV}"/>
        <inertial mass="{float(pitch_m['mass_kg']):.6g}" pos="{_vec(pitch_m['com_m'])}"
                  diaginertia="{_vec(pitch_m['diaginertia_kg_m2'])}"/>
        {launcher_xml}
      </body>
    </body>"""
    actuators = ''.join(
        f'<motor name="{name}_gimbal_{code}" joint="{name}_gimbal_{code}" '
        f'gear="1 0 0 0 0 0" ctrllimited="true" '
        f'ctrlrange="{-float(axes[code]["effort_limit_nm"]):.6g} {float(axes[code]["effort_limit_nm"]):.6g}"/>'
        for code in ('yaw', 'pitch')
    )
    return body, actuators


def _strip_launcher_contacts(xml):
    """Keep the CAD Frame upper box as the single external contact envelope."""
    import re
    def add_nocollide(match):
        tag = match.group(0)
        return tag if 'contype=' in tag else tag.replace('rgba="', 'contype="0" conaffinity="0" rgba="', 1)
    return re.sub(r'<geom\b[^>]*>', add_nocollide, xml)


def _projectiles(name, spawn, shooter, geo, gimbal):
    """Top-level free bodies for the 17 mm projectile pool."""
    x, y, floor, yaw = spawn
    z_base = floor + 0.1435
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
            friction="{friction}" solref=".01 .5" rgba=".92 .92 .94 1"/>
    </body>"""
        for index in range(geo['count'])
    )


def _assembly(i, spawn, spec, preload, shooter=None, gimbal=None, *, team=0):
    x, y, floor, yaw = spawn
    name = f'cart_{i}'
    groups, suspension = spec['groups'], spec['suspension']
    z = floor + spec['chassis']['nominal_origin_height_m'] + .002
    moving_mass, moving_moment = _upper_moving_mass_and_moment(shooter, gimbal)
    frame_group = groups['Frame']
    frame_mass = frame_group['mass_kg'] - moving_mass
    frame_com = ((frame_group['mass_kg'] * np.array(frame_group['com_m'], dtype=float) - moving_moment) / frame_mass
                 if moving_mass > 0.0 else frame_group['com_m'])
    camera = ('' if (shooter and gimbal) else
              f'<camera name="{name}_camera" pos="{_vec(CAMERA_POS)}" '
              f'xyaxes="0 -1 0 {-sin(CAMERA_PITCH)} 0 {cos(CAMERA_PITCH)}" fovy="{CAMERA_FOV}"/>')
    parts = [f"""
    <body name="{name}" pos="{x} {y} {z}" euler="0 0 {yaw}">
      <freejoint name="{name}_root"/>
      {_inertial(frame_group, mass_override=frame_mass, com_override=frame_com)}
      {_boxes(name, spec, 'Frame')}
      {camera}
      {sentry_markers(name, team, spec['boxes'], SENTRY_ARMOR_PLATES)}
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

    extra_actuators = ''
    if shooter and gimbal:
        geo = cross.launcher_geometry(shooter, 0.28)
        mount = gimbal['kinematics']['launcher_mount_m']
        launcher_xml, launcher_actuators, launcher_exclude = cross._launcher(name, shooter, geo, mount)
        # Keep the launcher structural geoms non-colliding so the CAD upper box remains authoritative.
        launcher_xml = _strip_launcher_contacts(launcher_xml)
        turret_xml, turret_actuators = _turret(name, gimbal, launcher_xml)
        parts.append(turret_xml)
        extra_actuators = turret_actuators + launcher_actuators
        structure = [name, f'{name}_yaw', f'{name}_pitch', f'{name}_launcher']
        exclude.append(launcher_exclude + ''.join(
            f'<exclude body1="{a}" body2="{b}"/>' for a, b in combinations(structure, 2)
        ))
    # Keep the four drive channels contiguous in CAD order for sampling.
    return ''.join(parts) + '</body>', ''.join(motors + steering) + extra_actuators, ''.join(exclude)


def build_parts(seats, spec, shooter=None, gimbal=None):
    preload = _preloads(spec)
    bodies, motors, exclude = zip(*(_assembly(i, s, spec, preload, shooter, gimbal, team=team)
                                    for i, s, team in seats))
    bodies = list(bodies)
    if shooter and gimbal:
        geo = cross.launcher_geometry(shooter, 0.28)
        for i, spawn, _ in seats:
            bodies.append(_projectiles(f'cart_{i}', spawn, shooter, geo, gimbal))
    return bodies, motors, exclude, PROXY_ASSET


def build(spawns, spec, shooter=None, gimbal=None):
    seats = [(i, spawn, int(i >= len(spawns)//2)) for i, spawn in enumerate(spawns)]
    bodies, motors, contact, assets = build_parts(seats, spec, shooter, gimbal)
    return ''.join(bodies), (MARKER_ASSET + assets + '<contact>' + ''.join(contact) + '</contact>'
                             '<actuator>' + ''.join(motors) + '</actuator>')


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
    def armor_vision(self, team, **options):
        from .armor_vision import ArmorVisionSystem
        return ArmorVisionSystem(self.model, self.index, team, profile='sentry', **options)

    def __init__(self, model, i, spec, shooter=None, gimbal=None, *, team=0):
        from .cross_shooter import build_controller as build_shooter
        name = f'cart_{i}'
        self.index = i
        self.model = model
        self.team = team
        self.led_geom_ids = led_geom_ids(model, i)
        self.spec = spec
        self.camera_name = name + '_camera'
        self.body_id = model.body(name).id
        root = model.joint(name + '_root')
        self.qpos_adr = int(root.qposadr[0])
        self.qvel_adr = int(root.dofadr[0])
        self.dt = float(model.opt.timestep)
        start = model.actuator(name + '_drive0').id
        self.motors = slice(start, start + 4)
        self.chassis_motors = slice(start, start + 6)  # drive plus both steering axes
        self.slides = []
        self.wheels = []
        self.wheel_dofs = []
        for j, w in enumerate(spec['wheels']):
            self.slides.append(int(model.joint(f'{name}_slide{j}').qposadr[0]))
            spin_dof = int(model.joint(f'{name}_spin{j}').dofadr[0])
            ax, ay, _ = w['roll_direction']
            x, y, _ = w['hub_m']
            steer = None
            if w['type'] == 'steerable_tire':
                joint = model.joint(f'{name}_steer{j}')
                steer = _Steering(int(joint.qposadr[0]), int(joint.dofadr[0]),
                                  model.actuator(joint.name).id, atan2(ay, ax), *w['steering_pivot_xy_m'])
                self.wheel_dofs.append(spin_dof)
                self.wheel_dofs.append(int(joint.dofadr[0]))
            else:
                self.wheel_dofs.extend((spin_dof, spin_dof + 1, spin_dof + 2))
            self.wheels.append((x, y, ax, ay, w['radius_m'], steer))
        self.drive_limits = DriveLimits(MAX_LINEAR, MAX_ANGULAR, LINEAR_SLEW, ANGULAR_SLEW, DRIVE_LIMIT)
        self.calibration = MixedDriveCalibration(
            spec['chassis']['nominal_origin_height_m'], spec['envelope']['conservative']['radius_m'],
            MAX_LINEAR, MAX_ANGULAR, spec['odin1']['rpy_deg'][2] * pi / 180.,
            tuple(Wheel(x, y, ax, ay, radius, (s.pivot_x, s.pivot_y) if s else None)
                  for x, y, ax, ay, radius, s in self.wheels))
        self.steer_rates = np.zeros(4)
        self.wheel_rates = np.zeros(4)
        self.steer_angles = np.zeros(4)
        self.angles = np.zeros(4)
        self.gyro_z = 0.
        self.disabled = False
        self.limping = False
        self.referee = None
        self.rune = None
        self.vision = None

        self.shooter_spec = shooter
        self.gimbal_spec = gimbal
        self.shooter = None
        self.gimbal = None
        self.geometry = cross.launcher_geometry(shooter, 0.28) if shooter else None
        self.projectile_type = self.geometry['type'] if self.geometry else 'small'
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
        self.armor_radius = 0.35
        self._armor_plates = []

        if gimbal:
            self.gimbal = sentry_gimbal.SentryGimbalController(gimbal)
            self.vision = RuneVisionTracker()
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
            self.launcher_body_id = int(model.body(f'{name}_launcher').id)
            self.shooter = build_shooter(shooter)
            self._init_armor(name, shooter)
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

    def _init_armor(self, name, shooter):
        self._armor_plates = []
        max_r = 0.0
        for index, plate in enumerate(shooter['armor']['plates']):
            center = np.array(plate['center'], dtype=float)
            normal = np.array(plate['normal'], dtype=float)
            normal /= np.linalg.norm(normal)
            up = np.array(plate['up'], dtype=float)
            up -= normal * float(up @ normal)
            up /= np.linalg.norm(up)
            tangent = np.cross(up, normal)
            tangent /= np.linalg.norm(tangent)
            width, thickness, height = map(float, plate['size'])
            face_local = center + normal * (thickness * 0.5)
            gid = int(self.model.geom(f'{name}_{plate["box_name"]}').id)
            self._armor_plates.append((
                index, gid, face_local, normal, tangent, up, (width * 0.5, height * 0.5)
            ))
            max_r = max(max_r, float(np.linalg.norm(face_local)) + hypot(width, height) * 0.5)
        self.armor_radius = max(0.35, max_r)

    @property
    def stage(self):
        if cross.FLIGHT in self.ball_stage:
            return cross.FLIGHT
        return cross.NIP if cross.NIP in self.ball_stage else cross.MAGAZINE

    def flying(self):
        return (i for i, stage in enumerate(self.ball_stage) if stage == cross.FLIGHT)

    def reset(self):
        self.enable()
        self.vx = self.vy = self.yaw = 0.
        self.wheel_rates.fill(0.)
        self.steer_angles.fill(0.)
        self.steer_rates.fill(0.)
        self.gyro_z = 0.
        self.angles.fill(0.)
        self.goal = [0.] * 4
        self.integral = [0.] * 4
        self.brake_time = [0.] * 4
        if self.gimbal is not None:
            self.gimbal.reset()
        if self.vision is not None:
            self.vision.reset()
        if self.shooter is not None:
            self.shooter.reset()
            self.ball_stage = [cross.MAGAZINE] * len(self.projectile_bodies)
            self.flight_age.fill(0.)
            self.flight_distance.fill(0.)
            self.ball_prev.fill(0.)
            self.supply_phase = None
            self.launch_speed = 0.

    def enable(self):
        if self.disabled:
            set_fiducial_lit(self.model, self.led_geom_ids, True, self.team)
            self.model.dof_damping[self.brake_dofs] = self.running_damping
            self.model.jnt_stiffness[self.brake_joints] = self.running_springs
            self.model.qpos_spring[self.brake_angles] = self.running_refs
            self.disabled = self.limping = False

    def disable(self, data, *, limp=False):
        if not self.disabled:
            set_fiducial_lit(self.model, self.led_geom_ids, False, self.team)
            if self.shooter is not None:
                self.shooter.reset()
            if self.shooter_spec is not None:
                brake = self.shooter_spec['robot']['parking_brake']
                self.model.dof_damping[self.gimbal_dofs] = brake['gimbal_damping_nm_s_rad']
                self.model.qpos_spring[self.brake_angles] = data.qpos[self.brake_angles]
                self.model.jnt_stiffness[self.brake_joints] = brake['gimbal_stiffness_nm_rad']
        if not self.disabled or limp != self.limping:
            self.vx = self.vy = self.yaw = 0.
            self.integral = [0.] * 4
            self.brake_time = [0.] * 4
            if self.shooter_spec is not None:
                self.model.dof_damping[self.wheel_dofs] = (
                    self.running_damping[:len(self.wheel_dofs)] if limp
                    else self.shooter_spec['robot']['parking_brake']['wheel_damping_nm_s_rad'])
            self.disabled, self.limping = True, limp
        data.ctrl[self.motors] = 0.
        for j, (_, _, _, _, _, steer) in enumerate(self.wheels):
            if steer:
                data.ctrl[steer.motor] = 0.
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

    def navigation_control(self, command):
        """Preserve Odin1's fixed calibration and normalized 5/14-field ABI."""
        limits = self.drive_limits
        if limits.max_linear_mps == MAX_LINEAR and limits.max_angular_radps == MAX_ANGULAR:
            return command
        gain = MAX_LINEAR / limits.max_linear_mps
        return (command[0] * gain, command[1] * gain,
                command[2] * MAX_ANGULAR / limits.max_angular_radps, *command[3:])

    def spring_refs(self, base, refs, mass, spring):
        """Keep the CAD ride height, distributing only the added frame load."""
        delta = mass - base['chassis_mass_kg']
        if not delta and spring == base['spring_n_per_m']:
            return refs
        xy = np.asarray(self.spec['chassis']['hubs'])[:, :2]
        support = np.vstack((np.ones(4), xy.T))
        moment = delta * np.array([1., *self.model.body_ipos[self.body_id, :2]])
        added = np.linalg.lstsq(support, moment, rcond=None)[0]
        return (refs * base['spring_n_per_m'] - added * 9.81) / spring

    def _slew(self, forward, left, turn, boost, brake, velocity_cmd=False):
        if brake or not (isfinite(forward) and isfinite(left) and isfinite(turn)):
            self.vx = self.vy = self.yaw = 0.
            return
        limits = self.drive_limits
        if velocity_cmd:
            speed = limits.max_linear_mps / max(limits.max_linear_mps, hypot(forward, left))
            target_yaw = _limit(turn, limits.max_angular_radps)
        else:
            tier = 1. if boost else .5
            speed = limits.max_linear_mps * tier / max(1., hypot(forward, left))
            target_yaw = limits.max_angular_radps * tier * _limit(turn, 1.)
        dx, dy = forward * speed - self.vx, left * speed - self.vy
        scale = min(1., limits.linear_accel_mps2 * self.dt / max(hypot(dx, dy), 1e-12))
        self.vx += scale * dx
        self.vy += scale * dy
        delta = target_yaw - self.yaw
        self.yaw += _limit(delta, limits.angular_accel_radps2 * self.dt)

    def drive(self, data, forward, left, turn, boost, brake, feed=False, fire=False,
              yaw=0., pitch=0., posture=None, yaw_step=0., pitch_step=0., frame='chassis',
              vision=False, velocity_cmd=False):
        # All feedback is from the same mj_step1 sample, before applying effort.
        self.wheel_rates[:] = data.actuator_velocity[self.motors]
        self.gyro_z = float(data.qvel[self.qvel_adr + 5])
        turret_drive = frame == 'turret' and self.gimbal is not None
        if turret_drive and (forward or left):
            _, _, yaw_q = self.gimbal_actuators['yaw']
            theta = float(data.qpos[yaw_q])
            c, s = cos(theta), sin(theta)
            forward, left = forward * c - left * s, forward * s + left * c
        self._slew(forward, left, turn, boost, brake, velocity_cmd)
        for j, (x, y, ax, ay, radius, steer) in enumerate(self.wheels):
            if steer:
                pos, vel = steer.pos, steer.vel
                theta = self.steer_angles[j] = float(data.qpos[pos])
                rate = self.steer_rates[j] = float(data.qvel[vel])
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
            data.ctrl[self.motors.start + j] = _limit(effort, self.drive_limits.wheel_torque_nm)

        if self.disabled:
            return False
        if self.gimbal is not None:
            self._aim(data, yaw, pitch, yaw_step, pitch_step, stabilize=turret_drive, vision=bool(vision))
        if self.shooter is not None:
            v_fire = bool(fire)
            v_feed = bool(feed)
            if self.vision is not None and self.vision.enabled and self.vision.target.valid:
                if self.vision.target.reachable:
                    v_fire = True
                if self.vision.target.auto_fire:
                    v_feed = True
                    v_fire = True
            self._shoot(data, v_feed, v_fire)
            return self._release(data)
        return False

    def _aim(self, data, yaw, pitch, yaw_step=0., pitch_step=0., stabilize=False, vision=False):
        now_ms = int(round(data.time * 1000))
        for code, (actuator, dof, qpos_adr) in self.gimbal_actuators.items():
            self.gimbal.update_feedback(
                code, data.qpos[qpos_adr], data.qvel[dof], data.actuator_force[actuator]
            )
        use_vision = False
        aim_yaw = 0.0
        aim_pitch = 0.0
        if self.vision is not None:
            want = bool(vision and self.rune is not None)
            self.vision.enabled = want
            if want:
                vt = self.vision.update(data, self, self.rune, now_ms, self.rune.t)
                if vt.valid:
                    use_vision = True
                    aim_yaw = vt.aim_yaw
                    aim_pitch = vt.aim_pitch
            else:
                self.vision.target.auto_fire = False
                self.vision.target.valid = False
        yaw_delta = float(yaw) * self.gimbal_rates[0] * self.dt + float(yaw_step)
        if not use_vision and stabilize and abs(self.gyro_z) > .01:
            yaw_delta -= self.gyro_z * self.dt
        pitch_delta = float(pitch) * self.gimbal_rates[1] * self.dt + float(pitch_step)
        output = self.gimbal.step(
            self.dt,
            0.0 if use_vision else yaw_delta,
            0.0 if use_vision else pitch_delta,
            absolute_aim=use_vision,
            aim_yaw=aim_yaw,
            aim_pitch=aim_pitch,
        )
        for code, (actuator, _, _) in self.gimbal_actuators.items():
            data.ctrl[actuator] = output[code]

    def _shoot(self, data, feed, fire):
        now_ms = int(round(data.time * 1000))
        for code, (actuator, dof) in self.shooter_actuators.items():
            reduction = float(self.shooter_spec['motors'][code]['reduction'])
            rpm = data.qvel[dof] * 60. / (2 * pi) * reduction
            current = data.actuator_force[actuator] / cross.TORQUE_PER_AMP * cross.TICKS_PER_AMP
            self.shooter.update_feedback(code, rpm, current, now_ms)
        output = self.shooter.step(self.dt, now_ms, feed, fire)
        for code, ticks in (('feed', output[0]), ('frictionL', output[1]), ('frictionR', output[3])):
            actuator, _ = self.shooter_actuators[code]
            data.ctrl[actuator] = ticks / cross.TICKS_PER_AMP * cross.TORQUE_PER_AMP

    def _drive_chain(self, data):
        geo = self.geometry
        phase = data.qpos[self.sprocket_qpos] * geo['sprocket_radius']
        speed = data.qvel[self.sprocket_dof] * geo['sprocket_radius']
        run = geo['run']
        for index, adr in enumerate(self.link_qpos):
            offset = (phase + index * geo['link_length']) % run
            data.qpos[adr] = offset - index * geo['link_length']
            data.qvel[self.link_dof[index]] = speed
        ratio = geo['sprocket_radius'] / geo['idler_radius']
        data.qpos[self.idler_qpos] = data.qpos[self.sprocket_qpos] * ratio
        data.qvel[self.idler_dof] = speed / geo['idler_radius']
        self.chain_phase = phase

    def _station(self, data, x):
        base = data.xmat[self.launcher_body_id].reshape(3, 3)
        return data.xpos[self.launcher_body_id] + base[:, 0] * x + base[:, 2] * self.geometry['ball_z']

    def prepare(self, data):
        if self.shooter is None:
            return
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
        # Cancel gravity on parked pool projectiles so idle settle stays at zero velocity.
        weight = self.geometry['mass'] * -float(self.model.opt.gravity[2])
        qfrc = data.qfrc_applied[v:v + 6 * count].reshape(count, 6)
        qfrc[parked, :2] = 0.
        qfrc[parked, 2] = weight
        if cross.NIP in self.ball_stage:
            positions[self.ball_stage.index(cross.NIP), :3] = self._station(data, self.geometry['nip_x'])

    def begin_flight_step(self, data):
        if cross.FLIGHT not in self.ball_stage:
            return
        projectile = self.shooter_spec['projectile']
        linear = float(projectile.get('drag_linear', 0.))
        quadratic = float(projectile.get('drag_quadratic', 0.))
        mass = self.geometry['mass']
        for i in self.flying():
            dof = self.projectile_dofs[i]
            q = self.projectile_qpos[i]
            self.ball_prev[i] = data.qpos[q:q + 3]
            velocity = data.qvel[dof:dof + 3]
            speed = float(np.sqrt(velocity @ velocity))
            data.qfrc_applied[dof:dof + 3] = -(linear + quadratic * speed) * velocity * mass

    def recycle(self, data, i):
        q, v = self.projectile_qpos[i], self.projectile_dofs[i]
        self.ball_stage[i] = cross.MAGAZINE
        self.flight_age[i] = self.flight_distance[i] = 0.
        data.qpos[q:q + 3] = self._station(data, self.geometry['magazine_x'])
        data.qvel[v:v + 6] = 0.
        data.qfrc_applied[v:v + 3] = 0.

    def _may_fire(self):
        return self.referee is None or self.referee.can_fire(self.index)

    def _estimated_speed(self, wheel_rpm):
        return abs(wheel_rpm) * 2 * pi / 60 * self.geometry['wheel_radius']

    def _release(self, data):
        geo, motor = self.geometry, self.shooter
        if self.referee and self.referee.ammo[self.index] <= 0:
            return False
        if (cross.NIP not in self.ball_stage and cross.MAGAZINE in self.ball_stage
                and motor.ramped_turntable > 0. and motor.feed.speed >= geo['feed_release_rpm']
                and (self.supply_phase is None
                     or self.chain_phase - self.supply_phase >= geo['ball_pitch'])):
            i = self.ball_stage.index(cross.MAGAZINE)
            self.ball_stage[i] = cross.NIP
            self.supply_phase = self.chain_phase
            q = self.projectile_qpos[i]
            data.qpos[q:q + 3] = self._station(data, geo['nip_x'])
        if cross.NIP not in self.ball_stage or not motor.enabled or not self._may_fire():
            return False
        command = max(abs(motor.ramped_shooter1), abs(motor.ramped_shooter2))
        actual = (abs(motor.friction1.speed) + abs(motor.friction2.speed)) / 2.
        if min(command, actual) < geo['fire_speed_rpm']:
            return False
        i = self.ball_stage.index(cross.NIP)
        q, v = self.projectile_qpos[i], self.projectile_dofs[i]
        muzzle = self._station(data, geo['muzzle_x'])
        self.launch_speed = self._estimated_speed(actual)
        axis = data.xmat[self.launcher_body_id].reshape(3, 3)[:, 0]
        data.qpos[q:q + 3] = muzzle
        data.qvel[v:v + 3] = cross.point_velocity(self.model, data, self.launcher_body_id, muzzle) + axis * self.launch_speed
        self.ball_stage[i] = cross.FLIGHT
        self.supply_phase = self.chain_phase
        return True

    def projectiles(self, data):
        return [data.qpos[self.projectile_qpos[i]:self.projectile_qpos[i] + 3].round(5).tolist()
                for i in self.flying()]

    def armor_world(self, data):
        if not self._armor_plates:
            return []
        base = data.xmat[self.body_id].reshape(3, 3)
        origin = data.xpos[self.body_id]
        plates = []
        for index, gid, face_local, normal, tangent, up, half in self._armor_plates:
            face = origin + base @ face_local
            plates.append(dict(
                index=index, geom=gid, center=face,
                normal=base @ normal, tangent=base @ tangent, up=base @ up,
                face=face, half=half,
            ))
        return plates

    def info(self, spec):
        return info(spec, self.shooter_spec, self.gimbal_spec,
                    total_mass_kg=float(self.model.body_subtreemass[self.body_id]))

    def telemetry(self, data):
        state = dict(
            angle=self.angles.round(6).tolist(),
            travel=data.qpos[self.slides].round(6).tolist(),
            steer=self.steer_angles.round(6).tolist(),
            rpm=(self.wheel_rates * (30 / pi)).round(3).tolist(),
        )
        if self.shooter is not None:
            state['shooter'] = self.shooter.state()
            shooter = state['shooter']
            state['launcher'] = dict(
                stage=self.stage, in_flight=self.ball_stage.count(cross.FLIGHT),
                ammo=self.referee.ammo[self.index] if self.referee else None,
                ammo_max=self.referee.capacity[self.index] if self.referee else None,
                friction1_rpm=round(float(shooter['friction1_rpm']), 1),
                friction2_rpm=round(float(shooter['friction2_rpm']), 1),
                launch_speed=round(self.launch_speed, 4),
                chain_phase=round(float(self.chain_phase % self.geometry['run']), 6),
                chain_speed=round(float(data.qvel[self.sprocket_dof]) * self.geometry['sprocket_radius'], 5),
                feed_rpm=round(float(shooter['feed_rpm']), 1),
                friction_rpm=round(float(shooter['friction1_rpm']), 1),
            )
        if self.gimbal is not None:
            state['gimbal'] = self.gimbal.state()
            if self.disabled:
                state['gimbal'].update(enabled=False, shooter_allowed=False, manual=False)
                for axis in state['gimbal']['axes'].values():
                    axis['effort'] = 0.
            state['gimbal']['joints'] = {
                code: round(float(data.qpos[q]), 5)
                for code, (_, _, q) in self.gimbal_actuators.items()
            }
        if self.vision is not None:
            state['vision'] = self.vision.snapshot()
        return state
