"""Offline omni chassis, articulated turret and pooled MuJoCo projectiles.

Magazine and nip positions follow the simulated chain. After release each
free body integrates independently until the referee terminates its flight.
"""
from itertools import combinations
import json
from math import atan2,cos,hypot,sin,sqrt,pi
from pathlib import Path

import mujoco as mj
import numpy as np

from . import cross_gimbal
from .fiducials import MARKER_ASSET, cross_markers, led_geom_ids, set_fiducial_lit
from .cart import CAMERA_POS, CAMERA_PITCH, CAMERA_FOV, PROFILES
from .cross_motion import WHEELS, MAX_EFFORT, SOURCE_REVISION
from .cross_vision import RuneVisionTracker

LOCAL = Path(__file__).resolve().parents[1] / 'local-models'
INSTALLED = all((LOCAL/name).is_file() for name in ('cross-model.json','cross.glb'))
SHOOTER_INSTALLED = (LOCAL/'cross-shooter.json').is_file()
GIMBAL_INSTALLED = (LOCAL/'cross-gimbal.json').is_file()
ROOM_PROFILES = (*PROFILES,'cross') if INSTALLED else PROFILES

# M3508 P19 current command scale. The firmware commands and reports the ESC
# raw tick scale; 1638.4 ticks is one ampere and the output shaft makes
# 0.30 N m per ampere.
TICKS_PER_AMP = 1638.4
TORQUE_PER_AMP = .30
# The three stages of one projectile.
MAGAZINE = 'magazine'
NIP = 'nip'
FLIGHT = 'flight'


def point_velocity(model, data, body, point):
    """World velocity at a point fixed to the body, relative to its inertial frame."""
    twist = np.empty(6)
    mj.mj_objectVelocity(model, data, mj.mjtObj.mjOBJ_BODY, body, twist, 0)
    return twist[3:] + np.cross(twist[:3], point - data.xipos[body])


def definition():
    if not INSTALLED:
        raise ValueError('未安装本地底盘')
    spec = json.loads((LOCAL/'cross-model.json').read_text(encoding='utf8'))
    assembly_file = LOCAL/'cross-turret-assembly.json'
    if assembly_file.is_file():
        source = json.loads(assembly_file.read_text(encoding='utf8'))['source']
        angle = source.get('cad_yaw_offset_rad', 0.)
        if angle:
            if abs(abs(angle)-pi) > 1e-8:
                raise ValueError('Expected an axial CAD frame (0 or ±π)')
            _rotate_chassis(spec)
    return spec


def _rotate_chassis(spec):
    """Convert the raw STEP export to +X forward, retaining the drive order."""
    def turn(p):
        p[0], p[1] = -p[0], -p[1]

    chassis, groups, boxes = spec['chassis'], spec['groups'], spec['boxes']
    turn(chassis['com_m'])
    for group in groups.values():
        turn(group['com_m'])
        # R I R^T for R = diag(-1, -1, 1) changes only xz and yz.
        inertia = group['inertia_kg_m2']
        inertia[4], inertia[5] = -inertia[4], -inertia[5]
    for box in boxes:
        turn(box['pos'])
    for hub in chassis['hubs']:
        turn(hub)
    # Opposite corners exchange places, as do opposite body panels.
    for i in (0, 1):
        j = i + 2
        boxes[i], boxes[j] = boxes[j], boxes[i]
        hubs = chassis['hubs']
        hubs[i], hubs[j] = hubs[j], hubs[i]
        for part in ('Wheel', 'Carrier'):
            a, b = f'{part}{i}', f'{part}{j}'
            groups[a], groups[b] = groups[b], groups[a]
    spec['cad_half_turn'] = True


def shooter_definition():
    """Read the packaged launcher definition."""
    from .cross_shooter import load_spec
    return load_spec()


def gimbal_definition():
    """Read the packaged gimbal definition."""
    from .cross_gimbal import load_spec
    return load_spec()


def vec(values):
    return ' '.join(format(float(v),'.12g') for v in values)


def inertial(group):
    return (f'<inertial mass="{float(group["mass_kg"])}" pos="{vec(group["com_m"])}" '
            f'fullinertia="{vec(group["inertia_kg_m2"])}"/>')


def _front(spec):
    """Front extent of the chassis body, so the muzzle clears the shell."""
    return max((float(box['pos'][0])+float(box['size'][0]) for box in spec['boxes']), default=0.)


def _spawn_point(spawn, local, yaw_offset=0.):
    """World position of a point given in the vehicle or turret frame."""
    x,y,floor,yaw = map(float,spawn)
    c,s = cos(yaw), sin(yaw)
    co,so = cos(yaw_offset), sin(yaw_offset)
    lx = co*local[0] - so*local[1]
    ly = so*local[0] + co*local[1]
    return (x + c*lx - s*ly,
            y + s*lx + c*ly,
            floor + .17 + local[2])


def launcher_geometry(spec, chassis_front=0.):
    """Derive the launcher geometry from the selected projectile.

    Every clearance follows the radius of the projectile, so switching the
    calibre in the definition resizes the magazine, the chain and the nip.
    """
    projectile = spec['projectile']
    entry = spec['projectiles'][projectile['type']]
    radius = float(entry['nominal_diameter_m'])/2.
    feed = spec['feed']
    drive = spec['drive']
    friction = drive['friction']
    ball_z = float(feed['ball_center_z_m'])
    chain_top = ball_z - radius
    thickness = float(feed['wall_thickness_m'])
    half = radius + float(feed['wall_clearance_m'])
    nip_x = float(feed['nip_x_m'])
    start = float(feed['chain_start_x_m'])
    end = float(feed['chain_end_x_m'])
    run = end - start
    link_count = int(feed['link_count'])
    wheel_radius = max(float(friction['radius_m']), radius + .002)
    wheel_y = wheel_radius + radius - float(friction['nip_preload_m'])
    return dict(type=projectile['type'], radius=radius, mass=float(entry['mass_kg']),
                count=int(projectile.get('count', 1)),
                ball_z=ball_z, chain_top=chain_top,
                frame_bottom=float(feed['frame_bottom_m']),
                deck_z=float(feed.get('deck_z_m', 0.)),
                mount=[float(v) for v in feed.get('mount_x_m', (0.,0.))],
                link_z=chain_top-float(feed['link_thickness_m'])/2,
                half=half, thickness=thickness,
                nip_x=nip_x, start=start, end=end, run=run,
                magazine_x=float(feed['magazine_x_m']),
                magazine_length=float(feed['magazine_length_m']),
                link_length=run/link_count, link_count=link_count,
                link_width=float(feed['link_width_m']),
                link_thickness=float(feed['link_thickness_m']),
                sprocket_radius=float(feed['sprocket_radius_m']),
                idler_radius=float(feed['idler_radius_m']),
                wheel_radius=wheel_radius, wheel_half=float(friction['half_height_m']),
                wheel_y=wheel_y,
                muzzle_x=float(feed.get('muzzle_x_m',
                                        max(nip_x+wheel_radius+.006, chassis_front+.012))),
                feed_release_rpm=float(feed['feed_release_rpm']),
                fire_speed_rpm=float(feed['fire_speed_rpm']),
                ball_pitch=float(feed['ball_pitch_m']),
                flight_timeout=float(projectile['flight_timeout_s']))


def _launcher(name, spec, geo, pos=(0.,0.,0.)):
    """Return the launcher bodies, actuators and exclusions for one vehicle.

    The sprocket moves the chain under the magazine. The two vertical
    wheels counter-rotate at the nip.
    """
    drive = spec['drive']
    motor = drive['motor']
    feeder = drive['feeder']
    friction = drive['friction']
    motors = spec['motors']
    limit = float(motor['max_torque_nm'])
    frame_mass = float(drive['frame_mass_kg']) + 3*float(drive['esc_mass_kg'])
    motor_mass = float(drive['motor_mass_kg'])
    thickness = geo['thickness']
    parts = [f"""
    <body name="{name}_launcher" pos="{vec(pos)}">
      <inertial mass="{frame_mass:.6g}" pos="0.15 0 0.035" fullinertia="0.00067 0.00223 0.00162 0 0 0"/>
    """]
    # The launcher frame. It stands on a mount bracket above the front
    # armor module and carries the magazine, the chain and the nip.
    deck = geo['deck_z']
    mount_x0, mount_x1 = geo['mount']
    if mount_x1 > mount_x0 and geo['frame_bottom'] > deck:
        height = geo['frame_bottom']-deck
        parts.append(f'<geom name="{name}_launcher_mount" type="box" '
                     f'pos="{(mount_x0+mount_x1)/2:.6g} 0 {deck+height/2:.6g}" '
                     f'size="{(mount_x1-mount_x0)/2:.6g} {geo["half"]+thickness:.6g} {height/2:.6g}" '
                     f'rgba=".26 .29 .33 1"/>')
    wall_top = geo['ball_z'] + geo['radius'] + .004
    wall_height = wall_top - geo['frame_bottom']
    wall_mid_z = (wall_top+geo['frame_bottom'])/2
    wall_start = geo['start'] - thickness
    wall_stop = geo['nip_x'] + geo['radius'] + thickness
    wall_mid_x = (wall_start+wall_stop)/2
    for side, sign in (('l', 1.), ('r', -1.)):
        parts.append(f'<geom name="{name}_channel_{side}" type="box" '
                     f'pos="{wall_mid_x:.6g} {sign*(geo["half"]+thickness/2):.6g} {wall_mid_z:.6g}" '
                     f'size="{(wall_stop-wall_start)/2:.6g} {thickness/2:.6g} {wall_height/2:.6g}" '
                     f'rgba=".30 .33 .38 1"/>')
    # The plate under the chain.
    deck_height = geo['chain_top'] - geo['link_thickness'] - geo['frame_bottom']
    parts.append(f'<geom name="{name}_frame_floor" type="box" '
                 f'pos="{wall_mid_x:.6g} 0 {geo["frame_bottom"]+deck_height/2:.6g}" '
                 f'size="{(wall_stop-wall_start)/2:.6g} {geo["half"]+thickness:.6g} {deck_height/2:.6g}" '
                 f'rgba=".26 .29 .33 1"/>')
    parts.append(f'<geom name="{name}_mag_back" type="box" '
                 f'pos="{geo["start"]-thickness/2:.6g} 0 {wall_mid_z:.6g}" '
                 f'size="{thickness/2:.6g} {geo["half"]+thickness:.6g} {wall_height/2:.6g}" '
                 f'rgba=".30 .33 .38 1"/>')
    cover_end = geo['magazine_x'] + geo['magazine_length']
    parts.append(f'<geom name="{name}_mag_top" type="box" '
                 f'pos="{(geo["start"]+cover_end)/2:.6g} 0 {wall_top+thickness/2:.6g}" '
                 f'size="{(cover_end-geo["start"])/2:.6g} {geo["half"]+thickness:.6g} {thickness/2:.6g}" '
                 f'rgba=".30 .33 .38 1"/>')
    # The chain. It passes one projectile at a time, so the links are a
    # kinematic loop that follows the drive sprocket.
    link_mass = .01
    for index in range(geo['link_count']):
        x0 = geo['start'] + index*geo['link_length']
        parts.append(f"""
      <body name="{name}_link{index}" pos="{x0:.6g} 0 {geo['link_z']:.6g}">
        <joint name="{name}_link{index}" type="slide" axis="1 0 0"/>
        <inertial pos="0 0 0" mass="{link_mass:.6g}" diaginertia="1e-6 1e-6 1e-6"/>
        <geom name="{name}_link{index}" type="box"
              size="{geo['link_length']/2:.6g} {geo['link_width']/2:.6g} {geo['link_thickness']/2:.6g}"
              group="3" contype="0" conaffinity="0" friction="1.2 .002 .0001" rgba=".48 .50 .55 1"/>
      </body>
    """)
    # Drive sprocket. The geared motor appears at the output shaft as its
    # reflected rotor inertia. Without it the speed loop has far too much
    # gain for the wheel.
    feed = motors['feed']
    reflected = float(motor['rotor_inertia_kg_m2'])*float(feed['reduction'])**2
    sprocket_z = geo['chain_top'] - geo['link_thickness'] - geo['sprocket_radius']
    parts.append(f"""
      <body name="{name}_feeder" pos="{geo['start']:.6g} 0 {sprocket_z:.6g}">
        <joint name="{name}_feed" type="hinge" axis="{vec(feed['axis'])}" damping=".002"/>
        <inertial pos="0 0 0" mass="{motor_mass+float(feeder['mass_kg']):.6g}"
                  diaginertia="{0.00024+reflected:.6g} {0.0001+reflected:.6g} {0.00024+reflected:.6g}"/>
        <geom name="{name}_feeder" type="cylinder"
              size="{geo['sprocket_radius']:.6g} {float(feeder['half_length_m']):.6g}"
              euler="1.5707963267948966 0 0" group="3" contype="0" conaffinity="0"
              friction="1.1 .002 .0001" rgba=".62 .64 .68 1"/>
      </body>
    """)
    # Front idler. The chain turns around it, so it runs at the chain speed.
    idler_z = geo['chain_top'] - geo['link_thickness'] - geo['idler_radius']
    parts.append(f"""
      <body name="{name}_idler" pos="{geo['end']:.6g} 0 {idler_z:.6g}">
        <joint name="{name}_idler" type="hinge" axis="{vec(feed['axis'])}" damping=".002"/>
        <inertial pos="0 0 0" mass="0.05" diaginertia="1.2e-5 1.2e-5 1.2e-5"/>
        <geom name="{name}_idler" type="cylinder"
              size="{geo['idler_radius']:.6g} {float(feeder['half_length_m']):.6g}"
              euler="1.5707963267948966 0 0" group="3" contype="0" conaffinity="0" rgba=".62 .64 .68 1"/>
      </body>
    """)
    for code in ('frictionL','frictionR'):
        wheel = motors[code]
        extra = float(friction.get('extra_inertia_kg_m2', 0.))
        reflected = float(motor['rotor_inertia_kg_m2'])*float(wheel['reduction'])**2
        spin = .5*float(friction['mass_kg'])*geo['wheel_radius']**2
        side = 1. if code == 'frictionL' else -1.
        parts.append(f"""
      <body name="{name}_{code}" pos="{geo['nip_x']:.6g} {side*geo['wheel_y']:.6g} {geo['ball_z']:.6g}">
        <joint name="{name}_{code}" type="hinge" axis="{vec(wheel['axis'])}" damping="5e-5"/>
        <inertial pos="0 0 0" mass="{motor_mass+float(friction['mass_kg']):.6g}"
                  diaginertia="{0.0004+reflected+extra:.6g} {0.0004+reflected+extra:.6g} {0.00018+reflected+spin+extra:.6g}"/>
        <geom name="{name}_{code}" type="cylinder" size="{geo['wheel_radius']:.6g} {geo['wheel_half']:.6g}"
              group="3" contype="0" conaffinity="0" rgba=".72 .55 .18 1"/>
      </body>
    """)
    parts.append('</body>')
    actuators = []
    for code in ('feed','frictionL','frictionR'):
        actuators.append(f'<motor name="{name}_{code}" joint="{name}_{code}" gear="1 0 0 0 0 0" '
                         f'ctrllimited="true" ctrlrange="{-limit} {limit}"/>')
    exclude = [f'<exclude body1="{name}_launcher" body2="{name}_{code}"/>'
               for code in ('feeder','idler','frictionL','frictionR')]
    return ''.join(parts), ''.join(actuators), ''.join(exclude)


def _gimbal(name, gimbal, launcher=''):
    """Return the turret bodies and actuators of one vehicle.

    The chain is chassis -> yaw -> lift (big pitch) -> head (small pitch).
    Every body is modelled in the extended pose, so joint angle zero is the
    extended attitude and a positive angle leaves it. The turret frame is
    rotated by turret_yaw_offset_rad about the yaw axis, which turns the CAD
    muzzle direction into the forward axis of the packaged model.

    The launcher XML is nested inside the head body, so the whole mechanism
    follows the head. Structural geoms collide with the field and other cars.
    """
    kin = gimbal['kinematics']
    axes = gimbal['axes']
    masses = kin['masses']
    rotor = float(masses['rotor_inertia_kg_m2'])
    offset = float(kin['turret_yaw_offset_rad'])
    turntable = float(kin['turntable_z_m'])
    big = [float(v) for v in kin['big_pitch_anchor_m']]
    small = [float(v) for v in kin['small_pitch_anchor_m']]
    head = [small[i]-big[i] for i in range(3)]
    arm = sqrt(sum(v*v for v in head))
    tilt = atan2(head[2], head[0])
    plate = kin['head']
    px = [float(v) for v in plate['plate_x_m']]
    pz = [float(v) for v in plate['plate_z_m']]
    bx = [float(v) for v in plate['barrel_x_m']]
    by = [float(v) for v in plate['barrel_y_m']]
    bz = [float(v) for v in plate['barrel_z_m']]
    yaw_mass, lift_mass, head_mass = masses['yaw'], masses['lift'], masses['head']

    def joint(code, pos=None):
        axis = axes[code]
        reduction = float(axis['reduction'])
        rng = axis.get('joint_range_rad')
        if code == 'small' and rng is not None:
            rng = [min(float(rng[0]), -0.85), float(rng[1])]
        limit = f' limited="true" range="{vec(rng)}"' if rng else ''
        at = f' pos="{vec(pos)}"' if pos else ''
        return (f'<joint name="{name}_gimbal_{code}" type="hinge" '
                f'axis="{vec(axis["joint_axis"])}"{at}{limit} '
                f'armature="{rotor*reduction**2:.6g}"/>')

    def actuator(code):
        # MIT torque is a motor quantity; the joint sees it through the ratio.
        effort = float(gimbal['motors'][code]['effort_limit_nm'])*float(axes[code]['reduction'])
        return (f'<motor name="{name}_gimbal_{code}" joint="{name}_gimbal_{code}" '
                f'gear="1 0 0 0 0 0" ctrllimited="true" ctrlrange="{-effort:.6g} {effort:.6g}"/>')

    solid = 'contype="1" conaffinity="1"'
    body = f"""
    <body name="{name}_yaw" pos="0 0 0" euler="0 0 {offset:.12g}">
      {joint('yaw', (0., 0., turntable))}
      <inertial mass="{float(yaw_mass['mass_kg']):.6g}" pos="{vec(yaw_mass['com_m'])}"
                diaginertia="{vec(yaw_mass['diaginertia_kg_m2'])}"/>
      <geom name="{name}_turntable" type="cylinder"
            size="{float(kin['turntable_diameter_m'])/2:.6g} 0.0075" pos="0 0 {turntable:.6g}"
            {solid} rgba=".30 .33 .38 1"/>
      <geom name="{name}_yaw_post" type="box" pos="0 0 {(turntable+big[2])/2:.6g}"
            size="0.02 0.028 {(big[2]-turntable)/2:.6g}"
            {solid} rgba=".26 .29 .33 1"/>
      <body name="{name}_lift" pos="{vec(big)}">
        {joint('big')}
        <inertial mass="{float(lift_mass['mass_kg']):.6g}" pos="{vec(lift_mass['com_m'])}"
                  diaginertia="{vec(lift_mass['diaginertia_kg_m2'])}"/>
        <geom name="{name}_arm" type="box" pos="{head[0]/2:.6g} 0 {head[2]/2:.6g}"
              size="{arm/2:.6g} 0.012 0.008" euler="0 {-tilt:.12g} 0"
              {solid} rgba=".34 .37 .42 1"/>
        <body name="{name}_head" pos="{vec(head)}">
          {joint('small')}
          <camera name="{name}_camera" pos=".05 0 .045" xyaxes="0 -1 0 0 0 1" fovy="{CAMERA_FOV}"/>
          <inertial mass="{float(head_mass['mass_kg']):.6g}" pos="{vec(head_mass['com_m'])}"
                    diaginertia="{vec(head_mass['diaginertia_kg_m2'])}"/>
          <geom name="{name}_head_plate" type="box"
                pos="{(px[0]+px[1])/2:.6g} 0 {(pz[0]+pz[1])/2:.6g}"
                size="{(px[1]-px[0])/2:.6g} 0.04 {(pz[1]-pz[0])/2:.6g}"
                {solid} rgba=".22 .25 .30 1"/>
          <geom name="{name}_barrel" type="box"
                pos="{(bx[0]+bx[1])/2:.6g} {(by[0]+by[1])/2:.6g} {(bz[0]+bz[1])/2:.6g}"
                size="{(bx[1]-bx[0])/2:.6g} {(by[1]-by[0])/2:.6g} {(bz[1]-bz[0])/2:.6g}"
                {solid} rgba=".16 .18 .21 1"/>
          {launcher}
        </body>
      </body>
    </body>"""
    actuators = ''.join(actuator(code) for code in ('yaw','small','big'))
    return body, actuators


def _projectiles(name, spawn, spec, geo, gimbal=None):
    """Return the free bodies in one projectile pool.

    MuJoCo only allows a free joint on a top level body, so the projectile
    cannot be nested in the chassis. It is a free body without contacts: the
    launcher places it, gravity and drag carry it to the target.
    """
    projectile = spec['projectile']
    friction = vec(projectile['friction'])
    if gimbal:
        # The magazine sits on the head, so the slot is given in the turret
        # frame and rotated by the turret reference.
        kin = gimbal['kinematics']
        mount = [float(v) for v in kin['launcher_mount']['pos_m']]
        anchor = [float(v) for v in kin['small_pitch_anchor_m']]
        slot = (anchor[0]+mount[0]+geo['magazine_x'],
                anchor[1]+mount[1],
                anchor[2]+mount[2]+geo['ball_z'])
        world = _spawn_point(spawn, slot, float(kin['turret_yaw_offset_rad']))
    else:
        slot = (geo['magazine_x'], 0., geo['ball_z'])
        world = _spawn_point(spawn, slot)
    bodies = [f"""
    <body name="{name}_ball{index}" pos="{world[0]:.9g} {world[1]:.9g} {world[2]:.9g}">
      <freejoint name="{name}_ball{index}_root"/>
      <geom name="{name}_ball{index}" type="sphere" size="{geo['radius']:.6g}" mass="{geo['mass']:.6g}"
            condim="6" priority="2" group="3" contype="0" conaffinity="0"
            friction="{friction}" solref=".01 .5" rgba=".92 .92 .94 1"/>
    </body>""" for index in range(geo['count'])]
    return ''.join(bodies)


def _guard_asset():
    # Frame_394653 has two thin, rounded plates at each corner. Sample
    # the outer 110 mm arc every 11.25 degrees (sagitta below 0.54 mm).
    edge = [(.130, .232), (.130, .295), (.135, .300)]
    edge.extend((.190+.110*sin(k*pi/16), .190+.110*cos(k*pi/16)) for k in range(9))
    edge.extend([(.300, .135), (.295, .130), (.232, .130), (.171, .171)])
    vertices = vec(v for z in (-.0015, .0015) for x,y in edge for v in (x,y,z))
    return f'<asset><mesh name="cross_guard" vertex="{vertices}"/></asset>'


def _guards(name, spec):
    # Welded, massless contact proxies. Mass and inertia are already in Frame.
    parts = [f'<body name="{name}_guards">']
    for corner in range(4):
        for layer,z in enumerate((-.08300152, -.03500152)):
            parts.append(f'<geom name="{name}_guard{corner}_{layer}" type="mesh" mesh="cross_guard" '
                         f'mass="0" pos="0 0 {z}" euler="0 0 {corner*pi/2}" />')
    # Frame_26303c and Frame_44566a include a narrow projection beyond
    # the main housing. Avoid filling its whole bounding box out to 285 mm.
    sign = 1 if spec.get('cad_half_turn') else -1
    for label,x,y,z,dx,dy,dz in (
        ('shelf', .2151,-.154,.045, .035,.026,.0015),
        ('case', .2258,-.1579,.0584, .0222,.0226,.0119),
        ('cap', .225,-.1579,.07515, .015,.014,.00485),
        ('pin', .2666,-.16575,.05185, .0186,.0018,.0018),
    ):
        parts.append(f'<geom name="{name}_{label}" type="box" mass="0" '
                     f'pos="{sign*x} {sign*y} {z}" size="{dx} {dy} {dz}" />')
    return ''.join(parts)+'</body>'


def assembly(i, spawn, spec, team=0, shooter=None, gimbal=None):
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
    """]
    if not gimbal:
        parts.append(f'<camera name="{name}_camera" pos="{vec(CAMERA_POS)}" '
                     f'xyaxes="0 -1 0 {-sin(CAMERA_PITCH)} 0 {cos(CAMERA_PITCH)}" fovy="{CAMERA_FOV}"/>')
    for index, box in enumerate(spec['boxes']):
        parts.append(f'<geom name="{name}_panel{index}" type="box" pos="{vec(box["pos"])}" '
                     f'size="{vec(box["size"])}" rgba=".29 .36 .44 1"/>')
    parts.append(cross_markers(name, team, spec['boxes']))
    parts.append(_guards(name, spec))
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
                  solref=".004 1" rgba=".07 .08 .09 1"/>
          </body>
        </body>""")
        actuators.append(f'<motor name="{name}_{code}" jointinparent="{name}_spin{j}" '
                         f'gear="{vec(axle)} 0 0 0" ctrllimited="true" ctrlrange="{-MAX_EFFORT} {MAX_EFFORT}"/>')
        exclude.append(f'<exclude body1="{name}" body2="{name}_wheel{j}"/>')
        exclude.append(f'<exclude body1="{name}_guards" body2="{name}_wheel{j}"/>')
    return ''.join(parts)+'</body>', ''.join(actuators), ''.join(exclude)


def build_parts(seats, spec, shooter=None, gimbal=None):
    if shooter is None and SHOOTER_INSTALLED:
        shooter = shooter_definition()
    if gimbal is None and shooter and GIMBAL_INSTALLED:
        gimbal = gimbal_definition()
    bodies,motors,contact = zip(*(assembly(i,s,spec,team,shooter,gimbal) for i,s,team in seats))
    bodies,motors,contact = list(bodies),list(motors),list(contact)
    if shooter:
        geo = launcher_geometry(shooter, _front(spec))
        launchers = []
        for slot, (i, spawn, _) in enumerate(seats):
            name = f'cart_{i}'
            if gimbal:
                mount = gimbal['kinematics']['launcher_mount']['pos_m']
                body,actuators,exclude = _launcher(name,shooter,geo,mount)
                turret,turret_actuators = _gimbal(name,gimbal,body)
                # The turret is emitted inside the vehicle body, and the
                # launcher rides on the head.
                bodies[slot] = bodies[slot][:-len('</body>')] + turret + '</body>'
                launchers.append(actuators+turret_actuators)
                structure = [name, *(name+'_'+part for part in ('yaw','lift','head','launcher'))]
                contact[slot] += exclude + ''.join(
                    f'<exclude body1="{a}" body2="{b}"/>' for a,b in combinations(structure, 2))
            else:
                body,actuators,exclude = _launcher(name,shooter,geo)
                # The launcher is welded to the chassis, so it is emitted inside
                # the vehicle body rather than as a sibling.
                bodies[slot] = bodies[slot][:-len('</body>')] + body + '</body>'
                launchers.append(actuators)
                contact[slot] += exclude
            bodies.append(_projectiles(name,spawn,shooter,geo,gimbal))
        # The drive actuators follow the wheel actuators so the wheel order
        # of the sample car stays the same.
        motors = motors + launchers
    return bodies, motors, contact, _guard_asset()


def build(spawns, spec, shooter=None, gimbal=None):
    seats = [(i, spawn, int(i >= len(spawns)//2)) for i, spawn in enumerate(spawns)]
    bodies, motors, contact, assets = build_parts(seats, spec, shooter, gimbal)
    return ''.join(bodies), (MARKER_ASSET + assets + '<contact>' + ''.join(contact) + '</contact>'
                             '<actuator>' + ''.join(motors) + '</actuator>')


def turret_axes(forward, left, theta, velocity_cmd):
    """Rotate FLU translation once. Diagonal keys can exceed an EtherCAT
    channel after rotation. SI velocity commands retain their scale."""
    c, s = cos(theta), sin(theta)
    x, y = forward*c - left*s, forward*s + left*c
    norm = 1. if velocity_cmd else max(1., hypot(x, y))
    return x/norm, y/norm


class CrossCart:
    def armor_vision(self, team, **options):
        from .armor_vision import ArmorVisionSystem
        return ArmorVisionSystem(self.model, self.index, team, profile='cross', **options)

    def __init__(self, model, i, spec, shooter=None, gimbal=None, *, team=0):
        from .cross_native import new_controller
        from .cross_shooter import build_controller
        self.controller = new_controller()
        self.dt = float(model.opt.timestep)
        self.spec = spec
        name = f'cart_{i}'
        self.camera_name = name+'_camera'
        self.model = model
        self.team = team
        self.led_geom_ids = led_geom_ids(model, i)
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
        self.shooter = None
        self.shooter_actuators = {}
        self.shooter_spec = shooter
        self.geometry = launcher_geometry(shooter, _front(spec)) if shooter else None
        self.projectile_bodies = []
        self.projectile_dofs = []
        self.projectile_qpos = []
        self.link_qpos = []
        self.link_dof = []
        self.index = i
        self.referee = None
        self.chain_phase = 0.
        self.ball_stage = []
        self.disabled = False
        self.limping = False
        self.wheel_dofs = [int(model.joint(f'{name}_spin{j}').dofadr[0])+axis
                           for j in range(4) for axis in range(3)]
        self.projectile_type = self.geometry['type'] if self.geometry else 'small'
        self.gimbal_spec = gimbal
        self.gimbal = None
        self.gimbal_actuators = {}
        self.gimbal_axes = {}
        self.gimbal_rates = (0., 0.)
        self.launcher_body_id = self.body_id
        self.rune = None
        self.vision = None
        if gimbal:
            self.gimbal = cross_gimbal.build_controller(gimbal)
            self.vision = RuneVisionTracker()
            self.gimbal_rates = (float(gimbal['input']['room_yaw_rate_rad_s']),
                                 float(gimbal['input']['room_pitch_rate_rad_s']))
            for code in cross_gimbal.AXES:
                actuator = model.actuator(f'{name}_gimbal_{code}')
                joint = model.joint(f'{name}_gimbal_{code}')
                axis = gimbal['axes'][code]
                self.gimbal_actuators[code] = (int(actuator.id), int(joint.dofadr[0]),
                                               int(joint.qposadr[0]))
                self.gimbal_axes[code] = dict(
                    origin=cross_gimbal.raw_rad(float(axis['origin_code'])),
                    direction=float(axis['direction']),
                    reduction=float(axis['reduction']))
        self.gimbal_dofs = [dof for _, dof, _ in self.gimbal_actuators.values()]
        self.brake_dofs = self.wheel_dofs + self.gimbal_dofs
        self.brake_joints = model.dof_jntid[self.gimbal_dofs]
        self.brake_angles = model.jnt_qposadr[self.brake_joints]
        self.running_damping = model.dof_damping[self.brake_dofs]
        self.running_springs = model.jnt_stiffness[self.brake_joints]
        self.running_refs = model.qpos_spring[self.brake_angles]
        if shooter:
            # The launcher frame carries the magazine, the nip and the muzzle,
            # so the projectile is placed in that frame and not in the chassis.
            self.launcher_body_id = int(model.body(f'{name}_launcher').id)
            self.shooter = build_controller(shooter)
            self.armor_radius = max(np.linalg.norm(np.abs(box['pos']) + box['size'])
                                    for box in spec['boxes'])
            for code in ('feed','frictionL','frictionR'):
                actuator = model.actuator(f'{name}_{code}')
                joint = model.joint(f'{name}_{code}')
                self.shooter_actuators[code] = (int(actuator.id), int(joint.dofadr[0]))
            self.sprocket_qpos = int(model.joint(f'{name}_feed').qposadr[0])
            self.sprocket_dof = int(model.joint(f'{name}_feed').dofadr[0])
            self.idler_qpos = int(model.joint(f'{name}_idler').qposadr[0])
            self.idler_dof = int(model.joint(f'{name}_idler').dofadr[0])
            for index in range(self.geometry['link_count']):
                joint = model.joint(f'{name}_link{index}')
                self.link_qpos.append(int(joint.qposadr[0]))
                self.link_dof.append(int(joint.dofadr[0]))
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

    @property
    def drive_limits(self):
        return self.controller.limits

    @drive_limits.setter
    def drive_limits(self, limits):
        self.controller.limits = limits

    @property
    def stage(self):
        if FLIGHT in self.ball_stage:
            return FLIGHT
        return NIP if NIP in self.ball_stage else MAGAZINE

    def flying(self):
        return (i for i, stage in enumerate(self.ball_stage) if stage == FLIGHT)

    def reset(self):
        self.enable()
        self.controller.reset()
        self.angles.fill(0.)
        if self.gimbal is not None:
            self.gimbal.reset()
        if self.vision is not None:
            self.vision.reset()
        if self.shooter is not None:
            self.shooter.reset()
            self.ball_stage = [MAGAZINE] * len(self.projectile_bodies)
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
        """Remove drive effort without freezing passive dynamics or airborne rounds."""
        if not self.disabled:
            set_fiducial_lit(self.model, self.led_geom_ids, False, self.team)
            self.controller.reset()
            self.command = self.controller.step(self.dt, 0., 0., 0., False, True,
                                                data.actuator_velocity[self.motors])
            self.shooter.reset()
            # Passive parking brakes. The unpowered arm would otherwise fall
            # through its travel and throw the chassis out of alignment. A
            # finite spring holds the current pose, allowing external impacts.
            brake = self.shooter_spec['robot']['parking_brake']
            self.model.dof_damping[self.gimbal_dofs] = brake['gimbal_damping_nm_s_rad']
            self.model.qpos_spring[self.brake_angles] = data.qpos[self.brake_angles]
            self.model.jnt_stiffness[self.brake_joints] = brake['gimbal_stiffness_nm_rad']
        if not self.disabled or limp != self.limping:
            if self.limping:
                self.controller.reset()
            self.model.dof_damping[self.wheel_dofs] = (
                self.running_damping[:len(self.wheel_dofs)] if limp
                else self.shooter_spec['robot']['parking_brake']['wheel_damping_nm_s_rad'])
            self.disabled, self.limping = True, limp
        data.ctrl[self.motors] = 0.
        for actuator, *_ in (*self.gimbal_actuators.values(), *self.shooter_actuators.values()):
            data.ctrl[actuator] = 0.

    def observe_disabled(self, data):
        """Keep motor feedback telemetry synced with passive coast-down while disabled."""
        now_ms = int(round(data.time * 1000))
        if self.shooter is not None:
            for code, (actuator, dof) in self.shooter_actuators.items():
                reduction = float(self.shooter_spec['motors'][code]['reduction'])
                rpm = data.qvel[dof] * 60. / (2 * pi) * reduction
                current = data.actuator_force[actuator] / TORQUE_PER_AMP * TICKS_PER_AMP
                self.shooter.update_feedback(code, rpm, current, now_ms)
        if self.gimbal is not None:
            for code, (actuator, dof, qpos_adr) in self.gimbal_actuators.items():
                axis = self.gimbal_axes[code]
                sign, reduction = axis['direction'], axis['reduction']
                position = axis['origin'] + sign * data.qpos[qpos_adr] * reduction
                velocity = sign * data.qvel[dof] * reduction
                effort = data.actuator_force[actuator] / (sign * reduction)
                self.gimbal.update_feedback(code, position, velocity, effort, now_ms)

    def drive(self, data, forward, left, turn, boost, brake, feed=False, fire=False,
              yaw=0., pitch=0., posture=None, yaw_step=0., pitch_step=0., frame='chassis',
              vision=False, velocity_cmd=False):
        if data.time<=self.time:
            self.controller.reset()
            self.angles.fill(0.)
            if self.shooter is not None:
                self.shooter.reset()
            if self.gimbal is not None:
                self.gimbal.reset()
            if self.vision is not None:
                self.vision.reset()
        self.time = data.time
        turret_drive = frame == 'turret' and self.gimbal is not None
        if turret_drive and (forward or left):
            _, _, yaw_q = self.gimbal_actuators['yaw']
            theta = float(data.qpos[yaw_q])
            forward, left = turret_axes(forward, left, theta, velocity_cmd)
        rates = data.actuator_velocity[self.motors]
        self.angles += self.dt*rates
        if velocity_cmd:
            self.command = self.controller.step_velocity(self.dt, forward, left, turn, brake, rates)
        else:
            self.command = self.controller.step(self.dt,forward,left,turn,boost,brake,rates)
        data.ctrl[self.motors] = self.command.torques
        if self.disabled:
            return False
        if self.gimbal is not None:
            self._aim(data, yaw, pitch, posture, yaw_step, pitch_step,
                      stabilize=turret_drive, vision=bool(vision))
        if self.shooter is not None:
            # The firmware only feeds while the head is extended and healthy.
            allowed = self.gimbal is None or (self.gimbal.shooter_allowed()
                                               and posture not in ('retract', 'retracted'))
            v_fire = fire
            v_feed = feed
            if (self.vision is not None and self.vision.enabled
                    and self.vision.target.valid and allowed):
                if self.vision.target.reachable:
                    v_fire = True
                if self.vision.target.auto_fire:
                    v_feed = True
                    v_fire = True
            self._shoot(data, v_feed and allowed, v_fire and allowed)
            return self._release(data)
        return False

    def _aim(self, data, yaw, pitch, posture, yaw_step=0., pitch_step=0.,
             stabilize=False, vision=False):
        """Feed the gimbal controller and convert its torque commands.

        The room input carries keyboard rates in [-1, 1] plus optional one-shot
        mouse angular deltas (yaw_step, pitch_step in rad). Positive yaw turns
        counter-clockwise and positive pitch raises the muzzle. When stabilize
        is enabled (operator turret-frame driving), counter-feed the chassis
        yaw rate so chassis turns/spins keep the view steady in world space.
        When vision is enabled on UC, feed absolute motor targets from
        RuneVisionTracker matching crosstunnel-infantry's InfantryAim contract.
        """
        now_ms = int(round(data.time*1000))
        goal = {'extend': cross_gimbal.GOAL_EXTENDED,
                'extended': cross_gimbal.GOAL_EXTENDED,
                'retract': cross_gimbal.GOAL_RETRACTED,
                'retracted': cross_gimbal.GOAL_RETRACTED}.get(posture, cross_gimbal.KEEP)
        for code,(actuator,dof,qpos_adr) in self.gimbal_actuators.items():
            axis = self.gimbal_axes[code]
            sign, reduction = axis['direction'], axis['reduction']
            position = axis['origin'] + sign*data.qpos[qpos_adr]*reduction
            velocity = sign*data.qvel[dof]*reduction
            # The motor coordinate runs opposite to the joint on this axis,
            # so the sign belongs to the torque conversion as well.
            effort = data.actuator_force[actuator]/(sign*reduction)
            self.gimbal.update_feedback(code, position, velocity, effort, now_ms)

        use_vision = False
        reset_aim = False
        aim_yaw = 0.
        aim_pitch = 0.
        if self.vision is not None:
            was_on = self.vision.enabled
            want = bool(vision and self.rune is not None)
            self.vision.enabled = want
            if want and self.gimbal.shooter_allowed() and posture not in ('retract', 'retracted'):
                vt = self.vision.update(data, self, self.rune, now_ms, self.rune.t)
                if vt.valid:
                    use_vision = True
                    aim_yaw = vt.aim_yaw
                    aim_pitch = vt.aim_pitch
            else:
                self.vision.target.auto_fire = False
                if not want:
                    self.vision.target.valid = False
                    if was_on:
                        reset_aim = True

        yaw_delta = float(yaw)*self.gimbal_rates[0]*self.dt + float(yaw_step)
        if not use_vision and stabilize and self.gimbal.shooter_allowed() and posture not in ('retract', 'retracted'):
            chassis_wz = float(data.qvel[self.qvel_adr + 5])
            if abs(chassis_wz) > .01:
                yaw_delta -= chassis_wz * self.dt
        intent = cross_gimbal.Intent(
            yaw_delta=0. if use_vision else yaw_delta,
            pitch_delta=0. if use_vision else float(pitch)*self.gimbal_rates[1]*self.dt + float(pitch_step),
            posture=goal,
            vision_requested=use_vision,
            absolute_aim=use_vision,
            reset_aim=reset_aim,
            aim_yaw=aim_yaw,
            aim_pitch=aim_pitch)
        output = self.gimbal.step(self.dt, now_ms, intent)
        for code,(actuator,_,_) in self.gimbal_actuators.items():
            axis = self.gimbal_axes[code]
            data.ctrl[actuator] = output[code]*axis['direction']*axis['reduction']

    def _shoot(self, data, feed, fire):
        """Feed the launcher controller and convert its current commands."""
        shooter = self.shooter
        now_ms = int(round(data.time*1000))
        for code,(actuator,dof) in self.shooter_actuators.items():
            reduction = float(self.shooter_spec['motors'][code]['reduction'])
            rpm = data.qvel[dof]*60./(2*pi)*reduction
            current = data.actuator_force[actuator]/TORQUE_PER_AMP*TICKS_PER_AMP
            shooter.update_feedback(code, rpm, current, now_ms)
        output = shooter.step(self.dt, now_ms, feed, fire)
        # The firmware leaves output[2] unused: 0 feed, 1 left friction wheel,
        # 3 right friction wheel.
        for code,ticks in (('feed',output[0]),('frictionL',output[1]),('frictionR',output[3])):
            actuator,_ = self.shooter_actuators[code]
            data.ctrl[actuator] = ticks/TICKS_PER_AMP*TORQUE_PER_AMP

    def begin_flight_step(self, data):
        """Save segment starts and apply drag, including on the launch step."""
        if FLIGHT not in self.ball_stage:
            return
        projectile = self.shooter_spec['projectile']
        linear = float(projectile.get('drag_linear', 0.))
        quadratic = float(projectile.get('drag_quadratic', 0.))
        mass = self.geometry['mass']
        for i in self.flying():
            dof = self.projectile_dofs[i]
            q = self.projectile_qpos[i]
            self.ball_prev[i] = data.qpos[q:q+3]
            velocity = data.qvel[dof:dof+3]
            speed = float(np.sqrt(velocity @ velocity))
            # The applied force survives the step, so it is written and not
            # accumulated.
            data.qfrc_applied[dof:dof+3] = -(linear+quadratic*speed)*velocity*mass

    # -- the launcher ------------------------------------------------------
    def _drive_chain(self, data):
        """Move the chain links with the drive sprocket."""
        geo = self.geometry
        phase = data.qpos[self.sprocket_qpos]*geo['sprocket_radius']
        speed = data.qvel[self.sprocket_dof]*geo['sprocket_radius']
        run = geo['run']
        for index,adr in enumerate(self.link_qpos):
            offset = (phase + index*geo['link_length']) % run
            data.qpos[adr] = offset - index*geo['link_length']
            data.qvel[self.link_dof[index]] = speed
        ratio = geo['sprocket_radius']/geo['idler_radius']
        data.qpos[self.idler_qpos] = data.qpos[self.sprocket_qpos]*ratio
        data.qvel[self.idler_dof] = speed/geo['idler_radius']
        self.chain_phase = phase

    def _station(self, data, x):
        base = data.xmat[self.launcher_body_id].reshape(3, 3)
        return data.xpos[self.launcher_body_id] + base[:, 0]*x + base[:, 2]*self.geometry['ball_z']

    def prepare(self, data):
        """Set kinematic link and parked pool coordinates before mj_step1."""
        if self.shooter is None:
            return
        self._drive_chain(data)
        # Free joints are consecutive in each cart's pool.
        q, v = self.projectile_qpos[0], self.projectile_dofs[0]
        count = len(self.ball_stage)
        positions = data.qpos[q:q+7*count].reshape(count, 7)
        velocities = data.qvel[v:v+6*count].reshape(count, 6)
        parked = slice(None)
        if FLIGHT in self.ball_stage:
            parked = [i for i,stage in enumerate(self.ball_stage) if stage != FLIGHT]
        positions[parked, :3] = self._station(data, self.geometry['magazine_x'])
        positions[parked, 3:] = data.xquat[self.launcher_body_id]
        velocities[parked] = 0.
        if NIP in self.ball_stage:
            positions[self.ball_stage.index(NIP), :3] = self._station(data, self.geometry['nip_x'])

    def recycle(self, data, i):
        q, v = self.projectile_qpos[i], self.projectile_dofs[i]
        self.ball_stage[i] = MAGAZINE
        self.flight_age[i] = self.flight_distance[i] = 0.
        data.qpos[q:q+3] = self._station(data, self.geometry['magazine_x'])
        data.qvel[v:v+6] = 0.
        data.qfrc_applied[v:v+3] = 0.

    def _may_fire(self):
        return self.referee is None or self.referee.can_fire(self.index)

    def _estimated_speed(self, wheel_rpm):
        return abs(wheel_rpm)*2*pi/60*self.geometry['wheel_radius']

    def _release(self, data):
        """Use this tick's controller outputs, including the explicit trigger gate."""
        geo, motor = self.geometry, self.shooter
        if self.referee and self.referee.ammo[self.index] <= 0:
            return False
        if (NIP not in self.ball_stage and MAGAZINE in self.ball_stage
                and motor.ramped_turntable > 0. and motor.feed.speed >= geo['feed_release_rpm']
                and (self.supply_phase is None
                     or self.chain_phase - self.supply_phase >= geo['ball_pitch'])):
            i = self.ball_stage.index(MAGAZINE)
            self.ball_stage[i] = NIP
            self.supply_phase = self.chain_phase
            q = self.projectile_qpos[i]
            data.qpos[q:q+3] = self._station(data, geo['nip_x'])
        if NIP not in self.ball_stage or not motor.enabled or not self._may_fire():
            return False
        command = max(abs(motor.ramped_shooter1), abs(motor.ramped_shooter2))
        actual = (abs(motor.friction1.speed) + abs(motor.friction2.speed)) / 2.
        if min(command, actual) < geo['fire_speed_rpm']:
            return False
        i = self.ball_stage.index(NIP)
        q, v = self.projectile_qpos[i], self.projectile_dofs[i]
        muzzle = self._station(data, geo['muzzle_x'])
        self.launch_speed = self._estimated_speed(actual)
        axis = data.xmat[self.launcher_body_id].reshape(3, 3)[:, 0]
        data.qpos[q:q+3] = muzzle
        data.qvel[v:v+3] = point_velocity(self.model, data, self.launcher_body_id, muzzle) + axis*self.launch_speed
        self.ball_stage[i] = FLIGHT
        self.supply_phase = self.chain_phase
        return True

    # -- reporting ---------------------------------------------------------
    def telemetry(self, data):
        state = dict(targets=[round(float(t),5) for t in self.command.targets],
                    torques=data.actuator_force[self.motors].round(5).tolist(),
                    rates=data.actuator_velocity[self.motors].round(5).tolist(),
                    angles=self.angles.round(5).tolist(), slides=data.qpos[self.slides].round(6).tolist(),
                    limited=bool(self.command.limited))
        if self.shooter is not None:
            state['shooter'] = self.shooter.state()
            shooter = state['shooter']
            state['launcher'] = dict(
                stage=self.stage, in_flight=self.ball_stage.count(FLIGHT),
                ammo=self.referee.ammo[self.index] if self.referee else None,
                ammo_max=self.referee.capacity[self.index] if self.referee else None,
                friction1_rpm=round(float(shooter['friction1_rpm']),1),
                friction2_rpm=round(float(shooter['friction2_rpm']),1),
                launch_speed=round(self.launch_speed,4),
                chain_phase=round(float(self.chain_phase % self.geometry['run']),6),
                chain_speed=round(float(data.qvel[self.sprocket_dof])*self.geometry['sprocket_radius'],5),
                feed_rpm=round(float(shooter['feed_rpm']),1),
                friction_rpm=round(float(shooter['friction1_rpm']),1))
        if self.gimbal is not None:
            state['gimbal'] = self.gimbal.state()
            if self.disabled:
                state['gimbal'].update(enabled=False, shooter_allowed=False, manual=False)
                for axis in state['gimbal']['axes'].values():
                    axis['effort'] = 0.
            state['gimbal']['joints'] = {code: round(float(data.qpos[q]), 5)
                                          for code, (_, _, q) in self.gimbal_actuators.items()}
        if self.vision is not None:
            state['vision'] = self.vision.snapshot()
        return state

    def projectiles(self, data):
        """Only publish airborne positions to the renderer."""
        return [data.qpos[self.projectile_qpos[i]:self.projectile_qpos[i]+3].round(5).tolist()
                for i in self.flying()]

    def armor_world(self, data):
        """World oriented faces of the armor modules of this vehicle.

        The four modules are the armor boxes of the CAD export, so the
        attacked face is the outer surface of a box the chassis already
        carries. The training room adds no armor geometry of its own.
        """
        if self.shooter_spec is None:
            return []
        base = data.xmat[self.body_id].reshape(3,3)
        origin = data.xpos[self.body_id]
        boxes = self.spec['boxes']
        plates = []
        for index,plate in enumerate(self.shooter_spec['armor']['plates']):
            box = boxes[int(plate['box'])]
            centre = np.array(box['pos'],dtype=float)
            size = np.array(box['size'],dtype=float)
            axis = int(plate['axis'])
            sign = float(plate['sign'])
            normal = np.zeros(3)
            normal[axis] = sign
            # The attacked face is the outer surface of the CAD box.
            face_local = centre + normal*size[axis]
            others = [i for i in range(3) if i != axis]
            tangent = np.zeros(3)
            tangent[others[0]] = 1.
            face = origin + base @ face_local
            # The CAD export stores half sizes, so the face of a module is
            # twice the stored size and its half extents are the sizes.
            gid = int(self.model.body_geomadr[self.body_id]) + 1 + int(plate['box'])
            plates.append(dict(index=index, geom=gid, center=face, normal=base @ normal,
                               tangent=base @ tangent, up=base[:,2], face=face,
                               half=(float(size[others[0]]), float(size[others[1]]))))
        return plates

    def info(self,spec):
        info = dict(spec['chassis'],revision=SOURCE_REVISION,
                    controller='C++' if self.controller.native else 'Python',
                    total_mass_kg=float(self.model.body_subtreemass[self.body_id]), order=WHEELS)
        if self.shooter_spec:
            geo = self.geometry
            info['launcher'] = dict(
                magazine=[geo['magazine_x'],0.,geo['ball_z']],
                chain=[geo['start'],geo['end']],
                nip=[geo['nip_x'],0.,geo['ball_z']],
                muzzle=[geo['muzzle_x'],0.,geo['ball_z']],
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
                projectile_type=geo['type'])
        if self.gimbal_spec:
            assembly_file = LOCAL/'cross-turret-assembly.json'
            if assembly_file.is_file():
                info['turret_assembly'] = json.loads(assembly_file.read_text(encoding='utf8'))
            kin = self.gimbal_spec['kinematics']
            info['gimbal'] = dict(
                turret_yaw_offset=kin['turret_yaw_offset_rad'],
                big_anchor=kin['big_pitch_anchor_m'],
                small_anchor=kin['small_pitch_anchor_m'],
                arm_length=kin['arm_length_m'],
                launcher_mount=kin['launcher_mount']['pos_m'],
                head=kin['head'],
                axes={code: dict(axis=self.gimbal_spec['axes'][code]['joint_axis'],
                                 origin=self.gimbal_spec['axes'][code]['origin_code'],
                                 reduction=self.gimbal_spec['axes'][code]['reduction'],
                                 direction=self.gimbal_spec['axes'][code]['direction'],
                                 range=self.gimbal_spec['axes'][code]['joint_range_rad'])
                      for code in cross_gimbal.AXES})
        return info
