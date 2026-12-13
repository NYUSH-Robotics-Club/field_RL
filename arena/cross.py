"""Chassis-fixed drive axes and the magazine and chain launcher.

The vehicle carries the launcher deployed from the crosstunnel-infantry
firmware. The feed motor turns a drive sprocket and the chain below the
magazine carries a single projectile up to the nip of two friction wheels.

The launcher geometry lives in local-models/cross-shooter.json and the
control law in arena/cross_shooter.py. The launcher and the armor modules
are welded to the chassis. The projectile is a free body, so gravity gives a
shot its real drop.

How the projectile reaches the nip is not solved by the simulator: the
firmware decides when the feeder pushes a projectile forward and the
training room follows that decision. The chain links move with the drive
sprocket so the mechanism reads correctly on screen, the projectile is
placed at the nip when the turntable runs and it leaves the muzzle with the
estimated surface speed of the friction wheels. Its flight, its drop and the
hit on an armor module are a full dynamic solve.
"""
import json
from math import atan2,cos,sin,sqrt,pi
from pathlib import Path

import numpy as np

from . import cross_gimbal
from .cart import CAMERA_POS, CAMERA_PITCH, CAMERA_FOV, PROFILES
from .cross_motion import WHEELS, MAX_EFFORT, SOURCE_REVISION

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


def definition():
    if not INSTALLED:
        raise ValueError('未安装本地底盘')
    return json.loads((LOCAL/'cross-model.json').read_text(encoding='utf8'))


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
                reload_distance=float(feed['reload_distance_m']),
                speed_limit=float(entry.get('muzzle_speed_limit_mps', 50.)))


def _launcher(name, spec, geo, pos=(0.,0.,0.)):
    """Return the launcher bodies, actuators and exclusions for one vehicle.

    The magazine holds one projectile, the feed motor turns the drive
    sprocket and the chain below the magazine carries the projectile to the
    friction wheels. Both friction wheels spin about a vertical axis and
    squeeze the projectile, so the firmware signs give the forward
    direction.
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
              contype="0" conaffinity="0" friction="1.2 .002 .0001" rgba=".48 .50 .55 1"/>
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
              euler="1.5707963267948966 0 0" contype="0" conaffinity="0"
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
              euler="1.5707963267948966 0 0" contype="0" conaffinity="0" rgba=".62 .64 .68 1"/>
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
        <joint name="{name}_{code}" type="hinge" axis="{vec(wheel['axis'])}" damping=".002"/>
        <inertial pos="0 0 0" mass="{motor_mass+float(friction['mass_kg']):.6g}"
                  diaginertia="{0.0004+reflected+extra:.6g} {0.0004+reflected+extra:.6g} {0.00018+reflected+spin+extra:.6g}"/>
        <geom name="{name}_{code}" type="cylinder" size="{geo['wheel_radius']:.6g} {geo['wheel_half']:.6g}"
              contype="0" conaffinity="0" rgba=".72 .55 .18 1"/>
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
    follows the head. The stand-in geoms carry no contact: the corridor is
    guarded by the joint ranges, the firmware phase check and the clearance
    assertions of the tests, never by a contact solve.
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

    quiet = 'contype="0" conaffinity="0"'
    body = f"""
    <body name="{name}_yaw" pos="0 0 0" euler="0 0 {offset:.12g}">
      {joint('yaw', (0., 0., turntable))}
      <inertial mass="{float(yaw_mass['mass_kg']):.6g}" pos="{vec(yaw_mass['com_m'])}"
                diaginertia="{vec(yaw_mass['diaginertia_kg_m2'])}"/>
      <geom name="{name}_turntable" type="cylinder"
            size="{float(kin['turntable_diameter_m'])/2:.6g} 0.0075" pos="0 0 {turntable:.6g}"
            {quiet} rgba=".30 .33 .38 1"/>
      <geom name="{name}_yaw_post" type="box" pos="0 0 {(turntable+big[2])/2:.6g}"
            size="0.02 0.028 {(big[2]-turntable)/2:.6g}"
            {quiet} rgba=".26 .29 .33 1"/>
      <body name="{name}_lift" pos="{vec(big)}">
        {joint('big')}
        <inertial mass="{float(lift_mass['mass_kg']):.6g}" pos="{vec(lift_mass['com_m'])}"
                  diaginertia="{vec(lift_mass['diaginertia_kg_m2'])}"/>
        <geom name="{name}_arm" type="box" pos="{head[0]/2:.6g} 0 {head[2]/2:.6g}"
              size="{arm/2:.6g} 0.012 0.008" euler="0 {-tilt:.12g} 0"
              {quiet} rgba=".34 .37 .42 1"/>
        <body name="{name}_head" pos="{vec(head)}">
          {joint('small')}
          <inertial mass="{float(head_mass['mass_kg']):.6g}" pos="{vec(head_mass['com_m'])}"
                    diaginertia="{vec(head_mass['diaginertia_kg_m2'])}"/>
          <geom name="{name}_head_plate" type="box"
                pos="{(px[0]+px[1])/2:.6g} 0 {(pz[0]+pz[1])/2:.6g}"
                size="{(px[1]-px[0])/2:.6g} 0.04 {(pz[1]-pz[0])/2:.6g}"
                {quiet} rgba=".22 .25 .30 1"/>
          <geom name="{name}_barrel" type="box"
                pos="{(bx[0]+bx[1])/2:.6g} {(by[0]+by[1])/2:.6g} {(bz[0]+bz[1])/2:.6g}"
                size="{(bx[1]-bx[0])/2:.6g} {(by[1]-by[0])/2:.6g} {(bz[1]-bz[0])/2:.6g}"
                {quiet} rgba=".16 .18 .21 1"/>
          {launcher}
        </body>
      </body>
    </body>"""
    actuators = ''.join(actuator(code) for code in ('yaw','small','big'))
    return body, actuators


def _projectiles(name, spawn, spec, geo, gimbal=None):
    """Return the projectile of one vehicle.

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
    <body name="{name}_ball0" pos="{world[0]:.9g} {world[1]:.9g} {world[2]:.9g}">
      <freejoint name="{name}_ball0_root"/>
      <geom name="{name}_ball0" type="sphere" size="{geo['radius']:.6g}" mass="{geo['mass']:.6g}"
            condim="6" priority="2" contype="0" conaffinity="0"
            friction="{friction}" solref=".01 .5" rgba=".92 .92 .94 1"/>
    </body>"""
    ]
    return ''.join(bodies)


def assembly(i, spawn, spec, team=0, shooter=None):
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


def build(spawns, spec, shooter=None, gimbal=None):
    if shooter is None and SHOOTER_INSTALLED:
        shooter = shooter_definition()
    if gimbal is None and shooter and GIMBAL_INSTALLED:
        gimbal = gimbal_definition()
    teams = [int(i >= len(spawns)//2) for i in range(len(spawns))]
    bodies,motors,contact = zip(*(assembly(i,s,spec,teams[i],shooter) for i,s in enumerate(spawns)))
    bodies,motors,contact = list(bodies),list(motors),list(contact)
    if shooter:
        geo = launcher_geometry(shooter, _front(spec))
        launchers = []
        for i,spawn in enumerate(spawns):
            name = f'cart_{i}'
            if gimbal:
                mount = gimbal['kinematics']['launcher_mount']['pos_m']
                body,actuators,exclude = _launcher(name,shooter,geo,mount)
                turret,turret_actuators = _gimbal(name,gimbal,body)
                # The turret is emitted inside the vehicle body, and the
                # launcher rides on the head.
                bodies[i] = bodies[i][:-len('</body>')] + turret + '</body>'
                launchers.append(actuators+turret_actuators)
                # The launcher frame now moves over the chassis it used to be
                # welded to, so that pair must not collide.
                contact[i] += exclude + f'<exclude body1="{name}" body2="{name}_launcher"/>'
            else:
                body,actuators,exclude = _launcher(name,shooter,geo)
                # The launcher is welded to the chassis, so it is emitted inside
                # the vehicle body rather than as a sibling.
                bodies[i] = bodies[i][:-len('</body>')] + body + '</body>'
                launchers.append(actuators)
                contact[i] += exclude
            bodies.append(_projectiles(name,spawn,shooter,geo,gimbal))
        # The drive actuators follow the wheel actuators so the wheel order
        # of the sample car stays the same.
        motors = motors + launchers
    return ''.join(bodies), '<contact>'+''.join(contact)+'</contact><actuator>'+''.join(motors)+'</actuator>'


class CrossCart:
    def __init__(self, model, i, spec, shooter=None, gimbal=None):
        from .cross_native import new_controller
        from .cross_shooter import build_controller
        self.controller = new_controller()
        self.dt = float(model.opt.timestep)
        self.spec = spec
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
        self.shooter = None
        self.shooter_actuators = {}
        self.shooter_spec = shooter
        self.geometry = launcher_geometry(shooter, _front(spec)) if shooter else None
        self.projectile_bodies = []
        self.projectile_dofs = []
        self.projectile_qpos = []
        self.link_qpos = []
        self.link_dof = []
        self.ball_prev = []
        self.stage = MAGAZINE
        self.supply_phase = 0.
        self.launch_speed = 0.
        self.loaded = True
        self.index = i
        self.referee = None
        self.pending_shot = False
        self.chain_phase = 0.
        self.projectile_type = self.geometry['type'] if self.geometry else 'small'
        self.gimbal_spec = gimbal
        self.gimbal = None
        self.gimbal_actuators = {}
        self.gimbal_axes = {}
        self.gimbal_rates = (0., 0.)
        self.launcher_body_id = self.body_id
        if gimbal:
            self.gimbal = cross_gimbal.build_controller(gimbal)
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
        if shooter:
            # The launcher frame carries the magazine, the nip and the muzzle,
            # so the projectile is placed in that frame and not in the chassis.
            self.launcher_body_id = int(model.body(f'{name}_launcher').id)
            self.shooter = build_controller(shooter)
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
            self.ball_prev = [np.zeros(3) for _ in self.projectile_bodies]
            self.reset()

    def reset(self):
        """Park the projectile in the magazine and clear the control state."""
        self.stage = MAGAZINE
        self.supply_phase = -self.geometry['run'] if self.geometry else 0.
        self.launch_speed = 0.
        self.loaded = True
        if self.gimbal is not None:
            self.gimbal.reset()

    def drive(self, data, forward, left, turn, boost, brake, feed=False, fire=False,
              yaw=0., pitch=0., posture=None):
        if data.time<=self.time:
            self.controller.reset()
            self.angles.fill(0.)
            if self.shooter is not None:
                self.shooter.reset()
            if self.gimbal is not None:
                self.gimbal.reset()
        self.time = data.time
        rates = data.actuator_velocity[self.motors]
        self.angles += self.dt*rates
        self.command = self.controller.step(self.dt,forward,left,turn,boost,brake,rates)
        data.ctrl[self.motors] = self.command.torques
        if self.gimbal is not None:
            self._aim(data, yaw, pitch, posture)
        if self.shooter is not None:
            # The firmware only feeds while the head is extended and healthy.
            allowed = self.gimbal is None or self.gimbal.shooter_allowed()
            self._shoot(data, feed and allowed, fire and allowed)

    def _aim(self, data, yaw, pitch, posture):
        """Feed the gimbal controller and convert its torque commands.

        The room input is a rate command in [-1, 1]. The firmware manual path
        integrates mouse counts, so a rate is the same command expressed per
        tick. A positive yaw turns the turret counter-clockwise and a positive
        pitch raises the muzzle.
        """
        now_ms = int(round(data.time*1000))
        goal = {'extend': cross_gimbal.GOAL_EXTENDED,
                'extended': cross_gimbal.GOAL_EXTENDED,
                'retract': cross_gimbal.GOAL_RETRACTED,
                'retracted': cross_gimbal.GOAL_RETRACTED}.get(posture, cross_gimbal.KEEP)
        intent = cross_gimbal.Intent(
            yaw_delta=float(yaw)*self.gimbal_rates[0]*self.dt,
            pitch_delta=float(pitch)*self.gimbal_rates[1]*self.dt,
            posture=goal)
        for code,(actuator,dof,qpos_adr) in self.gimbal_actuators.items():
            axis = self.gimbal_axes[code]
            sign, reduction = axis['direction'], axis['reduction']
            position = axis['origin'] + sign*data.qpos[qpos_adr]*reduction
            velocity = sign*data.qvel[dof]*reduction
            # The motor coordinate runs opposite to the joint on this axis,
            # so the sign belongs to the torque conversion as well.
            effort = data.actuator_force[actuator]/(sign*reduction)
            self.gimbal.update_feedback(code, position, velocity, effort, now_ms)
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
        self._drag(data)

    def _drag(self, data):
        """Air resistance on the projectile."""
        projectile = self.shooter_spec['projectile']
        linear = float(projectile.get('drag_linear', 0.))
        quadratic = float(projectile.get('drag_quadratic', 0.))
        mass = self.geometry['mass']
        for dof in self.projectile_dofs:
            velocity = data.qvel[dof:dof+3]
            speed = float(np.sqrt(velocity @ velocity))
            # The applied force survives the step, so it is written and not
            # accumulated.
            data.qfrc_applied[dof:dof+3] = -(linear+quadratic*speed)*velocity*mass

    # -- the launcher ------------------------------------------------------
    def _drive_chain(self, data):
        """Move the chain links with the drive sprocket.

        The chain passes one projectile at a time, so its length is the
        distance between two projectiles on the feeder.
        """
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
        return speed, phase

    def _place(self, data, base, origin, qpos, local_x, speed=0.):
        """Put the projectile at a station of the launcher."""
        dof = self.projectile_dofs[0]
        slot = np.array([local_x, 0., self.geometry['ball_z']])
        data.qpos[qpos:qpos+3] = origin + base @ slot
        data.qpos[qpos+3:qpos+7] = data.xquat[self.launcher_body_id]
        data.qvel[dof:dof+6] = 0.
        if speed:
            data.qvel[dof:dof+3] = base[:,0]*speed

    def _may_fire(self):
        """The referee may lock the launcher of this vehicle."""
        if self.referee is None:
            return True
        if self.referee.hp.get(self.index, 0.) <= 0.:
            return False
        return self.referee.can_fire(self.index)

    def _estimated_speed(self, wheel_rpm):
        """Estimated muzzle speed of the friction wheels.

        The contact between a 17 mm projectile and a wheel that turns at
        7500 rpm cannot be resolved on a 2 ms step, so the projectile leaves
        with the surface speed of the wheel, capped by the official muzzle
        speed limit of the projectile.
        """
        geo = self.geometry
        speed = abs(wheel_rpm)*2*pi/60*geo['wheel_radius']
        return min(speed, geo['speed_limit'])

    def prepare(self, data, forward=0., left=0., turn=0., boost=False,
                 brake=False, feed=False, fire=False, yaw=0., pitch=0., posture=None):
        """Run the magazine, the chain and the nip of one launcher.

        The feeder decides when a projectile is pushed forward and the
        friction wheels decide when it leaves. Everything after the muzzle
        is a dynamic solve.
        """
        geo = self.geometry
        if geo is None or not self.projectile_bodies:
            return
        # The launcher rides on the head, so its own frame carries the
        # magazine, the nip and the muzzle.
        base = data.xmat[self.launcher_body_id].reshape(3,3)
        origin = data.xpos[self.launcher_body_id]
        speed, phase = self._drive_chain(data)
        qpos = self.projectile_qpos[0]
        state = self.shooter.state()
        feed_command = float(state['feed_target_rpm'])
        feed_rpm = float(state['feed_rpm'])
        wheel_command = max(abs(float(state['friction1_target_rpm'])),
                            abs(float(state['friction2_target_rpm'])))
        wheel_actual = max(abs(float(state['friction1_rpm'])),
                           abs(float(state['friction2_rpm'])))
        if self.stage == MAGAZINE:
            if (feed_command > 0. and feed_rpm >= geo['feed_release_rpm']
                    and phase - self.supply_phase >= geo['run']):
                # The turntable pushes one projectile up to the nip.
                self._place(data, base, origin, qpos, geo['nip_x'])
                self.supply_phase = phase
                self.stage = NIP
            else:
                self._place(data, base, origin, qpos, geo['magazine_x'])
        elif self.stage == NIP:
            if (wheel_command >= geo['fire_speed_rpm']
                    and wheel_actual >= geo['fire_speed_rpm'] and self._may_fire()):
                self.launch_speed = self._estimated_speed(wheel_command)
                self._place(data, base, origin, qpos, geo['muzzle_x'], self.launch_speed)
                self.stage = FLIGHT
                self.pending_shot = True
            else:
                self._place(data, base, origin, qpos, geo['nip_x'])
        else:
            local = (data.qpos[qpos:qpos+3]-origin) @ base
            # The spent projectile is recycled once it reached the floor or
            # left the training room.
            floor = data.xpos[self.body_id][2]-.17
            if (local[0] > geo['muzzle_x']+geo['reload_distance']
                    or data.qpos[qpos+2] < floor+.02):
                # The spent projectile is recycled into the magazine.
                self._place(data, base, origin, qpos, geo['magazine_x'])
                self.stage = MAGAZINE
        self.ball_prev[0] = data.qpos[qpos:qpos+3].copy()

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
                stage=self.stage,
                launch_speed=round(self.launch_speed,4),
                chain_phase=round(float(self.chain_phase % self.geometry['run']),6),
                chain_speed=round(float(data.qvel[self.sprocket_dof])*self.geometry['sprocket_radius'],5),
                feed_rpm=round(float(shooter['feed_rpm']),1),
                friction_rpm=round(float(shooter['friction1_rpm']),1))
        if self.gimbal is not None:
            state['gimbal'] = self.gimbal.state()
        return state

    def projectiles(self, data):
        """World positions of the launcher projectiles."""
        if not self.projectile_qpos:
            return []
        return np.array([data.qpos[a:a+3] for a in self.projectile_qpos]).round(5).tolist()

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
            plates.append(dict(index=index, center=face, normal=base @ normal,
                               tangent=base @ tangent, up=base[:,2], face=face,
                               half=(float(size[others[0]]), float(size[others[1]]))))
        return plates

    def info(self,spec):
        info = dict(spec['chassis'],revision=SOURCE_REVISION,
                    controller='C++' if self.controller.native else 'Python',
                    order=WHEELS)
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
