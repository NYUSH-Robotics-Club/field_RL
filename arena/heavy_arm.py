"""Chassis-local inverse kinematics shared by the CAD exporter and simulator."""
from math import acos, atan2, cos, dist, hypot, isfinite, sin, sqrt

JOINTS = ('arm_base_yaw', 'arm_shoulder', 'arm_level', 'arm_swivel', 'arm_elbow', 'arm_wrist', 'arm_tool_yaw')


STAGE_XY = (-.130, -.490)


SERVICE = -.55  # yaw of fixed receiver during straight-in insertion


def index(point):
    x, y, z = point
    return [cos(SERVICE)*x-sin(SERVICE)*y, sin(SERVICE)*x+cos(SERVICE)*y, z]


def offset(arm):
    return index(arm['grip_offset_m'])


def solve(arm, grip, wrist_pitch_offset=0.0, tool_yaw_offset=0.0):
    """Elbow-up IK. Index about J6 at the keyed reference grip position.

    Pitch sweeps the jaws about the flange. Keep the upstream links on the
    clearance-checked curve and report the displaced TCP through forward().
    """
    if not isfinite(wrist_pitch_offset) or not isfinite(tool_yaw_offset):
        raise ValueError('无效腕部角度')
    x, y, z = (v - b for v, b in zip(grip, arm['shoulder_m']))
    y -= arm['tool_reach_m']
    z += arm['tool_drop_m']
    a, b = arm['lengths_m']
    r = hypot(x, y)
    yaw = atan2(y, x)
    cosine = (r*r + z*z - a*a - b*b) / (2*a*b)
    if not -1 < cosine < 1 or r < 1e-9:
        raise ValueError('不可达或奇异位姿')
    # Swing J3/J4 outboard of the magazine during horizontal insertion.
    # Solve the cosine law in the lower link plane, then aim the upper
    # link at the wrist. The two compensating rotations keep the tool keyed.
    blend = _clip((grip[1]+.420)/.328, 0., 1.)
    yaw = -.79 + 2.12*blend*blend*(3-2*blend)
    # Fold the first link underneath the rear magazine at standby.
    # Use the spare swivel DOF to control shoulder elevation near the deck.
    low = _clip((.345-grip[2])/.225, 0., 1.)*_clip((grip[0]+.02)/.055, 0., 1.)
    if low:
        t = 2.725
        u = ((r*r+z*z+a*a-b*b)/(2*a)-z*sin(t))/cos(t)
        yaw += low*low*(3-2*low)*(atan2(y,x)+acos(_clip(u/r,-1.,1.))-yaw)
    u = x*cos(yaw)+y*sin(yaw)
    c = (r*r+z*z+a*a-b*b)/(2*a*hypot(u, z))
    if not -1 < c < 1 or not -2.7 <= -acos(cosine) <= -.1:
        raise ValueError('肘部超出安全范围')
    shoulder = atan2(z, u)+acos(c)
    dx, dy = x-a*cos(shoulder)*cos(yaw), y-a*cos(shoulder)*sin(yaw)
    heading = atan2(dy, dx)
    angle = atan2(z-a*sin(shoulder), hypot(dx, dy))
    wrist, tool = -angle, SERVICE-heading-arm['tool_index_rad']
    if wrist_pitch_offset:
        wrist = _clip(wrist+wrist_pitch_offset, *arm['joints'][5]['range_rad'])
    if tool_yaw_offset:
        tool = _clip(tool+tool_yaw_offset, *arm['joints'][6]['range_rad'])
    q = (yaw, shoulder, -shoulder, heading-yaw, angle, wrist, tool)
    if any(not j['range_rad'][0] <= value <= j['range_rad'][1] for j, value in zip(arm['joints'], q)):
        raise ValueError('关节超出硬限位')
    return q


# 500 Hz. Both automatic and manual operation use the same connected corridors.
PICK, ABOVE, OVER, LATCH, DURATION = 5200, 6850, 9300, 9850, 12500


def routes(arm):
    stow = [v+d for v, d in zip(arm['stow_m'], offset(arm))]
    slot = [v+d for v, d in zip(arm['dock_m'], arm['grip_offset_m'])]
    dock = index(slot)
    above = [*stow[:2], arm['lift_z_m']+arm['grip_offset_m'][2]]
    via = index([.175, -.19, .396])
    front = index([.190, -.105, .355])
    over = index([.162, slot[1], slot[2]])
    park = arm['park_grip_m']
    return dict(stow=[park, via, above, stow], carry=[stow, above, via, front, over, dock],
                dock=[park, front, over, dock])


def transfer(arm, elapsed):
    """Trapezoidal Cartesian moves with an 80 ms acceleration ramp."""
    paths = routes(arm)
    park, via, above, stow = paths['stow']
    _, _, _, front, over, dock = paths['carry']
    keys = [(0, park, 0), (1230, via, 0), (2260, above, 0), (5000, stow, 0),
            (PICK, stow, 1), (ABOVE, above, 1), (8100, via, 1), (8700, front, 1),
            (OVER, over, 1), (LATCH, dock, 1), (LATCH+180, dock, 0),
            (LATCH+760, over, 0), (LATCH+1390, front, 0), (DURATION, park, 0)]
    tick = elapsed*500
    for (t0, p, a), (t1, q, b) in zip(keys, keys[1:]):
        if tick <= t1:
            break
    t = max(0., min(t1-t0, tick-t0))
    n = t1-t0
    u = (t*t/80 if t < 40 else n-40-(n-t)**2/80 if n-t < 40 else t-20)/(n-40)
    if t0 == PICK and stow[2] < .3:
        # Leave room for suspension compression in the floor pickup speed budget.
        u = u*(.51+u*(.98-.49*u))
    grip = tuple(x+(y-x)*u for x, y in zip(p, q))
    head = (arm['stow_m'] if tick <= PICK else index(arm['dock_m']) if tick >= LATCH else
            tuple(v-d for v, d in zip(grip, offset(arm))))
    return solve(arm, grip), head, a+(b-a)*u


def workspace(arm):
    for joint in arm['joints']:
        joint['min_rad'], joint['max_rad'] = joint['range_rad']
        joint.update(max_velocity_rad_s=3., max_acceleration_rad_s2=90.)
    a, b = arm['lengths_m']
    shell = [sqrt(a*a+b*b+2*a*b*cos(e)) for e in (-2.7, -.1)]
    paths = routes(arm)
    cells = {}
    for mode, path in paths.items():
        cells[mode] = []
        if mode != 'carry':
            cells[mode].append(dict(kind='box', low=[.106,-.279,.070], high=[.125,-.273,.077]))
        for p, q in zip(path, path[1:]):
            cells[mode].append(dict(kind='segment', start=p, end=q))
    return dict(frame='vehicle_FLU', wrist_shell_m=shell,
                height_m=[min(.033, paths['stow'][-1][2]), paths['carry'][1][2]],
                ground_clearance_margin_m=.030, capture_m=.006, tcp_speed_m_s=.40,
                smoothing_s=.060, cells=cells, paths=paths,
                wrist_camera=dict(position_m=[-.036, .009, -.081], vertical_fov_deg=78))


def reachable(arm, point):
    """Test both the pick and the crossing above it, including hard stops."""
    if dist(point, [*STAGE_XY, arm['stage_height_m']]) > .036:
        return False
    trial = dict(arm, stow_m=point)
    path = routes(trial)['stow'] + routes(trial)['carry']
    try:
        for p, q in zip(path, path[1:]):
            for i in range(21):
                solve(arm, [v+(w-v)*i/20 for v, w in zip(p, q)])
    except ValueError:
        return False
    return True


def forward(arm, angles):
    yaw, shoulder, _, swivel, elbow, *_ = angles
    x, y, z = arm['shoulder_m']
    a, b = arm['lengths_m']
    pitch = elbow+angles[5] if len(angles) > 5 else 0.
    drop = arm['tool_drop_m']
    if pitch:
        # Heavy has coaxial J6/J7 and a purely vertical tool offset.
        x += drop*sin(pitch)*cos(yaw+swivel)
        y += drop*sin(pitch)*sin(yaw+swivel)
        drop *= cos(pitch)
    return (x+a*cos(shoulder)*cos(yaw)+b*cos(elbow)*cos(yaw+swivel),
            y+a*cos(shoulder)*sin(yaw)+b*cos(elbow)*sin(yaw+swivel)+arm['tool_reach_m'],
            z+a*sin(shoulder)+b*sin(elbow)-drop)


def _clip(x, lo, hi):
    return min(hi, max(lo, x))


def project_cell(cell, p):
    if cell['kind'] == 'segment':
        a, b = cell['start'], cell['end']
        d = [y-x for x, y in zip(a, b)]
        t = _clip(sum((v-x)*k for v, x, k in zip(p, a, d))/sum(k*k for k in d), 0., 1.)
        return tuple(x+t*k for x, k in zip(a, d))
    return tuple(_clip(t, l, h) for t, l, h in zip(p, cell['low'], cell['high']))


def project(arm, mode, point):
    """Nearest point in a union of closed convex cells. Never solve IK off-volume."""
    if len(point) != 3 or not all(isfinite(v) for v in point):
        raise ValueError('无效末端位置')
    spec = arm['workspace']
    candidates = [project_cell(cell, point) for cell in spec['cells'][mode]]
    target = min(candidates, key=lambda q: dist(q, point))
    reason = None
    if dist(target, point) > 1e-10:
        if point[2] <= spec['height_m'][0]-.13:
            reason = 'floor'
        elif point[2] < .033 and point[1] > -.42:
            reason = 'chassis'
        elif mode == 'carry':
            reason = 'transfer_clearance'
        elif point[1] > spec['cells'][mode][0]['high'][1] and point[2] < spec['height_m'][1]:
            reason = mode+'_approach'
        else:
            reason = 'reach'
    return target, reason


def waypoint(arm, mode, start, end):
    """Straight within a cell. Stop at a common point before changing cells."""
    cells = arm['workspace']['cells'][mode]

    def contains(p):
        return [i for i, cell in enumerate(cells) if dist(p, project_cell(cell, p)) < 1e-9]

    here, there = contains(start), contains(end)
    if set(here).intersection(there):
        return end
    if not here or not there:
        raise ValueError('末端不在安全路径内')
    edge = max(here) if max(here) < min(there) else min(here)-1
    return cells[edge+1]['start']
