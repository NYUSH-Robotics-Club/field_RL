"""Heavy AP214 arm. Vehicle FLU, metres and right-handed radians.

J0 is the separate turntable. The seven arm drives J1..J7 precede the
turntable index in commands and telemetry. The wrist linkage has two
dependent angles, never extra operator axes.
"""
from functools import lru_cache
from math import acos, asin, atan2, cos, dist, hypot, isfinite, pi, remainder, sin, sqrt, tau

import numpy as np

JOINTS = ('arm_shoulder', 'arm_elbow', 'arm_upper_roll', 'arm_swivel',
          'arm_forearm_roll', 'arm_wrist', 'arm_tool_yaw')
NODES = ('ArmLower', 'ArmUpper', 'UpperRoll', 'Forearm', 'ForearmRoll', 'WristCrank', 'Gripper')
STAGE_XY = (-.130, -.490)
SERVICE = -.55
SHOULDER = np.array([-.190, -.137, .10013981443])
TCP = np.array([-.0004, 0., -.105288283])
EXPORTED = (-.247012699092, .365760288283, 0., 1.685063899092, -1.451264848692,
            pi/2, 2.82542192628, -.05683392944)
# J4 & J5 shaft centrelines miss by 0.4 mm in this export.
PIVOTS = np.array([[0, 0, .086], [.190, .02215, 0], [.04475, 0, 0], [.141, 0, 0],
                   [.100, 0, .0004], [.060, 0, 0], [0, 0, 0]])
X, Y, Z = np.eye(3)
AXES = np.array([-Y, -Y, X, Z, X, Z, Z])
LIMITS = ((-.4, 2.85), (-2.48, 1.), (-2., 4.4), (-2.4, 2.4), (-3.4, 3.2),
          (.35, 2.85), (-3.1, 3.1), (-2.9, 2.9))
# Keep the elbow on the chassis side of the chamfer. A low TCP with
# the forearm pointing forward puts J4 *inside* the corner prism.
PARK = [.205, -.365, .180]
PARK_DIRECTION = (-.53, -.25, 0.)
VIA = (.175, -.19, .403)
LIFT = .307
GROUND, CRANK, LINK = .065, .032, hypot(.069, .0035)
PIN = complex(.00524919, .03622809)


def linkage(g):
    """Close p228–p50 on the exported assembly branch, relative to p282."""
    delta = CRANK*complex(cos(g), sin(g))-GROUND
    angle = acos((abs(delta)**2+abs(PIN)**2-LINK**2)/(2*abs(delta)*abs(PIN)))
    r = atan2(delta.imag, delta.real)-angle-atan2(PIN.imag, PIN.real)
    rod = PIN*complex(cos(r), sin(r))-delta
    return r, atan2(rod.imag, rod.real)-g


def crank(r):
    end = GROUND+PIN*complex(cos(r), sin(r))
    return atan2(end.imag, end.real)+acos((abs(end)**2+CRANK**2-LINK**2)/(2*abs(end)*CRANK))


def rx(a):
    return np.array([[1., 0., 0.], [0., cos(a), -sin(a)], [0., sin(a), cos(a)]])


def ry(a):
    return np.array([[cos(a), 0., sin(a)], [0., 1., 0.], [-sin(a), 0., cos(a)]])


def rz(a):
    return np.array([[cos(a), -sin(a), 0.], [sin(a), cos(a), 0.], [0., 0., 1.]])


KEY = rz(SERVICE)
SERVICE_QUAT = np.array([cos(SERVICE/2), 0., 0., sin(SERVICE/2)])
FLANGE = rx(-pi/2)


def index(point):
    x, y, z = point
    return [cos(SERVICE)*x-sin(SERVICE)*y, sin(SERVICE)*x+cos(SERVICE)*y, z]


def offset(arm):
    return index(arm['grip_offset_m'])


def frames(q):
    b, c, d, e, f, g, h, a = q[:8]
    r, coupling = linkage(g)
    pos, rot = SHOULDER, rz(a)
    out = dict(ArmBase=(SHOULDER-.086*Z, rot))
    for i, turn in enumerate((ry(-b), ry(-c), rx(d), rz(e), rx(f))):
        if i:
            pos = pos+rot@PIVOTS[i]
        rot = rot@turn
        out[NODES[i]] = pos, rot
    pin = pos+.060*rot[:, 0]
    drive = rot@rz(g)
    out['WristCrank'] = pin, drive
    out['WristCoupler'] = pin+CRANK*drive[:, 0], drive@rz(coupling)
    wrist = pin+GROUND*rot[:, 0]
    rocker = rot@rz(r)
    out['ArmWrist'] = wrist, rocker
    out['Gripper'] = wrist, rocker@FLANGE@rz(h)
    return out


def forward(arm, angles):
    pos, rot = frames(angles)['Gripper']
    return tuple(pos+rot@TCP)


def inverse(grip, azimuth, elevation, goal):
    """Exact redundant IK. Choose forearm direction, then solve the two
    intersecting triangles and decompose the remaining spherical wrist.
    Stay on the elbow-up and negative J4 branches through both transfers.
    """
    length = hypot(.225, .0004)
    vector = length*np.array([cos(azimuth)*cos(elevation), sin(azimuth)*cos(elevation), sin(elevation)])
    x, y, z = grip-SHOULDER-goal@TCP-vector
    h = sqrt(x*x+y*y-.02215**2)
    a = atan2(y, x)-atan2(.02215, h)
    c = -acos((h*h+z*z-.190**2-.18575**2)/(2*.190*.18575))
    b = atan2(z, h)-atan2(.18575*sin(c), .190+.18575*cos(c))
    rot = rz(a)@ry(-b-c)
    x, y, z = rot.T@vector
    e = -acos(x/.225)
    d = remainder(atan2(z, y)-atan2(.0004, .225*sin(e)), tau)
    if d < -1.7:
        d += tau
    rot = rot@rx(d)@rz(e)
    x, y, z = rot.T@goal[:, 2]
    f, r = atan2(z, y), -asin(x)
    flange = (rot@rx(f)@rz(r)@FLANGE).T@goal
    q = (b, c, d, e, f, crank(r), atan2(flange[1, 0], flange[0, 0]), a)
    if not all(lo <= v <= hi for v, (lo, hi) in zip(q, LIMITS)) or abs(linkage(q[5])[0]-r) > 1e-8:
        raise ValueError('关节超出安全范围')
    return q


@lru_cache(maxsize=64)
def guides(stage):
    stow = tuple(np.add(stage, index([.014, 0, .127])))
    top = (*stow[:2], LIFT+.127)
    park = PARK, PARK_DIRECTION
    via = index(VIA), (-.64, .173, -.43)
    above = top, (-1.55, .47, -.45)
    front = index([.190, -.105, .355]), (-.05, .065, -.12)
    over = index([.162, -.001, .34513981443]), (.52, .066, 0.)
    dock = index([.014, -.001, .34513981443]), (.98, .05, 0.)
    low = (stow, (-.33, -.26, -.45) if stow[2] < .2 else (-1.55, .47, -.45))
    return [(a,b) for route in ((park, via, above, low), (park, front, over, dock), (via, front))
            for a,b in zip(route, route[1:])]


def guide(arm, grip):
    """Interpolate redundant direction and pad roll on the service corridors."""
    # Both rising segments cross the small jog box. Use one common
    # direction there to avoid switching IK branches at their bisector.
    if dist(grip, PARK) < .015 or (grip[2] <= .186 and grip[1] <= -.36 and grip[0] >= .165):
        return PARK_DIRECTION
    best = float('inf')
    for i, ((p, a), (q, b)) in enumerate(guides(tuple(arm['stow_m']))):
        x, y, z = q[0]-p[0], q[1]-p[1], q[2]-p[2]
        u, v, w = grip[0]-p[0], grip[1]-p[1], grip[2]-p[2]
        t = _clip((u*x+v*y+w*z)/max(1e-16, x*x+y*y+z*z), 0., 1.)
        error = (u-t*x)**2+(v-t*y)**2+(w-t*z)**2
        if error < best:
            best = error
            if i in (0, 3):
                u = _clip((grip[2]-.19)/.05, 0., 1.)
                t *= u*u*(3-2*u)
            if i == 2 and q[2] < .2:
                # At floor pickup fold outside the inner shaft before descending.
                t = 1-(1-t)**2
            az, el, roll = (l+t*(h-l) for l,h in zip(a,b))
            if i == 1:
                el -= .14*t*(1-t)
            if error < 1e-18:
                break
    return az, el, roll


def solve(arm, grip, wrist_pitch_offset=0., tool_yaw_offset=0., roll_offset=0., *, reference=None):
    az, el, roll = guide(arm, grip if reference is None else reference)
    key = KEY@rx(roll)
    goal = rz(tool_yaw_offset)@ry(-wrist_pitch_offset)@rx(roll_offset)@key
    return inverse(grip, az, el, goal)


# 500 Hz. Both automatic and manual operation use the same connected corridors.
PICK, ABOVE, OVER, LATCH, DURATION = 5200, 6850, 9300, 9850, 12500


def routes(arm):
    stow = [v+d for v, d in zip(arm['stow_m'], offset(arm))]
    slot = [v+d for v, d in zip(arm['dock_m'], arm['grip_offset_m'])]
    dock = index(slot)
    above = [*stow[:2], arm['lift_z_m']+arm['grip_offset_m'][2]]
    via = index(VIA)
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
    keys = [(0, park, 0), (1420, via, 0), (2340, above, 0), (5000, stow, 0),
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
        u = 1-(1-u)**2.3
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
            cells[mode].append(dict(kind='box', low=[.165,-.37,.175], high=[.217,-.36,.186]))
        for p, q in zip(path, path[1:]):
            cells[mode].append(dict(kind='segment', start=p, end=q))
    return dict(frame='vehicle_FLU', wrist_shell_m=shell,
                height_m=[min(.175, paths['stow'][-1][2]), paths['carry'][1][2]],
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
                solve(trial, [v+(w-v)*i/20 for v, w in zip(p, q)])
    except ValueError:
        return False
    return True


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
        elif point[2] < .175 and point[1] > -.42:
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
