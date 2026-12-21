"""Heavy v3 measured chain. Metres, radians, right-handed vehicle FLU."""
from functools import lru_cache
from math import acos, atan2, cos, dist, isfinite, pi, sin, hypot

import numpy as np

JOINTS = ('arm_base_yaw', 'arm_shoulder', 'arm_elbow', 'arm_j3', 'arm_j4',
          'arm_j5', 'arm_j6', 'arm_j7')
PASSIVE = ('arm_coupler', 'arm_rocker')
NODES = ('ArmBase', 'ArmLower', 'ArmUpper', 'UpperRoll', 'Forearm', 'ForearmRoll',
         'WristCrank', 'Gripper')
STAGE_XY = (-.130, -.490)
SERVICE = -.55
GRASP_PITCH = -10*pi/180
SHOULDER = np.array([-.190, -.137, .10013981443])
TCP = np.array([-.0004, -.004, -.117288283])
GROUND, CRANK, LINK, ROCKER = .070, .033, .069260378283694, .039
EXPORTED = (-.057426296795348, -.096117756357776, .53175571851884, 0., 0.,
            .118582270277596, 1.5063834860942, -2*pi/3)
# Mechanical travel of purchased drives is not in STEP. Planning limits are
# separate from the swept-solid acceptance test.
LIMITS = np.array([(-3.1, 3.1), (-.6, 2.95), (-2.75, 2.6), (-3.14, 3.14),
                   (-2.4, 2.4), (-3.14, 3.14), (.4, 2.85), (-3.1, 3.1)])
X, Y, Z = np.eye(3)
PIVOTS = np.array([[*SHOULDER[:2], .01413981443], [0, 0, .086], [.190, .0203, 0],
                   [.04475, 0, 0], [.101, -.005, -.0011], [.100, 0, 0],
                   [.055, 0, 0], [0, 0, 0]])
AXES = np.array([Z, -Y, -Y, X, Z, X, Z, Y])


def linkage(a):
    """Circle intersection on the exported J6G branch and implicit derivative."""
    x, y = CRANK*cos(a)-GROUND, CRANK*sin(a)
    length = hypot(x, y)
    c = (length**2+ROCKER**2-LINK**2)/(2*ROCKER*length)
    if not LIMITS[6, 0] <= a <= LIMITS[6, 1] or abs(c) >= 1:
        raise ValueError('J6 outside travel')
    d = atan2(y, x)-acos(c)
    b = atan2(ROCKER*sin(d)-y, ROCKER*cos(d)-x)
    if min(abs(sin(b-d)), abs(sin(b-a))) < .08:
        raise ValueError('J6 toggle')
    return b-a, d-pi/2, CRANK*sin(b-a)/(ROCKER*sin(b-d))


def rx(a):
    return np.array([[1., 0., 0.], [0., cos(a), -sin(a)], [0., sin(a), cos(a)]])


def ry(a):
    return np.array([[cos(a), 0., sin(a)], [0., 1., 0.], [-sin(a), 0., cos(a)]])


def rz(a):
    return np.array([[cos(a), -sin(a), 0.], [sin(a), cos(a), 0.], [0., 0., 1.]])


GRASP = rz(SERVICE) @ ry(GRASP_PITCH)


def index(point):
    return (rz(SERVICE) @ point).tolist()


def offset(arm):
    return index(arm['grip_offset_m'])


def chain(q):
    """Return body poses and world screw axes. J6 input drives a remote pivot."""
    a, b, c, d, e, f, g, h = q[:8]
    coupling, rocker, ratio = linkage(g)
    rotations = (rz(a), ry(-b), ry(-c), rx(d), rz(e), rx(f), rz(g), ry(h))
    pos, rot = np.zeros(3), np.eye(3)
    frames, axes, points = {}, [], []
    for i, node in enumerate(NODES):
        if i == 7:
            frames['WristCoupler'] = (pos+rot[:, 0]*CRANK, rot@rz(coupling))
            base, R = frames['ForearmRoll']
            pos, rot = base+R[:, 0]*(.055+GROUND), R@rz(rocker)
            frames['ArmWrist'] = pos, rot
            points[-1], axes[-1] = pos, ratio*axes[-1]
        pos = pos+rot@PIVOTS[i]
        axes.append(rot@AXES[i])
        points.append(pos)
        rot = rot@rotations[i]
        frames[node] = pos, rot
    return frames, np.array(points), np.array(axes)


def poses(arm, q, clamp=0.):
    frames = chain(q)[0]
    p, R = frames['Gripper']
    for jaw, sign in [('JawA', 1), ('JawB', -1)]:
        frames[jaw] = p+R@arm['jaw_pivots_m'][jaw], R@rx(sign*clamp*arm['finger_angle_rad'])
    return frames


def forward(arm, angles):
    p, R = chain(angles)[0]['Gripper']
    return tuple(p+R@arm['tcp_m'])


def inverse(target, seed, rotation=None):
    """Damped least squares with a bounded trust region and geometric Jacobian."""
    goal = GRASP if rotation is None else rotation
    q = np.array(seed[:8], dtype=float)
    for _ in range(200):
        frames, points, axes = chain(q)
        p, R = frames['Gripper']
        tip = p+R@TCP
        M = goal@R.T
        error = np.r_[target-tip, .1*np.array([M[2,1]-M[1,2], M[0,2]-M[2,0], M[1,0]-M[0,1]])]
        if error@error < 1e-22 and M.trace() > 2.99:
            return q
        J = np.column_stack((np.cross(axes, tip-points), .2*axes)).T
        damping = min(.0001, .002*(error@error)**.5)+1e-7
        delta = J.T@np.linalg.solve(J@J.T+damping*np.eye(6), error)
        q = np.clip(q+delta/max(1., abs(delta).max()/.24), *LIMITS.T)
    raise ValueError(f'Unreachable grip {target}, residual {error}, q {q}')


def solve(arm, grip, wrist_pitch_offset=0., tool_yaw_offset=0., *, previous=None):
    if not all(isfinite(v) for v in (*grip, wrist_pitch_offset, tool_yaw_offset)):
        raise ValueError('无效腕部角度')
    seed = previous if previous is not None else reference(arm, grip)
    q = inverse(grip, seed)
    q[6:] = np.clip(q[6:]+[tool_yaw_offset, -wrist_pitch_offset], *LIMITS[6:].T)
    return tuple(q)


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

PICK, ABOVE, OVER, LATCH, DURATION = 5200, 6850, 9300, 9900, 13800
PARK = [.133, -.345, -.052]
PARK_SEED = [-.68,.75,-.47,-1.50,1.44,1.46,1.51,-1.16]


def routes(arm):
    stow = np.add(arm['stow_m'], offset(arm)).tolist()
    dock = index(np.add(arm['dock_m'], arm['grip_offset_m']))
    above = [-.065, -.405, .420]
    via = index([.175, -.19, .396])
    front = index([.190, -.105, .355])
    over = index([.162, -.001, dock[2]])
    # Unloaded pads must clear the bar before crossing transversely.
    near = np.add(stow, index([-.015, .019, .021])).tolist()
    return dict(stow=[PARK, via, above, near, stow], carry=[stow, near, above, via, front, over, dock],
                dock=[PARK, via, front, over, dock])


def workspace(arm):
    paths = routes(arm)
    cells = {}
    for mode, path in paths.items():
        cells[mode] = []
        if mode != 'carry':
            cells[mode].append(dict(kind='box', low=np.subtract(PARK, .004).tolist(),
                                    high=np.add(PARK, .004).tolist()))
        for p, q in zip(path, path[1:]):
            cells[mode].append(dict(kind='segment', start=p, end=q))
    return dict(frame='vehicle_FLU', height_m=[min(PARK[2]-.004, paths['stow'][-1][2]), .420],
                ground_clearance_margin_m=.030, capture_m=.006, tcp_speed_m_s=.40,
                smoothing_s=.060, cells=cells, paths=paths,
                wrist_camera=dict(position_m=[-.044, .005, -.093], vertical_fov_deg=78))


def schedule(arm):
    park, via, above, near, stow = routes(arm)['stow']
    _, _, _, _, front, over, dock = routes(arm)['carry']
    return [(0, park, 0), (1500, via, 0), (2400, above, 0), (4510, near, 0), (5000, stow, 0),
            (PICK, stow, 1), (5600, near, 1), (ABOVE, above, 1), (7800, via, 1), (8600, front, 1),
            (OVER, over, 1), (LATCH, dock, 1), (LATCH+200, dock, 0),
            (10750, over, 0), (11400, front, 0), (12200, via, 0), (DURATION, park, 0)]


@lru_cache(maxsize=24)
def segment(start, end):
    """Project a smooth joint seed onto the keyed Cartesian segment."""
    seeds = [PARK_SEED, [-.7,1.45,-.2,-1.2,.91,1.4,1.4,.38],
             [-1.31,1.27,-.08,-1.26,.62,1.75,2.07,.65],
             [-1.4,1.1,-.1,-1.1,.3,1.8,2.3,.8] if end[2] > .2 else
             [-1.29,1.05,-.88,-1.82,1.14,.96,2.22,-1.25],
             [-.56,1.25,-.77,-1.87,-.15,1.75,1.1,.85],
             [-.37,.95,-.68,-2.35,-1.21,1.67,.56,1.51],
             [-.36,1.14,-.71,-2.46,-1.58,1.34,.5,2.22]]
    anchors = [PARK, index([.175,-.19,.396]), [-.065,-.405,.420], None,
               index([.190,-.105,.355]), index([.162,-.001,.34513981443]),
               index([.014,-.001,.34513981443])]
    def key(p):
        return next((i for i,v in enumerate(anchors) if v and dist(p,v)<1e-6), 3)
    i, j = key(start), key(end)
    a, b = inverse(start, seeds[i]), inverse(end, seeds[j])
    # Predict each knot from its predecessor, correcting null-space drift
    # toward the common end posture so both incident segments meet exactly.
    out = [a]
    for i,p in enumerate(np.linspace(start, end, 65)[1:-1], 1):
        seed = out[-1]+(b-out[-1])/(65-i)
        out.append(inverse(p, seed))
    return np.array([*out,b])


def interpolate(knots, u):
    # Eight-point local Lagrange interpolation. At a weld handoff even
    # small orientation errors appear as torques in the constraint solve.
    v = np.asarray(u)*(len(knots)-1)
    i = np.clip(v.astype(int)-3, 0, len(knots)-8)
    x = (v-i)[..., None]
    result = 0.
    for j in range(8):
        weight = 1.
        for k in range(8):
            if k != j:
                weight = weight*(x-k)/(j-k)
        result = result+weight*knots[i+j]
    return result


def reference(arm, grip):
    paths = routes(arm)
    edges = [(a,b) for mode in ('stow','dock') for a,b in zip(paths[mode], paths[mode][1:])]
    a,b = min(edges, key=lambda e:dist(grip,project_cell(dict(kind='segment',start=e[0],end=e[1]), grip)))
    p = project_cell(dict(kind='segment',start=a,end=b), grip)
    return interpolate(segment(tuple(a),tuple(b)), dist(a,p)/dist(a,b))


@lru_cache(maxsize=12)
def trajectory(keys, offset_m):
    """Compile once per parking position. Dismount reads the same samples backwards."""
    table = np.empty((DURATION+1, 12))
    for (t, a, f), (s, b, g) in zip(keys, keys[1:]):
        u = np.linspace(0, 1, s-t+1)
        u = u**3*(10-15*u+6*u*u)
        rows = table[t:s+1]
        if a == b:
            rows[:, :8] = table[t,:8]
        else:
            reverse = PICK <= t < ABOVE or t == ABOVE or t > LATCH
            knots = segment(b,a) if reverse else segment(a,b)
            rows[:, :8] = interpolate(knots, 1-u if reverse else u)
        rows[:,8:11] = a+u[:,None]*np.subtract(b,a)-offset_m
        rows[:,11] = f+u*(g-f)
    table[:PICK,8:11] = table[PICK,8:11]
    table[LATCH:,8:11] = table[LATCH,8:11]
    return table


def plan(arm):
    keys = tuple((t, tuple(p), f) for t,p,f in schedule(arm))
    return trajectory(keys, tuple(offset(arm)))


def transfer(arm, elapsed):
    table = plan(arm)
    tick = _clip(elapsed*500, 0, DURATION)
    i = int(tick)
    row = table[i] if i == tick else table[i]+(tick-i)*(table[i+1]-table[i])
    return tuple(row[:8]), tuple(row[8:11]), float(row[11])


def reachable(arm, point):
    if dist(point, [*STAGE_XY, arm['stage_height_m']]) > .036:
        return False
    try:
        plan(dict(arm, stow_m=point))
    except ValueError:
        return False
    return True


class ManualArm:
    """Unloaded joint reference. Never advance the module ownership clock."""

    def __init__(self, arm, pose, clamp):
        self.path = plan(arm)
        self.goal = np.array([*pose[:8], clamp])
        self.mode = 'joint'
        self.route = 0.  # positive toward pickup, negative toward dock
        self.elapsed = 0.
        self.auto_mount = False
        self.blocked = False

    def command(self, action, axis, value, pose, clamp):
        if action == 'joint':
            if self.mode != 'joint':
                self.goal[:] = [*pose[:8], clamp]
            self.goal[axis] = value
            self.route = 0.
        self.mode = action
        self.elapsed = 0.
        self.blocked = False

    def reference(self, current, dt):
        if self.mode == 'joint':
            return self.goal
        # Preview only the open-jaw sections of the audited H path. Retrace
        # them before switching presets. No grasp weld or latch is involved.
        end = {'pick': PICK, 'dock': LATCH-DURATION, 'demo': 1500}.get(self.mode, 0)
        park = self.path[0, :8]
        if self.route or np.allclose(current, [*park, 0.], atol=1e-7, rtol=0):
            # Interpolate samples at reduced speed, including on reversal.
            self.route += max(-.7, min(.7, end-self.route))
            if self.route:
                tick = self.route if self.route > 0 else DURATION+self.route
                tick = min(tick, DURATION-1)
                i = int(tick)
                q = self.path[i, :8]+(tick-i)*(self.path[i+1, :8]-self.path[i, :8])
                grip = 0.
                if self.mode == 'demo' and self.route == end:
                    # One full, eased out-and-back stroke per axis at the raised via point.
                    u = self.elapsed/1.4
                    if u >= 8:
                        self.mode = 'exit'
                    else:
                        axis = int(u)
                        q[axis] += (.40,.30,-.38,.52,.46,.55,.58,-.49)[axis]*sin(pi*u)**2
                        grip = sin(pi*u/4)**2
                        self.elapsed += dt
                return np.array([*q, grip])
        return np.array([*(EXPORTED if self.mode == 'exported' else park), 0.])

    def step(self, car):
        dt = car.dt
        current = np.array([*car.pose[:8], car.clamp])
        target = self.reference(current, dt)
        # Limit acceleration on slider reversals as well as velocity. Leave
        # extra speed margin for the J6 passive coupler (up to 1.32:1).
        delta = target-current
        acceleration = 14.
        dv = acceleration*dt
        speed = np.sqrt(2*acceleration*abs(delta)+(dv/2)**2)-dv/2
        previous = np.array([*car.joint_rates[:8], car.joint_rates[-1]/car.arm['finger_angle_rad']])
        velocity = previous+np.clip(np.sign(delta)*speed-previous, -dv, dv)
        velocity = np.clip(velocity, -2.2, 2.2)
        velocity[6] = np.clip(velocity[6], -1.6, 1.6)
        step = velocity*dt
        next_pose = np.where((step*delta >= 0) & (abs(step) >= abs(delta)), target, current+step)
        q = np.clip(next_pose[:8], *LIMITS.T)
        if self.mode == 'joint' and not np.array_equal(q, current[:8]):
            # Reject poses that would use a prescribed link as a jack against
            # the floor. Use the same beam envelopes as the contact solver.
            frames = chain(q)[0]
            floor = car.spec['chassis']['ground_z_m']+.015
            tip, wrist = frames['Gripper']
            self.blocked = bool(tip[2]+wrist[2] @ car.arm['tcp_m'] < floor)
            for box in car.spec['boxes']:
                if box['group'] in frames:
                    p, r = frames[box['group']]
                    if p[2]+r[2] @ box['pos']-abs(r[2]) @ box['size'] < floor:
                        self.blocked = True
            if self.blocked:
                self.goal[:] = current
                return False
        car.set_pose(q, car.head, float(np.clip(next_pose[8], 0., 1.)))
        return self.mode == 'exit' and not self.route and abs(next_pose-target).max() < 1e-10
