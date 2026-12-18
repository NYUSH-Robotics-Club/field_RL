"""Chassis-local inverse kinematics shared by the CAD exporter and simulator."""
from math import acos, atan2, cos, dist, hypot, isfinite, sin, sqrt

JOINTS = ('arm_base_yaw', 'arm_shoulder', 'arm_elbow', 'arm_wrist', 'arm_tool_yaw')


def solve(arm, grip):
    """Elbow-up branch. Counter-rotate the tool so the payload stays level and keyed."""
    x, y, z = (v - b for v, b in zip(grip, arm['shoulder_m']))
    z += arm['tool_drop_m']
    a, b = arm['lengths_m']
    r = hypot(x, y)
    yaw = atan2(y, x)
    cosine = (r*r + z*z - a*a - b*b) / (2*a*b)
    if not -1 < cosine < 1 or r < 1e-9:
        raise ValueError('不可达或奇异位姿')
    elbow = -acos(cosine)
    shoulder = atan2(z, r) - atan2(b*sin(elbow), a + b*cos(elbow))
    q = (yaw, shoulder, elbow, -shoulder-elbow, -yaw)
    if any(not j['range_rad'][0] <= value <= j['range_rad'][1] for j, value in zip(arm['joints'], q)):
        raise ValueError('关节超出硬限位')
    return q


def transfer(arm, elapsed):
    """One reversible clock. Endpoints of each segment have zero velocity/acceleration."""
    stow, dock = arm['stow_m'], arm['dock_m']
    offset = arm['grip_offset_m']
    high = arm['lift_z_m']
    park = tuple(v-d for v, d in zip(arm['park_grip_m'], offset))
    above = (*stow[:2], high)
    over = (*dock[:2], high)
    # Approach from the outboard side before lowering into either seat.
    keys = [(0., park, 0.), (1.3, above, 0.), (2., stow, 0.), (2.3, stow, 1.),
            (3.2, above, 1.), (4.5, over, 1.), (5.5, dock, 1.), (5.8, dock, 0.),
            (6.6, over, 0.), (7.8, park, 0.)]
    for (t0, p, a), (t1, q, b) in zip(keys, keys[1:]):
        if elapsed <= t1:
            break
    u = min(1., max(0., (elapsed-t0)/(t1-t0)))
    u = u**3*(10 + u*(6*u-15))
    point = tuple(x+(y-x)*u for x, y in zip(p, q))
    grip = tuple(x+y for x, y in zip(point, offset))
    head = stow if elapsed <= 2.3 else dock if elapsed >= 5.5 else point
    return solve(arm, grip), head, a+(b-a)*u


def workspace(arm):
    """Export the operating volume as convex cells in tool-centre FLU metres.

    A ramp is the prism above the straight park-to-overhead line in YZ.
    Its vertical end face meets the tip of the corresponding approach path.
    A carried head can cross between cones only in the high transfer box.
    """
    for joint in arm['joints']:
        joint['min_rad'], joint['max_rad'] = joint['range_rad']
        joint.update(max_velocity_rad_s=3., max_acceleration_rad_s2=90.)
    a, b = arm['lengths_m']
    shell = [sqrt(a*a+b*b+2*a*b*cos(e)) for e in arm['joints'][2]['range_rad']]
    high = arm['lift_z_m'] + arm['grip_offset_m'][2]
    cells = {}
    for seat, low in [('stow', [.080, -.440, .158]), ('dock', [.120, -.440, .158])]:
        tip = [v+d for v, d in zip(arm[seat+'_m'], arm['grip_offset_m'])]
        cells[seat] = [
            dict(kind='box', low=low, high=[.205, -.270 if seat=='stow' else -.310, .450]),
            dict(kind='ramp', low=arm['park_grip_m'], high=[.125, tip[1], .460], lip_z=high),
            dict(kind='cone', apex=tip, height=high-tip[2], slope=.04)]
    cells['carry'] = [cells['stow'][2],
                      dict(kind='box', low=[.095, -.213, high], high=[.115, -.031, .460]),
                      cells['dock'][2]]
    x, y, _ = arm['shoulder_m']
    # Negative-Y service side. Bound the complete swept jaw and gripper
    # (including the 13 mm slides) above all low chassis obstacles. The
    # taller light and cradle are on +Y, outside this tool footprint.
    keep_out = dict(tool_below_tcp_m=.023, tool_half_xy_m=[.052, .033],
                    deck_top_m=.121, armor_top_m=.111, wheel_carrier_top_m=.095,
                    light_min_y_m=.167, seat_radius_m=.079,
                    loaded_crossing_min_z_m=high)
    return dict(frame='vehicle_FLU', radial_origin_xy_m=[x, y], wrist_shell_m=shell,
                radial_m=[.082-x, hypot(.205-x, -.440-y)], height_m=[.158, .460],
                azimuth_rad=[atan2(-.440-y, .080-x), atan2(cells['stow'][2]['apex'][1]-y, .082-x)],
                ground_clearance_margin_m=.030, capture_m=.006, tcp_speed_m_s=.18,
                smoothing_s=.080, keep_out=keep_out, cells=cells)


def forward(arm, angles):
    yaw, shoulder, elbow, *_ = angles
    x, y, z = arm['shoulder_m']
    a, b = arm['lengths_m']
    r = a*cos(shoulder)+b*cos(shoulder+elbow)
    return (x+r*cos(yaw), y+r*sin(yaw), z+a*sin(shoulder)+b*sin(shoulder+elbow)-arm['tool_drop_m'])


def _clip(x, lo, hi):
    return min(hi, max(lo, x))


def project_cell(cell, p):
    """Euclidean projection. Resolve a cone in its axial plane, a prism in YZ."""
    x, y, z = p
    if cell['kind'] == 'cone':
        a, b, c = cell['apex']
        r = hypot(x-a, y-b)
        k = cell['slope']
        h = _clip(max(z-c, (z-c+k*r)/(1+k*k)), 0., cell['height'])
        scale = min(1., k*h/r) if r else 0.
        return a+(x-a)*scale, b+(y-b)*scale, c+h
    lo, hi = cell['low'], cell['high']
    u, v, w = (_clip(t, l, h) for t, l, h in zip(p, lo, hi))
    if cell['kind'] == 'ramp':
        dy, dz = hi[1]-lo[1], cell['lip_z']-lo[2]
        if (w-lo[2])*dy < (v-lo[1])*dz:
            f = _clip(((y-lo[1])*dy+(z-lo[2])*dz)/(dy*dy+dz*dz), 0., 1.)
            v, w = lo[1]+f*dy, lo[2]+f*dz
    return u, v, w


def project(arm, mode, point):
    """Nearest point in a union of closed convex cells. Never solve IK off-volume."""
    if len(point) != 3 or not all(isfinite(v) for v in point):
        raise ValueError('无效末端位置')
    spec = arm['workspace']
    candidates = [project_cell(cell, point) for cell in spec['cells'][mode]]
    target = min(candidates, key=lambda q: dist(q, point))
    reason = None
    if dist(target, point) > 1e-10:
        if point[2] <= spec['ground_clearance_margin_m']:
            reason = 'floor'
        elif point[2] < spec['height_m'][0]:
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
    forward_path = max(here) < min(there)
    edge = max(here) if forward_path else min(here)-1
    if mode != 'carry' and edge == 0:
        # Shared by the free box and the approach ramp, including when mounted.
        return (.122, -.319, max(.200, min(.440, end[2])))
    cone = cells[0 if edge == 0 else 2]
    x, y, z = cone['apex']
    return x, y, z+cone['height']
