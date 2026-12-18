"""Chassis-local inverse kinematics shared by the CAD exporter and simulator."""
from math import acos, atan2, cos, hypot, sin

JOINTS = ('arm_base_yaw', 'arm_shoulder', 'arm_elbow', 'arm_wrist', 'arm_tool_yaw')


def solve(arm, grip):
    """Elbow-up branch. Counter-rotate the tool so the payload stays level and keyed."""
    x, y, z = (v - b for v, b in zip(grip, arm['shoulder_m']))
    z += arm['tool_drop_m']
    a, b = arm['lengths_m']
    r = hypot(x, y)
    yaw = atan2(y, x)
    elbow = -acos((r*r + z*z - a*a - b*b) / (2*a*b))
    shoulder = atan2(z, r) - atan2(b*sin(elbow), a + b*cos(elbow))
    return (yaw, shoulder, elbow, -shoulder-elbow, -yaw)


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
