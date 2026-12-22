"""Simulation-only relative indexing for the Heavy tool."""
from collections import deque
from copy import copy
from math import asin, atan2, dist, hypot, isfinite, remainder, tau
import time

import numpy as np

from . import heavy_arm as kin

RFU_TO_FLU = np.array([[0., 1., 0.], [-1., 0., 0.], [0., 0., 1.]])
ZERO = (0., 0., 0.)

from .heavy_arm import DURATION, LATCH, PICK, forward, offset, project, project_cell, solve, waypoint

TIMEOUT = .150


def number(x):
    if type(x) not in (int, float) or not isfinite(x):
        raise ValueError('无效数字')
    return x


def vector(p):
    if not isinstance(p, (list, tuple)) or len(p) != 3 or any(abs(number(v)) > 1e100 for v in p):
        raise ValueError('无效位置')
    return tuple(p)


def rotation(rows):
    a, b, c = map(vector, rows)
    cross = (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])
    if abs(sum(x*y for x, y in zip(a, b))) > .02 or dist(c, cross) > .02 or any(abs(sum(v*v for v in row)-1) > .02 for row in (a, b, c)):
        raise ValueError('无效旋转')


def relative_angles(hand, anchor, previous_yaw):
    """Extract pitch and twist about FLU +Z from C (hand @ anchor.T) C.T."""
    # The first two FLU columns are RFU forward and negative right. Use
    # both for yaw so vertical pointing does not introduce a half-turn.
    def column(axis):
        right, front, up = (sum(a*b for a, b in zip(row, axis)) for row in hand)
        return front, -right, up

    x, y, z = column(anchor[1])
    rx, ry, _ = column(anchor[0])
    yaw = previous_yaw
    if hypot(y+rx, x-ry) > .02:  # twist is undefined upside down
        yaw += remainder(atan2(y+rx, x-ry)-yaw, tau)
    return atan2(z, hypot(x, y)), yaw


def decode(message, now, received_wall=None):
    """Accept recorder envelopes, bare TeleopTarget, Mapper.snapshot and browser RFU."""
    p = message.get('data', message)
    if not isinstance(p, dict) or message.get('topic', 'teleop_target') != 'teleop_target':
        raise ValueError('无效数据包')
    meta = p.get('source_metadata', {})
    if not isinstance(meta, dict) or p.get('schema_version', 'embodied.teleop_target/v1') != 'embodied.teleop_target/v1':
        raise ValueError('无效来源')
    identity = (p.get('session_id'), meta.get('calibration_sha256'), meta.get('calibration_revision'))
    seq = p.get('seq', p.get('count'))
    if seq is not None and (type(seq) != int or seq < 0):
        raise ValueError('无效序号')
    gate = p.get('clutch', p.get('following', p.get('gate_open')))
    if type(gate) != bool:
        raise ValueError('无效离合器')
    if p.get('gate_open') is False:
        gate = False
    # Paused targets can retain an old pose. Never use that pose as an anchor.
    if not gate:
        return identity, seq, None, None, 0.
    calibrated = 'schema_version' in p
    if (p.get('tracking_valid', not calibrated) is not True or
            meta.get('calibration_valid', not calibrated) is not True or
            meta.get('tracking_state', 'valid') != 'valid' or
            ('raw_position' in meta and max(map(abs, vector(meta['raw_position']))) <= 1e-8)):
        raise ValueError('追踪丢失')
    # The bridge computes receive_age_ms on the source host. Only compare
    # monotonic timestamps directly for an unbridged local publisher.
    age = number(p.get('receive_age_ms', 0.))/1000
    if 'host_received_monotonic_ns' in p and 'receive_age_ms' not in p:
        age = now-number(p['host_received_monotonic_ns'])/1e9
    if not 0 <= age <= TIMEOUT:
        raise ValueError('追踪过期')
    if 'host_published_unix_ns' in p or 'timestamp' in p:
        stamp = (number(p['host_published_unix_ns'])/1e9 if 'host_published_unix_ns' in p
                 else number(p['timestamp']))
        wall = time.time() if received_wall is None else received_wall
        age = max(age, wall-stamp)
        if stamp > wall+TIMEOUT:
            raise ValueError('时间戳无效')
    elif calibrated and 'host_received_monotonic_ns' not in p:
        raise ValueError('缺少时间戳')
    if not 0 <= age <= TIMEOUT:
        raise ValueError('追踪过期')
    if calibrated or 'rotation' in p:
        rotation(p.get('rotation'))
    right, front, up = vector(p['position'])
    grip = p.get('gripper', p.get('trigger'))
    closed = None if grip is None else grip if type(grip) == bool else number(grip) > 0
    return identity, seq, (front, -right, up), closed, age


class Motion:
    """Speed-limited Cartesian reference followed by a short boxcar.

    All samples of a moving average belong to one convex cell. Drain it to
    rest before crossing a portal, so smoothing cannot round a keep-out corner.
    """
    def __init__(self, arm, tip, dt):
        self.arm = arm
        spec = arm['workspace']
        self.dt = dt
        self.limit = dt*spec['tcp_speed_m_s']
        self.window = round(spec['smoothing_s']/dt)
        self.tip = self.ref = tuple(tip)
        self.history = deque([self.tip]*self.window, maxlen=self.window)
        self.cell = None
        self.remaining = 0
        self.angles = self.angle_ref = ZERO
        self.rotations = deque([ZERO]*self.window, maxlen=self.window)
        self.rotating = 0
        self.q = solve(arm, self.ref)
        self.joint_history = deque([self.q]*self.window, maxlen=self.window)
        self.filtered = self.q
        self.saturated = False
        self.unwrapped = None

    def copy(self):
        # Samples are immutable. Preserve the filter state if a proposal
        # would cross a keepout or change payload ownership unsafely.
        other = copy(self)
        other.history = self.history.copy()
        other.joint_history = self.joint_history.copy()
        other.rotations = self.rotations.copy()
        return other

    def pose(self, reference=False):
        q = list(self.q if reference else self.filtered)
        for i, delta in enumerate(self.angle_ref if reference else self.angles, 4):
            q[i] += delta
        return q

    def free(self, mode, point):
        # Both approaches start at park. Their second segments enter the
        # receiver/table corridors, where the handle determines orientation.
        return mode != 'carry' and any(dist(point, project_cell(c, point)) < 1e-8
                                       for c in self.arm['workspace']['cells'][mode][:2])

    def wrist(self, mode, goal):
        """Decompose a spatial hand target on the J5 / rocker / J7 wrist."""
        q = self.q
        rot = kin.frames(q)['Forearm'][1]
        x, y, z = rot.T@goal[:, 2]
        last = self.unwrapped or self.pose(True)[4:7]
        spin = last[0] if hypot(y,z) < 1e-7 else last[0]+remainder(atan2(z,y)-last[0], tau)
        r = -asin(max(-1., min(1., x)))
        flange = (rot@kin.rx(spin)@kin.rz(r)@kin.FLANGE).T@goal
        yaw = last[2]+remainder(atan2(flange[1,0], flange[0,0])-last[2], tau)
        # Keep away from four-bar toggle and the back plate. With a head
        # installed, leave space for the launcher as the fingers pass it.
        lower_rocker = min(-.07, kin.linkage(q[5])[0])
        g = kin.crank(max(lower_rocker, min(.86, r)))
        self.unwrapped = (spin, g, yaw)
        margin = .85
        if mode == 'dock':
            # Narrow continuously around the muzzle. Leave space for the
            # entire open-jaw sweep, including intermediate yaw positions.
            margin = min(.85, .19+max(0., abs(self.ref[2]-.267)-.06)*8.)
        bounds = ((-margin, margin), (min(0., 1.48-q[5]), min(2.58-q[5], margin)), (-tau, tau))
        out = []
        for i, (v, (lo, hi)) in enumerate(zip(self.unwrapped, bounds), 4):
            lower, upper = kin.LIMITS[i]
            out.append(max(lower, q[i]+lo, min(upper, q[i]+hi, v))-q[i])
        self.saturated = (not lower_rocker <= r <= .86 or any(
            abs(v-q[i]-d) > 1e-6 for i,(v,d) in enumerate(zip(self.unwrapped,out),4)))
        return tuple(out)

    def rotate(self, mode, goal, previous, hold=False):
        self.saturated = False
        if not hold:
            target = ZERO if goal is None else self.wrist(mode, goal)
            if goal is None:
                self.unwrapped = None
            step = 2.15*self.dt
            offsets = []
            for i,(old, new) in enumerate(zip(self.angle_ref, target), 4):
                # Limit the combined rates, including simultaneous translation.
                change = self.q[i]-previous[i]
                delta = new-old+change
                offsets.append(new if abs(delta) <= step else old+np.clip(delta,-step,step)-change)
            if self.angle_ref != tuple(offsets):
                self.angle_ref = tuple(offsets)
                self.rotating = self.window
        if self.rotating:
            self.rotations.append(self.angle_ref)
            self.rotating -= 1
            self.angles = (tuple(sum(axis)/self.window for axis in zip(*self.rotations))
                           if self.rotating else self.angle_ref)

    def advance(self, mode, goal):
        end = self.ref
        if goal is not None and dist(goal, self.ref) > 1e-10:
            if self.cell is None:
                end = waypoint(self.arm, mode, self.ref, goal)
                self.cell = next(c for c in self.arm['workspace']['cells'][mode]
                                 if all(dist(project_cell(c, p), p) < 1e-9 for p in (self.ref, end)))
            elif dist(project_cell(self.cell, goal), goal) < 1e-9:
                end = goal
            else:
                via = waypoint(self.arm, mode, self.ref, goal)
                if dist(project_cell(self.cell, via), via) < 1e-9:
                    end = via
        distance = dist(self.ref, end)
        if distance > 1e-10:
            # Reserve velocity for the moving suspension reference at pickup.
            stow = self.arm['workspace']['paths']['stow'][-1]
            speed = .09+max(0., dist(self.ref, stow)-.05)*3.
            k = min(1., self.limit/distance, speed*self.dt/distance)
            # Cartesian reach varies sharply with swivel and elbow angle.
            # Budget for a complete reversal within the filter window.
            for _ in range(12):
                candidate = tuple(a+k*(b-a) for a, b in zip(self.ref, end))
                q = solve(self.arm, candidate)
                # Respect the wrist slew budget in the IK reference itself.
                # Otherwise even a centred wrist generates a residual offset
                # and repeatedly drains a full filter window during homing.
                peak = max(abs(a-b)/(2.15 if 4 <= i <= 6 else 2.32)
                           for i, (a, b) in enumerate(zip(q, self.q)))
                if peak <= self.dt:
                    break
                k *= .98*self.dt/peak
            else:
                raise ValueError("机械臂目标不连续")
            self.ref, self.q = candidate, q
            self.remaining = self.window
        if self.remaining:
            # Filter the actual motor samples too. IK of the averaged TCP
            # alone amplifies acceleration on rapid direction reversals.
            self.joint_history.append(self.q)
            self.filtered = (tuple(sum(v)/self.window for v in zip(*self.joint_history))
                             if self.remaining > 1 else self.q)
            self.history.append(self.ref)
            self.remaining -= 1
            if self.remaining:
                self.tip = tuple(sum(axis)/self.window for axis in zip(*self.history))
            else:
                self.tip = self.ref
                self.cell = None


class Teleop:
    """One per Heavy. The legacy transfer clock owns the arm when motion is None."""
    def __init__(self, arm, dt):
        self.arm, self.dt = arm, dt
        self.spec = arm['workspace']
        self.motion = self.anchor = self.identity = self.seq = self.last = None
        self.lost = self.rearm = False
        self.reason = self.target = self.align = None
        self.age = 0.
        self.orientation = None
        self.goal_rotation = None

    def hold(self, lost=False):
        self.anchor = self.align = self.reason = self.orientation = None
        self.lost = self.rearm = lost
        if self.motion:
            self.target = self.motion.ref
            self.closed = self.clamp >= .5

    def exit(self):
        self.hold()
        self.identity = self.seq = self.last = None
        self.rearm = True

    def watchdog(self, now):
        if self.last is not None and now-self.last > TIMEOUT:
            self.hold(True)
        elif self.last is not None:
            self.age = max(self.age, now-self.last)

    def accept(self, car, message, now, received_wall=None):
        if car.control_mode != 'vr_arm' or car.arm_homing:
            return
        if message.get('enabled') is False:
            self.exit()
            return
        if message.get('topic') == 'teleop_status':
            return
        self.watchdog(now)
        try:
            identity, seq, hand, closed, age = decode(message, now, received_wall)
        except (ValueError, TypeError, KeyError, OverflowError):
            self.hold(True)
            return
        if self.identity is not None and identity != self.identity:
            self.hold(True)
            self.seq = None
        if seq is not None and self.seq is not None and seq <= self.seq:
            if hand is None and seq == self.seq and self.anchor:
                self.hold()  # A paused mapper can freeze its pose counter.
            return
        self.identity, self.seq = identity, seq
        if hand is None:
            self.hold()
            self.last, self.age = now, 0.
            return
        if self.rearm:
            return
        self.last, self.age = now-age, age
        if self.anchor is None:
            if not self.motion:
                self.mode = 'dock' if car.head_mounted else 'stow'
                self.motion = Motion(self.arm, self.arm['park_grip_m'], self.dt)
                self.clamp = car.clamp
                self.closed = self.clamp >= .5
            self.anchor = hand, self.motion.ref
            self.motion.unwrapped = None
            self.goal_rotation = None
        matrix = message.get('data', message).get('rotation')
        if matrix is not None:
            hand_rotation = np.asarray(matrix)
            if self.orientation is None:
                tool = kin.frames(self.motion.pose(True))['Gripper'][1]
                self.orientation = hand_rotation, tool
            anchor, base = self.orientation
            relative = RFU_TO_FLU @ hand_rotation @ anchor.T @ RFU_TO_FLU.T
            self.goal_rotation = relative @ base
        elif message.get('centre') is True:
            self.orientation = self.goal_rotation = None
        origin, tcp = self.anchor
        raw = tuple(t+h-o for t, h, o in zip(tcp, hand, origin))
        self.target, self.reason = project(self.arm, self.mode, raw)
        if self.reason:
            obstacle = car.clearance.request(raw)
            if obstacle:
                self.reason = obstacle
                if obstacle == 'workbench':
                    # Never shortcut straight through the wall to a nearer
                    # point on the far approach. Stay on the current cell.
                    cells = self.spec['cells'][self.mode]
                    cell = self.motion.cell or next(c for c in cells if
                        dist(project_cell(c, self.motion.ref), self.motion.ref) < 1e-8)
                    self.target = project_cell(cell, raw)
        if closed is not None and closed != self.closed:
            self.closed = closed
            self.align = None
            for seat in ('dock', 'stow'):
                if (self.mode == seat and closed or self.mode == 'carry' and not closed) and self.near(seat):
                    if not car.at_stage:
                        car.hint = car.stage_hint
                        self.reason = 'reach'
                        self.closed = self.mode == 'carry'
                        break
                    self.align = seat

    def seat_tip(self, seat):
        return self.spec['paths'][seat][-1]

    def near(self, seat):
        return dist(self.motion.tip, self.seat_tip(seat)) <= self.spec['capture_m']

    def step(self, car, data, previous_motion):
        self.age += self.dt
        if self.last is not None and self.age > TIMEOUT:
            self.hold(True)
        # Drain before the hard timeout. At 150 ms the arm is already still.
        active = self.anchor and self.age <= TIMEOUT-self.spec['smoothing_s']
        m = self.motion
        carrying = self.mode == 'carry'
        goal = None
        if car.arm_homing:
            phase = DURATION if self.mode == 'dock' else 0
            goal = self.arm['park_grip_m']
            self.closed = False
        elif active:
            goal = self.seat_tip(self.align) if self.align else self.target
        previous = m.q
        crossing = (not carrying and goal is not None and not m.free(self.mode, goal)
                    and dist(m.ref, self.spec['paths'][self.mode][1]) < .025)
        protected = car.arm_homing or self.align or carrying or crossing or not m.free(self.mode, m.ref)
        # Drain at the portal before entering a narrow corridor. A held
        # wrist never fades with distance on an open segment.
        centring = protected and (m.rotating or any(m.angles))
        m.advance(self.mode, None if centring else goal)
        rotate = None if protected or not m.free(self.mode, m.ref) else self.goal_rotation
        m.rotate(self.mode, rotate, previous, hold=goal is None)
        if m.saturated:
            self.reason = 'wrist'
        if not protected and m.free(self.mode, m.ref):
            # Stop feeding unsafe reference samples, then let the 60 ms
            # moving average decelerate along the already accepted path.
            preview = car.joint_pose(m.pose(True), self.clamp)
            reason = car.clearance.check(car, data, preview, preview=True)
            if reason:
                self.reason = reason
                m = self.motion = previous_motion.copy()
                m.advance(self.mode, None)
                m.rotate(self.mode, None, m.q, hold=True)
        seated = (goal is not None and not m.remaining and not m.rotating
                  and dist(m.tip, goal) < 1e-9)
        # Close only after centring on the p42 grip. Keep it seated until the jaws
        # finish closing, and lock it before beginning to open.
        desired = float(carrying or (self.closed and (not self.align or seated)))
        if active or car.arm_homing:
            self.clamp += max(-self.dt/.20, min(self.dt/.20, desired-self.clamp))
        if seated and self.align and self.clamp == 1. and car.at_stage:
            if not carrying and not car.grasp_ready:
                car.hint = '握把未对准，暂停取件'
                car.dock.blocked = True
                car.set_pose(solve(self.arm, m.tip), car.head, self.clamp)
                return
            if carrying and self.align == 'dock' and not car.seat_ready:
                car.dock.blocked = True
                return
            if carrying:
                self.mode = self.align
            else:
                self.mode = 'carry'
            self.target, self.align = tuple(goal), None
            carrying = self.mode == 'carry'
        if car.arm_homing and seated and self.clamp == desired:
            car.phase = phase
            self.motion = None
            car._pose()
            car.direction = 0
            return
        head = (tuple(v-d for v, d in zip(forward(self.arm, m.pose()), offset(self.arm))) if carrying
                else self.arm[self.mode+'_m'])
        car.set_pose(m.pose(), head, self.clamp)

    def telemetry(self, car):
        tip = forward(self.arm, car.pose)
        manual = self.motion is not None
        mode = self.mode if manual else 'dock' if car.phase >= LATCH else 'carry' if car.phase >= PICK else 'stow'
        target = tip
        if manual and self.anchor:
            target = self.target
            correction = car.stage_correction(target)
            if correction is not None:
                target = tuple(v+d for v, d in zip(target, correction))
        # The wireframe and proximity checks use the sag-compensated
        # endpoint. Jog commands stay in reference space to apply it once.
        reference = self.seat_tip('stow')
        delta = car.stage_correction(reference)
        pickup = reference if delta is None else tuple(x+d for x, d in zip(reference, delta))
        matrix = kin.frames(car.pose)['Gripper'][1]
        pitch = yaw = roll = 0.
        if manual and any(self.motion.angles):
            delta_r = matrix @ kin.frames(solve(self.arm, self.motion.tip))['Gripper'][1].T
            pitch = atan2(delta_r[2,0], hypot(delta_r[0,0], delta_r[1,0]))
            yaw = atan2(delta_r[1,0], delta_r[0,0])
            roll = atan2(delta_r[2,1], delta_r[2,2])
        return dict(wrist_rotation=matrix.tolist(), wrist_roll_offset=roll, wrist_pitch_offset=pitch, tool_yaw_offset=yaw,
                    reference_m=self.motion.ref if manual else tip,
                    ee_m=tip, stow_tip=pickup, stow_reference=reference,
                    dock_tip=self.seat_tip('dock'), target_m=target,
                    workspace_mode=mode, workspace_clamped=bool(self.reason), clamp_reason=self.reason,
                    dock_aligned=dist(tip, self.seat_tip('dock')) <= self.spec['capture_m'],
                    holding_head=mode=='carry', gripper_closed=car.clamp >= .5,
                    vr=dict(orientation=self.orientation is not None,
                            connected=self.last is not None and not self.lost,
                            clutch=self.anchor is not None, tracking_lost=self.lost))
