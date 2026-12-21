"""Simulation-only relative indexing for the Heavy tool."""
from collections import deque
from math import atan2, dist, hypot, isfinite, remainder, tau
import time

from .heavy_arm import offset, ABOVE, DURATION, LATCH, OVER, PICK, forward, project, project_cell, solve, transfer, waypoint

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
        self.angles = self.angle_ref = (0., 0.)
        self.rotations = deque([self.angles]*self.window, maxlen=self.window)
        self.rotating = 0
        self.q = solve(arm, self.ref)

    def rotate(self, goal):
        # Independently rate-limit before filtering. With no new target the
        # filter drains in the same watchdog budget as Cartesian motion.
        if goal is not None and goal != self.angle_ref:
            step = 1.1*self.dt
            self.angle_ref = tuple(b if abs(b-a) <= step else a+(step if b>a else -step)
                                   for a, b in zip(self.angle_ref, goal))
            self.rotating = self.window
        if self.rotating:
            self.rotations.append(self.angle_ref)
            self.rotating -= 1
            self.angles = (tuple(sum(axis)/self.window for axis in zip(*self.rotations))
                           if self.rotating else self.angle_ref)

    def in_box(self, point):
        box = self.arm['workspace']['cells']['stow'][0]
        return dist(point, project_cell(box, point)) < 1e-9

    def free_angles(self, offsets):
        """Unloaded rise only. Leave space for the frame and the magazine."""
        park = self.arm['park_grip_m']
        travel = dist(self.ref, park)
        # The low standby box has no spare clearance at its inboard edge.
        if travel > 1e-9 and self.in_box(self.ref):
            return (0., 0.)
        # Tight rearward pitch allowance beside the chassis. Fade fully
        # back to keyed before the first portal, even at maximum speed.
        rise = min(1., max(0., (travel-.035)/.095))
        fade = min(1., max(0., (.255-travel)/.115))
        pitch, yaw = offsets
        # Taper the bounds, not a held angle. Re-clutching anywhere in
        # the taper must leave the stopping pose unchanged.
        limit = fade*(.04+.01*rise)
        return (max(-fade*(.015+.01*rise), min(fade*(.02+.01*rise), pitch)),
                max(-limit, min(limit, yaw)))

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
            # Cartesian reach varies sharply with J6 transmission and elbow angle.
            # Budget for a complete reversal within the filter window.
            for _ in range(12):
                candidate = tuple(a+k*(b-a) for a, b in zip(self.ref, end))
                q = solve(self.arm, candidate)
                peak = max(abs(a-b) for a, b in zip(q, self.q))
                if peak <= 2.1*self.dt:
                    break
                k *= 2.*self.dt/peak
            else:
                raise ValueError("Unsafe joint increment")
            self.ref, self.q = candidate, q
            self.remaining = self.window
        if self.remaining:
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
        self.coast = deque()
        self.returning = 0
        self.age = 0.
        self.orientation = None
        self.offsets = (0., 0.)
        self.relative_yaw = 0.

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
        if car.manual_arm:
            # Never initialize Cartesian IK from a free joint-space pose.
            car.exit_manual()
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
                # Brake the clock over 40 ms on the automatic curve.
                phase = car.phase
                if car.direction:
                    for i in range(20):
                        phase = max(0, min(DURATION, phase+car.direction*(19.5-i)/20))
                        self.coast.append(phase)
                    phase = round(phase)
                q, _, self.clamp = transfer(self.arm, phase*self.dt)
                self.mode = 'dock' if phase >= LATCH else 'carry' if phase >= PICK else 'stow'
                self.source = 'dock' if car.direction < 0 else 'stow'
                self.motion = Motion(self.arm, forward(self.arm, q), self.dt)
                self.closed = self.clamp >= .5
            self.returning = car.direction = 0
            self.anchor = hand, self.motion.ref
        matrix = message.get('data', message).get('rotation')
        if matrix is not None:
            if self.orientation is None:
                self.orientation = matrix, self.motion.angle_ref
                self.relative_yaw = 0.
            anchor, base = self.orientation
            pitch, self.relative_yaw = relative_angles(matrix, anchor, self.relative_yaw)
            self.offsets = base[0]+pitch, base[1]+self.relative_yaw
        else:
            self.orientation = None
            self.offsets = (0., 0.)
        origin, tcp = self.anchor
        raw = tuple(t+h-o for t, h, o in zip(tcp, hand, origin))
        self.target, self.reason = project(self.arm, self.mode, raw)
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

    def resume(self, car, action):
        """Rejoin the reversible H path at rest, with the current load."""
        self.exit()
        mounted = self.mode == 'dock' or self.mode == 'carry' and self.source == 'dock'
        self.returning = (1 if action == 'mount' or action == 'toggle' and not mounted else -1)
        car.direction = self.returning

    def step(self, car):
        self.age += self.dt
        if self.last is not None and self.age > TIMEOUT:
            self.hold(True)
        if self.coast:
            if car.phase < LATCH <= self.coast[0] and not car.seat_ready:
                car.dock.blocked = True
                return
            car.phase = self.coast.popleft()
            car._pose()
            return
        # Drain before the hard timeout. At 150 ms the arm is already still.
        active = self.anchor and self.age <= TIMEOUT-self.spec['smoothing_s']
        m = self.motion
        carrying = self.mode == 'carry'
        goal = None
        if self.returning:
            if carrying:
                phase = OVER if self.returning > 0 else ABOVE
                goal = forward(self.arm, transfer(self.arm, phase*self.dt)[0])
            else:
                phase = DURATION if self.mode == 'dock' else 0
                goal = self.arm['park_grip_m']
            self.closed = carrying
        elif active:
            goal = self.seat_tip(self.align) if self.align else self.target
        # Before traversing the low box, centre at the park portal. Keep
        # the rigid weld keyed throughout capture, carry and clock handoff.
        park = self.arm['park_grip_m']
        low = goal is not None and dist(goal, park) > 1e-9 and m.in_box(goal)
        centring = low and (m.rotating or any(m.angles)) and dist(m.ref, park) < 1e-9
        m.advance(self.mode, None if centring else goal)
        if goal is None:
            m.rotate(None)
        elif carrying or self.returning or self.align or low:
            m.rotate((0., 0.))
        else:
            m.rotate(m.free_angles(self.offsets))
        seated = (goal is not None and not m.remaining and not m.rotating
                  and dist(m.tip, goal) < 1e-9)
        # Close only after centring on the p72 grip. Keep it seated until the jaws
        # finish closing, and lock it before beginning to open.
        desired = float(carrying or (self.closed and (not self.align or seated)))
        if active or self.returning:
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
                self.source, self.mode = self.mode, 'carry'
            self.target, self.align = tuple(goal), None
            carrying = self.mode == 'carry'
        if self.returning and seated and self.clamp == desired:
            car.phase = phase
            self.motion = None
            self.returning = 0
            car._pose()
            if phase == 0 and car.direction < 0 or phase == DURATION and car.direction > 0:
                car.direction = 0
            return
        head = (tuple(v-d for v, d in zip(m.tip, offset(self.arm))) if carrying
                else self.arm[self.mode+'_m'])
        car.set_pose(solve(self.arm, m.tip, *m.angles), head, self.clamp)

    def telemetry(self, car):
        tip = forward(self.arm, car.pose)
        manual = self.motion and not self.coast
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
        pitch, yaw = self.motion.angles if manual else (0., 0.)
        return dict(grasp_pitch_rad=self.arm['grasp_pitch_rad'],
                    wrist_pitch_offset=pitch, tool_yaw_offset=yaw,
                    reference_m=self.motion.ref if manual else tip,
                    ee_m=tip, stow_tip=pickup, stow_reference=reference,
                    dock_tip=self.seat_tip('dock'), target_m=target,
                    workspace_mode=mode, workspace_clamped=bool(self.reason), clamp_reason=self.reason,
                    dock_aligned=dist(tip, self.seat_tip('dock')) <= self.spec['capture_m'],
                    holding_head=mode=='carry', gripper_closed=car.clamp >= .5,
                    vr=dict(orientation=self.orientation is not None,
                            connected=self.last is not None and not self.lost,
                            clutch=self.anchor is not None, tracking_lost=self.lost))
