"""Simulation-only relative indexing for the level, keyed Heavy tool."""
from collections import deque
from math import dist, isfinite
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


def decode(message, now):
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
    if not gate and p.get('gate_open') is not True:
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
        age = max(age, time.time()-stamp)
        if stamp > time.time()+TIMEOUT:
            raise ValueError('时间戳无效')
    elif calibrated and 'host_received_monotonic_ns' not in p:
        raise ValueError('缺少时间戳')
    if not 0 <= age <= TIMEOUT or not gate:
        raise ValueError('追踪过期')
    if calibrated or 'rotation' in p:
        rotation(p.get('rotation'))
    right, front, up = vector(p['position'])
    grip = p.get('gripper', p.get('trigger'))
    closed = None if grip is None else grip if type(grip) == bool else number(grip) > 0
    return identity, seq, (front, -right, up), closed, age


class Motion:
    """Speed-limited Cartesian reference followed by an 80 ms boxcar.

    All samples of a moving average belong to one convex cell. Drain it to
    rest before crossing a portal, so smoothing cannot round a keep-out corner.
    """
    def __init__(self, arm, tip, dt):
        self.arm = arm
        spec = arm['workspace']
        self.limit = dt*spec['tcp_speed_m_s']
        self.window = round(spec['smoothing_s']/dt)
        self.tip = self.ref = tuple(tip)
        self.history = deque([self.tip]*self.window, maxlen=self.window)
        self.cell = None
        self.remaining = 0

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
            reserve = min(1., .4+max(0., dist(self.ref, stow)-.05)*10)
            k = min(1., reserve*self.limit/distance)
            self.ref = tuple(a+k*(b-a) for a, b in zip(self.ref, end))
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

    def hold(self, lost=False):
        self.anchor = self.align = self.reason = None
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

    def accept(self, car, message, now):
        if message.get('enabled') is False:
            self.exit()
            return
        if message.get('topic') == 'teleop_status':
            return
        self.watchdog(now)
        try:
            identity, seq, hand, closed, age = decode(message, now)
        except (ValueError, TypeError, KeyError, OverflowError):
            self.hold(True)
            return
        if self.identity is not None and identity != self.identity:
            self.hold(True)
            self.seq = None
        if seq is not None and self.seq is not None and seq <= self.seq:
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
                # Brake the clock over 40 ms on its own known-clear curve.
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
        m.advance(self.mode, goal)
        seated = goal is not None and not m.remaining and dist(m.tip, goal) < 1e-9
        # Close only after centring on the p42 grip. Keep it seated until the jaws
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
        car.set_pose(solve(self.arm, m.tip), head, self.clamp)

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
        return dict(ee_m=tip, stow_tip=pickup, stow_reference=reference,
                    dock_tip=self.seat_tip('dock'), target_m=target,
                    workspace_mode=mode, workspace_clamped=bool(self.reason), clamp_reason=self.reason,
                    dock_aligned=dist(tip, self.seat_tip('dock')) <= self.spec['capture_m'],
                    holding_head=mode=='carry', gripper_closed=car.clamp >= .5,
                    vr=dict(connected=self.last is not None and not self.lost,
                            clutch=self.anchor is not None, tracking_lost=self.lost))
