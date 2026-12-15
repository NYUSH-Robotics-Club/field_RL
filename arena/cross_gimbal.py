"""Gimbal control law ported from the crosstunnel-infantry firmware.

Three Damiao axes drive the turret: yaw, the small pitch that levels the head
and the big pitch that lifts the arm. The firmware keeps these rules, which
are reproduced here unchanged:

* MIT torque only, so the cascade is position -> speed -> torque in motor
  coordinates and the drive-side kp/kd stay zero;
* one shared quintic trajectory and one progress parameter for both pitch
  axes, so a lagging axis pauses both references;
* yaw has to sit inside its alignment window before the pitch pair may
  travel, and it is frozen while they do;
* a posture fault freezes the references at the measured position instead of
  steering back through an unknown envelope.

The definition lives in local-models/cross-gimbal.json and carries the board
calibration, the converted cascade gains and the explicit assumptions. The
parts of the firmware that are not ported are listed in that file under
not_modelled; the training room does not fake the board commissioning flags
it bypasses, it records them and says so.
"""
from dataclasses import dataclass, field
from math import cos, sin, pi, sqrt, fmod, floor, isfinite
from pathlib import Path
import json

LOCAL = Path(__file__).resolve().parents[1] / 'local-models'
SPEC = LOCAL / 'cross-gimbal.json'

# The protocol maps 25 rad onto 65535 steps, so one step is not a round angle.
CODE = 25.0 / 65535.0
AXES = ('yaw', 'small', 'big')

# PostureState
UNKNOWN = 'unknown'
EXTENDED = 'extended'
ALIGN_YAW = 'align_yaw'
ALIGN_PITCH = 'align_pitch'
RETRACTING = 'retracting'
RETRACTED = 'retracted'
EXTENDING = 'extending'
PAUSED = 'paused'
FAULT = 'fault'
# PostureGoal
KEEP = 'keep'
GOAL_EXTENDED = 'extended'
GOAL_RETRACTED = 'retracted'
# Fault
NONE = 'none'
CONFIGURATION = 'configuration'
FEEDBACK = 'feedback'
TRAVEL = 'travel'
ALIGNMENT = 'alignment'
TIMEOUT = 'timeout'
NO_PROGRESS = 'no_progress'


def raw_rad(code):
    """Protocol code to the control coordinate in radians."""
    return code * CODE - 12.5


def rad_code(angle):
    """Control coordinate in radians back to the protocol code."""
    return (angle + 12.5) / CODE


def clamp(value, low, high):
    return max(low, min(high, value))


def near(a, b, tolerance):
    return abs(a - b) <= tolerance


def approach(a, b, step):
    return a + clamp(b - a, -step, step)


def age(now, then):
    return now - then


def _round(value):
    """std::round: half away from zero."""
    return float(floor(value + .5)) if value >= 0 else -float(floor(-value + .5))


@dataclass
class AxisGains:
    position_kp: float = 0.
    velocity_kp: float = 0.
    velocity_ki: float = 0.
    velocity_kd: float = 0.
    velocity_limit: float = 0.
    effort_limit: float = 0.
    integral_limit: float = 0.
    actual_velocity_damping: float = 0.
    position_filter_s: float = .002
    derivative_filter_s: float = .005
    output_filter_s: float = .002
    target_velocity_feedforward: bool = False


@dataclass
class GravityModel:
    """Coefficients in N m at 1 g; the coupled term is the other pitch link."""
    cosine: float = 0.
    sine: float = 0.
    coupled_cosine: float = 0.
    coupled_sine: float = 0.
    minimum_angle: float = -1000.
    maximum_angle: float = 1000.


@dataclass
class MotorFeedback:
    """One axis observation in firmware units."""
    position: float = 0.      # motor rad
    velocity: float = 0.      # motor rad/s
    effort: float = 0.        # N m
    received_ms: int = 0
    online: bool = False
    healthy: bool = True


@dataclass
class Intent:
    """The operator intent the InputRouter would produce."""
    yaw_delta: float = 0.     # motor rad this tick
    pitch_delta: float = 0.   # motor rad this tick
    posture: str = KEEP
    armed: bool = True
    fresh: bool = True
    vision_requested: bool = False
    absolute_aim: bool = False
    reset_aim: bool = False
    aim_yaw: float = 0.
    aim_pitch: float = 0.


@dataclass
class JointTargets:
    position: list = field(default_factory=lambda: [0., 0., 0.])
    velocity: list = field(default_factory=lambda: [0., 0., 0.])
    manual_allowed: bool = False
    enabled: bool = False


@dataclass
class Posture:
    small_extended: float = 0.
    small_retracted: float = 0.
    big_extended: float = 0.
    big_retracted: float = 0.
    small_manual_min: float = 0.
    small_manual_max: float = 0.
    mapped_small_upper: bool = False
    small_upper_anchor_big: float = 0.
    small_upper_anchor_value: float = 0.
    small_upper_linear_end: float = 0.
    small_retracted_upper: float = 0.
    retracted_min_offset: tuple = (0., 0.)
    retracted_max_offset: tuple = (0., 0.)
    yaw_fold_reference: float = 0.
    yaw_zero: float = 0.
    yaw_turn: float = 2 * pi
    yaw_alignment_offset: tuple = (0., 0.)
    folded_yaw_recovery_enabled: bool = True
    folded_yaw_safe_raw: tuple = (0., 0.)
    folded_yaw_reset_raw: tuple = (0., 0.)
    modulo16384: bool = True
    tolerance: float = 0.
    tracking_error: float = .08
    yaw_align_speed: float = 1.
    small_align_speed: float = .8
    path_phase_error: float = .025
    path_phase_pause_ratio: float = .5
    transition_seconds: float = 1.2
    manual_lead: float = .05
    settled_ms: int = 50
    stage_timeout_ms: int = 8000
    no_progress_ms: int = 1500
    enable_timeout_ms: int = 500
    path_verified: bool = False
    # Calibrated encoder windows ported from control/board/pitch_limit_calibration.hpp:
    # (extended, retracted, transition) as (low_rad, high_rad) per pitch axis.
    pitch_envelopes_enabled: bool = True
    small_vision_max: float = 0.
    small_envelope: tuple = ()
    big_envelope: tuple = ()


@dataclass
class Config:
    posture: Posture = field(default_factory=Posture)
    gains: dict = field(default_factory=dict)
    gravity: tuple = field(default_factory=lambda: (GravityModel(), GravityModel()))
    gravity_origin: tuple = (0., 0.)
    small_edge_buffer: float = 0.
    feedback_timeout_ms: int = 30
    input_timeout_ms: int = 100
    commissioned: bool = False
    gravity_calibrated: bool = False


def fresh(feedback, now, config):
    return (feedback.online and feedback.healthy
            and age(now, feedback.received_ms) <= config.feedback_timeout_ms
            and isfinite(feedback.position) and isfinite(feedback.velocity))


def yaw_lock(position, posture):
    """The equivalent fold reference nearest to the measured yaw."""
    return (posture.yaw_fold_reference
            + _round((position - posture.yaw_fold_reference) / posture.yaw_turn) * posture.yaw_turn)


def yaw_phase_code(position, posture):
    """The console single-turn yaw code of a continuous yaw coordinate."""
    period = posture.yaw_turn / CODE
    code = fmod((position + 12.5) / CODE, period)
    return code + period if code < 0 else code


def yaw_aligned(actual, reference, posture):
    error = actual - reference
    return (error >= posture.yaw_alignment_offset[0] - 1e-6
            and error <= posture.yaw_alignment_offset[1] + 1e-6)


def small_upper_at(config, big):
    """Upper bound of the small pitch at a measured big pitch position."""
    p = config.posture
    if not p.mapped_small_upper:
        return p.small_manual_max
    slope = (p.small_retracted - p.small_extended) / (p.big_retracted - p.big_extended)
    end = p.small_upper_anchor_value + slope * (p.small_upper_linear_end - p.small_upper_anchor_big)
    if big <= p.small_upper_linear_end:
        return p.small_upper_anchor_value + slope * (big - p.small_upper_anchor_big)
    u = clamp((big - p.small_upper_linear_end) / (p.big_retracted - p.small_upper_linear_end), 0., 1.)
    return end + (p.small_retracted_upper - end) * u


def small_buffered_bounds(config, low, high, big):
    p = config.posture
    u = clamp((big - p.big_extended) / (p.big_retracted - p.big_extended), 0., 1.)
    best = clamp(p.small_extended + u * (p.small_retracted - p.small_extended), low, high)
    return (low + min(config.small_edge_buffer, best - low),
            high - min(config.small_edge_buffer, high - best))


def gravity(model, q, coupled, horizontal, vertical):
    """Gravity feedforward of one pitch axis."""
    def term(angle, cosine, sine):
        return (cosine * (vertical * cos(angle) + horizontal * sin(angle))
                + sine * (vertical * sin(angle) - horizontal * cos(angle)))
    return (term(clamp(q, model.minimum_angle, model.maximum_angle), model.cosine, model.sine)
            + term(coupled, model.coupled_cosine, model.coupled_sine))


class AxisController:
    """Port of AxisController::step: position -> speed -> torque."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.initialized = False
        self.position_output = 0.
        self.integral = 0.
        self.derivative = 0.
        self.output = 0.
        self.last_velocity = 0.
        self.last_error = 0.

    def step(self, target, target_velocity, feedback, ff, dt, g):
        if not self.initialized:
            self.last_velocity = feedback.velocity
            self.initialized = True

        def filtered(value, previous, rc):
            return previous + (value - previous) * dt / (rc + dt)

        self.position_output = filtered(g.position_kp * (target - feedback.position),
                                        self.position_output, g.position_filter_s)
        speed = clamp(self.position_output
                      + (target_velocity if g.target_velocity_feedforward else 0.)
                      - g.actual_velocity_damping * feedback.velocity,
                      -g.velocity_limit, g.velocity_limit)
        error = speed - feedback.velocity
        trial = clamp(self.integral + g.velocity_ki * .5 * (error + self.last_error) * dt,
                      -g.integral_limit, g.integral_limit)
        self.derivative = filtered(-g.velocity_kd * (feedback.velocity - self.last_velocity) / dt,
                                   self.derivative, g.derivative_filter_s)
        base = g.velocity_kp * error + self.derivative
        # Gravity takes part in the anti-windup decision and is added after
        # the legacy output filter.
        if abs(base + trial + ff) <= g.effort_limit or (base + trial + ff) * error < 0:
            self.integral = trial
        self.output = clamp(filtered(base + self.integral, self.output, g.output_filter_s),
                            -g.effort_limit - ff, g.effort_limit - ff)
        self.last_velocity = feedback.velocity
        self.last_error = error
        return clamp(self.output + ff, -g.effort_limit, g.effort_limit)


class PosturePlanner:
    """Port of PosturePlanner with the limit-recovery envelopes disabled.

    The firmware board profile enables the encoder-window recovery modules;
    they are not ported, so the planner takes its documented legacy branches:
    endpoint recognition by tolerance and a travel check over the endpoint
    span. The corridor is then guarded by the phase check, the yaw window and
    the stage timeouts.
    """

    def __init__(self, config):
        self.c = config
        self.reset()

    def reset(self):
        self.state = UNKNOWN
        self.resume_state = UNKNOWN
        self.fault = NONE
        self.targets = JointTargets()
        self.measured = [0., 0., 0.]
        self.goal = KEEP
        self.entered = 0
        self.settled_since = 0
        self.progress_at = 0
        self.progress_position = 0.
        self.phase = 0.
        self.phase_lag_ms = 0.
        self.locked_yaw = 0.
        self.yaw_reference = 0.
        self.folded_yaw_alignment = False
        self.settled_started = False
        self.waiting_enable = False
        self.was_ready = False
        self.enable_started = 0

    def enter(self, state, now):
        self.state = state
        self.entered = self.progress_at = now
        self.settled_started = False
        self.progress_position = 0.
        self.phase_lag_ms = 0.

    def fail(self, fault):
        if self.fault != NONE:
            return
        self.fault = fault
        self.state = FAULT
        # Do not steer back through a collision envelope to recover a target.
        self.targets.position = list(self.measured)
        self.targets.velocity = [0., 0., 0.]
        self.goal = KEEP
        self.targets.manual_allowed = False

    def settled(self, condition, now, duration=0):
        if not condition:
            self.settled_started = False
            return False
        if not self.settled_started:
            self.settled_started = True
            self.settled_since = now
        return age(now, self.settled_since) >= (duration or self.c.posture.settled_ms)

    def apply_manual(self, fb, intent):
        p = self.c.posture
        yaw, small, big = fb['yaw'], fb['small'], fb['big']
        if intent.reset_aim:
            self.targets.position[0] = yaw.position
            self.targets.position[1] = small.position
        for axis in range(2):
            actual = yaw.position if axis == 0 else small.position
            delta = intent.yaw_delta if axis == 0 else intent.pitch_delta
            target = self.targets.position[axis]
            # Reversing manual input discards outward lead immediately.
            if not intent.absolute_aim and delta * (target - actual) < 0:
                target = actual
            if intent.absolute_aim:
                requested = intent.aim_yaw if axis == 0 else intent.aim_pitch
            else:
                requested = target + delta
            self.targets.position[axis] = clamp(requested,
                                                actual - p.manual_lead, actual + p.manual_lead)
        upper = small_upper_at(self.c, big.position)
        if intent.absolute_aim and p.small_vision_max > upper:
            upper = p.small_vision_max
        buffered = small_buffered_bounds(self.c, p.small_manual_min, upper, big.position)
        self.targets.position[1] = clamp(self.targets.position[1], buffered[0], buffered[1])

    def step(self, fb, intent, now, dt):
        c, p = self.c, self.c.posture
        # Before the first successful enable, re-evaluate the manual setup
        # every cycle, so a pose observed during a reboot cannot poison arming.
        if not self.was_ready and not intent.armed and not self.targets.enabled:
            self.reset()
        yaw, small, big = fb['yaw'], fb['small'], fb['big']
        quantization = CODE + 1e-6
        yaw_raw = yaw_phase_code(yaw.position, p)
        folded_yaw_safe = (p.folded_yaw_recovery_enabled
                           and yaw_raw >= p.folded_yaw_safe_raw[0] - .01
                           and yaw_raw <= p.folded_yaw_safe_raw[1] + .01)
        use_env = bool(p.pitch_envelopes_enabled and len(p.small_envelope) == 3 and len(p.big_envelope) == 3)

        def calibrated_pose(pose_idx):
            s_lo, s_hi = p.small_envelope[pose_idx]
            b_lo, b_hi = p.big_envelope[pose_idx]
            if pose_idx == 0 and p.mapped_small_upper:
                # Allow small tolerance around the big-coupled upper curve so
                # brief chassis bumps do not false-trip alignment while extended.
                s_hi = max(s_hi, small_upper_at(c, big.position)) + p.tolerance
                s_lo = s_lo - p.tolerance
            return (small.position >= s_lo - quantization
                    and small.position <= s_hi + quantization
                    and big.position >= b_lo - quantization
                    and big.position <= b_hi + quantization)

        extended_pose = (calibrated_pose(0) if use_env else
                         (near(big.position, p.big_extended, p.tolerance)
                          and small.position >= p.small_manual_min - p.tolerance
                          and small.position <= p.small_manual_max + p.tolerance))

        def folded_arrival():
            error = (small.position - p.small_retracted, big.position - p.big_retracted)
            for axis in range(2):
                if (error[axis] < p.retracted_min_offset[axis] - quantization
                        or error[axis] > p.retracted_max_offset[axis] + quantization):
                    return False
            return True

        def folded_pose():
            if use_env:
                return calibrated_pose(1)
            return folded_arrival() or (
                near(small.position, p.small_retracted, p.tolerance + quantization)
                and near(big.position, p.big_retracted, p.tolerance + quantization))

        self.targets.manual_allowed = False
        self.targets.velocity = [0., 0., 0.]
        if not (fresh(yaw, now, c) and fresh(small, now, c) and fresh(big, now, c)):
            if self.state != UNKNOWN:
                self.fail(FEEDBACK)
            self.targets.enabled = False
            return self.targets
        if use_env:
            travel = calibrated_pose(2)
        else:
            travel = (small.position >= min(p.small_retracted, p.small_manual_min) - p.tolerance
                      and small.position <= max(p.small_retracted, p.small_manual_max) + p.tolerance
                      and big.position >= min(p.big_extended, p.big_retracted) - p.tolerance
                      and big.position <= max(p.big_extended, p.big_retracted) + p.tolerance)
        if not travel:
            self.fail(TRAVEL)
            self.targets.enabled = False
            return self.targets
        self.measured = [yaw.position, small.position, big.position]
        if self.state == UNKNOWN:
            self.targets.position = [yaw.position, small.position, big.position]
            self.yaw_reference = self.locked_yaw = yaw_lock(yaw.position, p)
            if extended_pose:
                self.targets.position[2] = p.big_extended
                self.enter(EXTENDED, now)
            elif folded_pose() and yaw_aligned(yaw.position, self.yaw_reference, p):
                # Recognise a valid folded pose and hold it where it is.
                self.locked_yaw = yaw.position
                self.targets.position = [self.locked_yaw, p.small_retracted, p.big_retracted]
                self.enter(RETRACTED, now)
            else:
                # An unrecognised intermediate pose latches; never search for
                # an endpoint blindly.
                self.fail(ALIGNMENT)
                self.targets.enabled = False
                return self.targets
        if not c.commissioned or not c.gravity_calibrated:
            self.targets.enabled = False
            return self.targets
        if self.state == FAULT:
            return self.targets
        # Check the measured geometry before pause handling and before a new
        # goal is accepted: an input edge must not bypass the previous interlock.
        effective = self.resume_state if self.state == PAUSED else self.state
        aligned = True
        if self.folded_yaw_alignment and effective == ALIGN_YAW:
            # The folded pitch holds while yaw returns to the fold reference.
            aligned = folded_pose()
        elif effective in (EXTENDED, ALIGN_YAW, ALIGN_PITCH):
            aligned = extended_pose
        yaw_excursion = (effective in (RETRACTING, EXTENDING)
                         and not yaw_aligned(yaw.position, self.yaw_reference, p))
        if effective == ALIGN_PITCH:
            aligned = aligned and yaw_aligned(yaw.position, self.yaw_reference, p)
        if effective == RETRACTED:
            aligned = aligned and folded_pose()
        if effective in (RETRACTING, EXTENDING):
            small_phase = ((small.position - p.small_extended)
                           / (p.small_retracted - p.small_extended))
            big_phase = ((big.position - p.big_extended)
                         / (p.big_retracted - p.big_extended))
            aligned = aligned and abs(small_phase - big_phase) <= p.path_phase_error
        if (p.modulo16384 and not aligned and effective == ALIGN_PITCH and extended_pose
                and not yaw_aligned(yaw.position, self.yaw_reference, p)):
            self.targets.position[0] = yaw.position
            self.enter(ALIGN_YAW, now)
            self.progress_position = yaw.position
            aligned = True
        if not aligned:
            self.fail(ALIGNMENT)
            return self.targets
        if not fb_ready(fb) and (self.targets.enabled or intent.armed):
            if self.was_ready:
                self.fail(FEEDBACK)
                self.targets.enabled = False
                return self.targets
            if not intent.armed or not intent.fresh:
                self.waiting_enable = False
                self.targets.enabled = False
                return self.targets
            if not self.waiting_enable:
                self.waiting_enable = True
                self.enable_started = now
            # Enable every drive with a stationary measured hold and consume
            # no input until they acknowledge.
            self.targets.position = list(self.measured)
            self.targets.enabled = True
            if age(now, self.enable_started) > p.enable_timeout_ms:
                self.fail(FEEDBACK)
                self.targets.enabled = False
            return self.targets
        if fb_ready(fb) and (self.targets.enabled or intent.armed):
            self.was_ready = True
            self.waiting_enable = False
        # A soft stop keeps the healthy joint holds but stops trajectory time.
        if not intent.armed or not intent.fresh:
            if self.state not in (PAUSED, FAULT, EXTENDED, RETRACTED):
                self.resume_state = self.state
                self.enter(PAUSED, now)
            return self.targets
        if self.state == PAUSED:
            self.enter(self.resume_state, now)
        self.targets.enabled = True
        duplicate = ((self.state == EXTENDED and intent.posture == GOAL_EXTENDED)
                     or (self.state == RETRACTED and intent.posture == GOAL_RETRACTED))
        if duplicate:
            self.goal = KEEP
        elif intent.posture != KEEP:
            self.goal = intent.posture
        if yaw_excursion:
            # Pause the coupled pitch path at its current trajectory hold while
            # yaw returns (re-writing targets to measured every tick would zero
            # position error and let gravity pull an uncompensated pitch axis).
            self.targets.position = [self.locked_yaw, self.targets.position[1], self.targets.position[2]]
            self.targets.velocity = [0., 0., 0.]
            self.settled_started = False
            dt_ms = int(_round(dt * 1000.))
            self.entered += dt_ms
            self.progress_at += dt_ms
            return self.targets
        stable = self.state in (EXTENDED, RETRACTED)
        if stable and ((self.state == EXTENDED and self.goal == GOAL_RETRACTED)
                       or (self.state == RETRACTED and self.goal == GOAL_EXTENDED)):
            if not p.path_verified:
                self.fail(CONFIGURATION)
                return self.targets
            if self.state == EXTENDED:
                self.yaw_reference = self.locked_yaw = yaw_lock(yaw.position, p)
                self.enter(ALIGN_YAW, now)
                self.progress_position = yaw.position
            else:
                # An explicit extend may align yaw inside the validated folded
                # corridor while both pitches keep their holds.
                if p.folded_yaw_recovery_enabled:
                    if not folded_yaw_safe:
                        return self.targets
                    self.yaw_reference = yaw.position + p.yaw_fold_reference - raw_rad(yaw_raw)
                if not folded_arrival():
                    self.goal = KEEP
                    return self.targets
                inner = min(-p.yaw_alignment_offset[0], p.yaw_alignment_offset[1]) * .5
                if not near(yaw.position, self.yaw_reference, inner):
                    self.locked_yaw = self.yaw_reference
                    self.targets.position[0] = yaw.position
                    self.folded_yaw_alignment = True
                    self.enter(ALIGN_YAW, now)
                    self.progress_position = yaw.position
                else:
                    self.locked_yaw = self.yaw_reference
                    self.targets.position[0] = self.locked_yaw
                    if not self.settled(folded_arrival(), now):
                        return self.targets
                    self.phase = 0.
                    self.enter(EXTENDING, now)
                    self.progress_position = big.position
        before = list(self.targets.position)
        if self.state == EXTENDED:
            self.targets.manual_allowed = True
            self.apply_manual(fb, intent)
            self.targets.position[2] = p.big_extended
        elif self.state == RETRACTED:
            self.targets.position = [self.locked_yaw, p.small_retracted, p.big_retracted]
        elif self.state == ALIGN_YAW:
            remaining = abs(self.locked_yaw - self.targets.position[0])
            speed = min(p.yaw_align_speed, sqrt(2. * 8. * remaining))
            self.targets.position[0] = approach(self.targets.position[0], self.locked_yaw, speed * dt)
            if self.folded_yaw_alignment:
                self.targets.position[1] = p.small_retracted
                self.targets.position[2] = p.big_retracted
            else:
                upper = small_upper_at(self.c, big.position)
                buffered = small_buffered_bounds(self.c, p.small_manual_min, upper, big.position)
                self.targets.position[1] = clamp(self.targets.position[1], buffered[0], buffered[1])
                self.targets.position[2] = p.big_extended
            inner = min(-p.yaw_alignment_offset[0], p.yaw_alignment_offset[1]) * .5
            if self.settled(near(self.targets.position[0], self.locked_yaw, 1e-6)
                            and near(yaw.position, self.yaw_reference, inner), now, 150):
                self.targets.position[0] = self.locked_yaw
                if self.folded_yaw_alignment:
                    self.folded_yaw_alignment = False
                    self.phase = 0.
                    self.enter(EXTENDING, now)
                    self.progress_position = big.position
                else:
                    self.enter(ALIGN_PITCH, now)
                    self.progress_position = small.position
        elif self.state == ALIGN_PITCH:
            goal = p.small_extended
            self.targets.position[1] = approach(self.targets.position[1], goal, p.small_align_speed * dt)
            self.targets.position[2] = p.big_extended
            if self.settled(near(small.position, goal, p.tolerance)
                            and near(self.targets.position[1], goal, 1e-6), now):
                self.phase = 0.
                self.enter(RETRACTING, now)
                self.progress_position = big.position
        elif self.state in (RETRACTING, EXTENDING):
            retract = self.state == RETRACTING
            # One shared trajectory phase; a lagging axis pauses both
            # references. Synchronise measured stroke progress, not each axis
            # position error: the latter is what makes a P cascade push.
            small_progress = ((small.position - p.small_extended)
                              / (p.small_retracted - p.small_extended))
            big_progress = ((big.position - p.big_extended)
                            / (p.big_retracted - p.big_extended))
            pause_band = p.path_phase_error * clamp(p.path_phase_pause_ratio, .2, 1.)
            phase_gap = abs(small_progress - big_progress)
            together = phase_gap <= pause_band
            if together:
                self.phase_lag_ms = max(0., self.phase_lag_ms - dt * 1000.)
            else:
                self.phase_lag_ms += dt * 1000.
                if self.phase_lag_ms >= 350.:
                    self.fail(ALIGNMENT)
                    return self.targets
            if (together and near(small.position, before[1], p.tracking_error)
                    and near(big.position, before[2], p.tracking_error)):
                self.phase = min(1., self.phase + dt / p.transition_seconds)
            s = clamp(self.phase ** 3 * (10. + self.phase * (-15. + 6. * self.phase)), 0., 1.)
            u = s if retract else 1. - s

            def interpolate(a, b):
                return clamp(a + u * (b - a), min(a, b), max(a, b))

            self.targets.position = [self.locked_yaw,
                                     interpolate(p.small_extended, p.small_retracted),
                                     interpolate(p.big_extended, p.big_retracted)]
            arrived = (folded_arrival() if retract else
                       (near(small.position, self.targets.position[1], p.tolerance)
                        and near(big.position, self.targets.position[2], p.tolerance)))
            if self.settled(self.phase == 1. and arrived, now):
                self.enter(RETRACTED if retract else EXTENDED, now)
        moving = self.state in (ALIGN_YAW, ALIGN_PITCH, RETRACTING, EXTENDING)
        if moving:
            position = (yaw.position if self.state == ALIGN_YAW else
                        small.position if self.state == ALIGN_PITCH else big.position)
            if abs(position - self.progress_position) > p.tolerance * .25:
                self.progress_at = now
                self.progress_position = position
            if age(now, self.entered) > p.stage_timeout_ms:
                self.fail(TIMEOUT)
            elif age(now, self.progress_at) > p.no_progress_ms:
                self.fail(NO_PROGRESS)
        if self.state != FAULT:
            for i in range(3):
                self.targets.velocity[i] = (self.targets.position[i] - before[i]) / dt
        return self.targets


def fb_ready(fb):
    """All three drives acknowledged their enable handshake."""
    return all(f.online and f.healthy for f in fb.values())


class GimbalController:
    """One gimbal per simulated vehicle: planner plus three cascades."""

    def __init__(self, config):
        self.c = config
        self.planner = PosturePlanner(config)
        self.controllers = {axis: AxisController() for axis in AXES}
        self.feedback = {axis: MotorFeedback() for axis in AXES}
        self.output = {axis: 0. for axis in AXES}
        self.planner_fault_seen = False
        self.last_targets = JointTargets()
        self.intent = Intent()

    def reset(self):
        """Clear the control history. Feedback visibility is kept."""
        self.planner.reset()
        for axis in AXES:
            self.controllers[axis].reset()
            self.output[axis] = 0.
        self.planner_fault_seen = False
        self.last_targets = JointTargets()

    def update_feedback(self, axis, position, velocity, effort, now_ms):
        motor = self.feedback[axis]
        motor.position = float(position)
        motor.velocity = float(velocity)
        motor.effort = float(effort)
        motor.received_ms = int(now_ms)
        motor.online = True

    def step(self, dt, now_ms, intent):
        """Advance the gimbal by one control tick and return the efforts."""
        if not isfinite(dt) or dt <= 0.:
            dt = .002
        self.intent = intent
        targets = self.planner.step(self.feedback, intent, now_ms, dt)
        if self.planner.fault != NONE and not self.planner_fault_seen:
            for axis in AXES:
                self.controllers[axis].reset()
            self.planner_fault_seen = True
        small = self.feedback['small'].position - self.c.gravity_origin[0]
        big = self.feedback['big'].position - self.c.gravity_origin[1]
        # No IMU in this port, so the level-chassis model is the explicit
        # one: horizontal 0, vertical 1.
        ff = (0.,
              gravity(self.c.gravity[0], small + big, big, 0., 1.),
              gravity(self.c.gravity[1], big, small + big, 0., 1.))
        for index, axis in enumerate(AXES):
            motor = self.feedback[axis]
            on = targets.enabled and fresh(motor, now_ms, self.c)
            effort = 0.
            if on and fb_ready(self.feedback):
                effort = self.controllers[axis].step(targets.position[index],
                                                     targets.velocity[index],
                                                     motor, ff[index], dt,
                                                     self.c.gains[axis])
            else:
                self.controllers[axis].reset()
            self.output[axis] = effort
        self.last_targets = targets
        return self.output

    def shooter_allowed(self):
        """The firmware only feeds while the head is extended and healthy."""
        return self.planner.state == EXTENDED and self.planner.fault == NONE

    def state(self):
        """A compact summary for the telemetry panel and the tests."""
        planner = self.planner
        axes = {}
        for index, axis in enumerate(AXES):
            motor = self.feedback[axis]
            axes[axis] = dict(
                position=round(motor.position, 6),
                code=round(rad_code(motor.position), 2),
                velocity=round(motor.velocity, 6),
                effort=round(self.output[axis], 6),
                target=round(self.last_targets.position[index], 6),
                target_code=round(rad_code(self.last_targets.position[index]), 2),
                online=bool(motor.online))
        return dict(posture=planner.state, goal=planner.goal, fault=planner.fault,
                    phase=round(planner.phase, 6), enabled=bool(self.last_targets.enabled),
                    manual=bool(self.last_targets.manual_allowed),
                    shooter_allowed=self.shooter_allowed(), axes=axes)


def load_spec():
    """Read the packaged gimbal definition."""
    return json.loads(SPEC.read_text(encoding='utf8'))


def build_config(spec=None):
    """Build the runtime configuration from the packaged definition."""
    spec = spec or load_spec()
    posture_spec = spec['posture']
    simulation = spec.get('simulation', {})
    flags = spec.get('firmware_flags', {})
    posture = Posture(
        small_extended=raw_rad(posture_spec['small_extended_code']),
        small_retracted=raw_rad(posture_spec['small_retracted_code']),
        big_extended=raw_rad(posture_spec['big_extended_code']),
        big_retracted=raw_rad(posture_spec['big_retracted_code']),
        small_manual_min=raw_rad(posture_spec['small_manual_min_code']),
        small_manual_max=raw_rad(posture_spec['small_manual_max_code']),
        mapped_small_upper=bool(posture_spec['mapped_small_upper']),
        small_upper_anchor_big=raw_rad(posture_spec['small_upper_anchor_big_code']),
        small_upper_anchor_value=raw_rad(posture_spec['small_upper_anchor_value_code']),
        small_upper_linear_end=raw_rad(posture_spec['small_upper_linear_end_code']),
        small_retracted_upper=raw_rad(posture_spec['small_retracted_upper_code']),
        # Offsets and tolerances are code deltas, not absolute codes.
        retracted_min_offset=tuple(v * CODE for v in posture_spec['retracted_min_offset_code']),
        retracted_max_offset=tuple(v * CODE for v in posture_spec['retracted_max_offset_code']),
        yaw_fold_reference=raw_rad(posture_spec['yaw_fold_reference_code']),
        yaw_zero=raw_rad(posture_spec['yaw_zero_code']),
        yaw_turn=float(posture_spec['yaw_turn_rad']),
        yaw_alignment_offset=tuple(v * CODE for v in posture_spec['yaw_alignment_offset_code']),
        folded_yaw_safe_raw=tuple(float(v) for v in posture_spec['folded_yaw_safe_code']),
        folded_yaw_reset_raw=tuple(float(v) for v in posture_spec['folded_yaw_reset_code']),
        tolerance=posture_spec['tolerance_code'] * CODE,
        tracking_error=float(posture_spec['tracking_error_rad']),
        yaw_align_speed=float(posture_spec['yaw_align_speed_rad_s']),
        small_align_speed=float(posture_spec['small_align_speed_rad_s']),
        path_phase_error=float(posture_spec['path_phase_error']),
        path_phase_pause_ratio=float(posture_spec.get('path_phase_pause_ratio', .5)),
        transition_seconds=float(posture_spec['transition_seconds']),
        manual_lead=float(posture_spec['manual_lead_rad']),
        settled_ms=int(posture_spec['settled_ms']),
        stage_timeout_ms=int(posture_spec['stage_timeout_ms']),
        no_progress_ms=int(posture_spec['no_progress_ms']),
        enable_timeout_ms=int(posture_spec['enable_timeout_ms']),
        path_verified=bool(flags.get('path_verified', False)
                           or simulation.get('bypass_path_verified_gate', False)))
    # Build calibrated pitch envelopes matching control/board/pitch_limit_calibration.hpp.
    s_ret_lo = posture.small_retracted + posture.retracted_min_offset[0]
    s_ret_hi = posture.small_retracted + posture.retracted_max_offset[0]
    b_ret_lo = posture.big_retracted + posture.retracted_min_offset[1]
    b_ret_hi = posture.big_retracted + posture.retracted_max_offset[1]
    b_ext_lo = raw_rad(float(posture_spec.get('big_extended_min_code', 11925)))
    b_ext_hi = raw_rad(float(posture_spec.get('big_extended_max_code', 13490)))
    s_trans_hi = raw_rad(
        float(posture_spec['small_upper_anchor_value_code'])
        + (3350.0 / 6064.0) * (float(posture_spec['small_upper_anchor_big_code'])
                               - float(posture_spec.get('big_extended_min_code', 11925)))
    )
    posture.small_vision_max = posture.small_extended + 0.68
    s_vis_env_hi = posture.small_vision_max + 0.16
    posture.small_envelope = (
        (posture.small_manual_min, max(posture.small_manual_max, s_vis_env_hi)),
        (s_ret_lo, s_ret_hi),
        (min(s_ret_lo, posture.small_manual_min), max(s_trans_hi, posture.small_manual_max, s_vis_env_hi)),
    )
    posture.big_envelope = (
        (b_ext_lo, b_ext_hi),
        (b_ret_lo, b_ret_hi),
        (min(b_ext_lo, b_ret_lo), max(b_ext_hi, b_ret_hi)),
    )
    common = spec['gains']['common']
    gains = {}
    for axis in AXES:
        g = spec['gains'][axis]
        gains[axis] = AxisGains(
            position_kp=float(g['position_kp']), velocity_kp=float(g['velocity_kp']),
            velocity_ki=float(g['velocity_ki']), velocity_kd=float(g['velocity_kd']),
            velocity_limit=float(g['velocity_limit']), effort_limit=float(g['effort_limit']),
            integral_limit=float(g['integral_limit']),
            actual_velocity_damping=float(common['actual_velocity_damping']),
            position_filter_s=float(common['position_filter_s']),
            derivative_filter_s=float(common['derivative_filter_s']),
            output_filter_s=float(common['output_filter_s']),
            target_velocity_feedforward=bool(common['target_velocity_feedforward']))
    gravity_spec = spec['gravity']
    models = []
    for _ in range(2):
        model = GravityModel()
        if gravity_spec.get('calibrated'):
            candidate = gravity_spec.get('candidate', {})
            model.cosine = float(candidate.get('cosine', 0.))
            model.sine = float(candidate.get('sine', 0.))
            model.minimum_angle = -1000.
            model.maximum_angle = 1000.
        models.append(model)
    return Config(
        posture=posture, gains=gains, gravity=tuple(models),
        gravity_origin=tuple(raw_rad(v) for v in gravity_spec['origin_code']),
        small_edge_buffer=posture_spec['small_edge_buffer_code'] * CODE,
        feedback_timeout_ms=int(posture_spec['feedback_timeout_ms']),
        input_timeout_ms=int(posture_spec['input_timeout_ms']),
        commissioned=bool(flags.get('commissioned', False)
                          or simulation.get('bypass_commissioning_gate', False)),
        gravity_calibrated=bool(flags.get('gravity_calibrated', False)
                                or simulation.get('bypass_commissioning_gate', False)))


def build_controller(spec=None):
    """Create a controller from the packaged definition."""
    return GimbalController(build_config(spec))
