"""Launcher control law ported from the crosstunnel-infantry firmware.

The firmware controller lives in the upstream application/shoot directory of
EcatV2_Master and keeps these rules. They are reproduced here unchanged:

* targets are rotor rpm, the output is a current command in ESC raw ticks;
* the setpoint is ramped by SHOOTER_RAMP_STEP per control tick;
* every motor that misses its feedback window zeroes the whole launcher;
* the feeder jams at a sustained current, reverses once, and a second jam
  locks the turntable until the operator cancels the feed.

The firmware applies the ramp on its own control period. The desktop
simulation runs the control on the physics tick, so the step is scaled by the
elapsed time to keep the ramp rate identical.
"""
from dataclasses import dataclass
from math import isfinite
from pathlib import Path
import json

LOCAL = Path(__file__).resolve().parents[1] / 'local-models'
SPEC = LOCAL / 'cross-shooter.json'

FEEDBACK_TIMEOUT_MS = 100
MONITORING = 'monitoring'
REVERSING = 'reversing'
BLOCKED = 'blocked'


def _clamp(value, low, high):
    return max(low, min(high, value))


@dataclass
class MotorFeedback:
    """One motor observation in firmware units."""
    speed: float = 0.0        # rotor rpm
    current: float = 0.0      # ESC raw tick
    last_update_ms: int = 0
    seen: bool = False


class PID:
    """Port of the firmware modules/algorithm/pid.c.

    The firmware derives the sample time from a free-running microsecond
    clock; the simulation passes the physics step instead. Output is the
    current command in ESC raw ticks.
    """

    OUTPUT_LPF_RC = .002
    DERIVATIVE_LPF_RC = .005

    def __init__(self, kp, ki, kd, output_max, integral_max):
        self.kp = float(kp)
        self.ki = float(ki)
        self.kd = float(kd)
        self.output_max = float(output_max)
        self.integral_max = float(integral_max)
        self.reset()

    def reset(self):
        self.integral = 0.
        self.error = [0., 0., 0.]
        self.output = 0.
        self.pout = self.iout = self.dout = self.iterm = 0.
        self.last_measure = 0.
        self.last_output = 0.
        self.last_dout = 0.

    def calculate(self, target, actual, dt):
        if not isfinite(dt) or dt <= 0. or dt > 1.:
            dt = .001
        self.error[2] = self.error[1]
        self.error[1] = self.error[0]
        self.error[0] = target - actual
        self.pout = self.kp * self.error[0]
        self.iterm = self.ki * ((self.error[0] + self.error[1]) / 2.) * dt
        self.dout = self.kd * (self.last_measure - actual) / dt
        self.dout = (self.dout * dt / (self.DERIVATIVE_LPF_RC + dt)
                     + self.last_dout * self.DERIVATIVE_LPF_RC / (self.DERIVATIVE_LPF_RC + dt))
        intended_iout = self.iout + self.iterm
        intended_output = self.pout + intended_iout + self.dout
        if abs(intended_output) > self.output_max and self.error[0] * self.iout > 0:
            self.iterm = 0.
        if intended_iout > self.integral_max:
            self.iterm = 0.
            self.iout = self.integral_max
        elif intended_iout < -self.integral_max:
            self.iterm = 0.
            self.iout = -self.integral_max
        else:
            self.iout += self.iterm
        self.output = self.pout + self.iout + self.dout
        self.output = (self.output * dt / (self.OUTPUT_LPF_RC + dt)
                       + self.last_output * self.OUTPUT_LPF_RC / (self.OUTPUT_LPF_RC + dt))
        self.output = _clamp(self.output, -self.output_max, self.output_max)
        self.last_measure = actual
        self.last_output = self.output
        self.last_dout = self.dout
        return self.output


def ramp_towards(current, target, step):
    """The firmware RampTowards helper: move by at most step."""
    if current < target:
        current += step
        if current > target:
            current = target
    elif current > target:
        current -= step
        if current < target:
            current = target
    return current


@dataclass
class FeedRecovery:
    """The firmware jam state machine for the turntable."""
    state: str = MONITORING
    reverse_attempted: bool = False
    high_current_active: bool = False
    high_current_since_ms: int = 0
    last_check_ms: int = 0
    reverse_since_ms: int = 0


class ShooterController:
    """One launcher per simulated vehicle.

    step mirrors ShooterController_Update followed by
    ShooterController_ComputeCurrents. The outputs are current commands in
    ESC raw ticks; the caller converts them to torque.
    """

    def __init__(self, control, pid):
        self.control = control
        self.feed_target_rpm = float(control['feed_target_rpm'])
        self.friction_target_rpm = float(control['friction_target_rpm'])
        self.ramp_step_rpm = float(control['ramp_step_rpm'])
        self.ramp_interval_s = float(control['ramp_step_interval_ms']) / 1000.
        self.stall_threshold = int(control['stall_current_threshold'])
        self.stall_duration_ms = int(control['stall_duration_ms'])
        self.reverse_speed_rpm = float(control['reverse_speed_rpm'])
        self.reverse_duration_ms = int(control['reverse_duration_ms'])
        self.feedback_timeout_ms = int(control['feedback_timeout_ms'])
        self.turntable_pid = PID(*pid['feed'])
        self.shooter1_pid = PID(*pid['frictionL'])
        self.shooter2_pid = PID(*pid['frictionR'])
        self.feed = MotorFeedback()
        self.friction1 = MotorFeedback()
        self.friction2 = MotorFeedback()
        self.recovery = FeedRecovery()
        self.ramped_turntable = 0.
        self.ramped_shooter1 = 0.
        self.ramped_shooter2 = 0.
        self.enabled = False
        self.feedback_fault = False
        self.output = [0, 0, 0, 0]
        self._dt = .002

    # -- feedback ---------------------------------------------------------
    def reset(self):
        """Clear the control history. Feedback visibility is kept."""
        self.recovery = FeedRecovery()
        self.ramped_turntable = 0.
        self.ramped_shooter1 = 0.
        self.ramped_shooter2 = 0.
        self.enabled = False
        self.output = [0, 0, 0, 0]
        self.turntable_pid.reset()
        self.shooter1_pid.reset()
        self.shooter2_pid.reset()

    def update_feedback(self, name, rpm, current, now_ms):
        """Record one motor observation, as the firmware callback does."""
        target = {'feed': self.feed, 'frictionL': self.friction1,
                  'frictionR': self.friction2}.get(name)
        if target is None:
            return
        target.speed = float(rpm)
        target.current = float(current)
        target.last_update_ms = int(now_ms)
        target.seen = True
        if name == 'feed':
            # A low current observation interrupts the continuous jam timer.
            if -self.stall_threshold < current < self.stall_threshold:
                self.recovery.high_current_active = False

    def _healthy(self, now_ms):
        for motor in (self.feed, self.friction1, self.friction2):
            if not motor.seen:
                return False
            if now_ms - motor.last_update_ms > self.feedback_timeout_ms:
                return False
        return True

    def _reset_feed_pid(self):
        self.turntable_pid.reset()
        self.turntable_pid.last_measure = self.feed.speed

    def _cancel_feed_recovery(self):
        self.recovery = FeedRecovery()
        self.ramped_turntable = 0.
        self._reset_feed_pid()

    def _stop(self):
        """ShooterController_Stop: zero every target and the output."""
        self.enabled = False
        self.ramped_turntable = 0.
        self.ramped_shooter1 = 0.
        self.ramped_shooter2 = 0.
        self.recovery.high_current_active = False
        if self.recovery.state == REVERSING:
            self.recovery.state = MONITORING
        self.turntable_pid.reset()
        self.shooter1_pid.reset()
        self.shooter2_pid.reset()
        self.output = [0, 0, 0, 0]

    def _update_feed_recovery(self, now_ms):
        """UpdateFeedRecovery: detect, reverse once, then lock out."""
        recovery = self.recovery
        if self.stall_threshold <= 0:
            recovery.state = BLOCKED
            recovery.high_current_active = False
            self.ramped_turntable = 0.
            self._reset_feed_pid()
            return
        if recovery.state == REVERSING:
            if now_ms - recovery.reverse_since_ms < self.reverse_duration_ms:
                self.ramped_turntable = -self.reverse_speed_rpm
                return
            recovery.state = MONITORING
            recovery.high_current_active = False
            self.ramped_turntable = 0.
            self._reset_feed_pid()
            return
        if recovery.state == BLOCKED:
            self.ramped_turntable = 0.
            return
        current = abs(int(self.feed.current))
        if current < self.stall_threshold or self.ramped_turntable <= 0.:
            recovery.high_current_active = False
            return
        if (not recovery.high_current_active
                or now_ms - recovery.last_check_ms > self.feedback_timeout_ms):
            recovery.high_current_active = True
            recovery.high_current_since_ms = now_ms
        recovery.last_check_ms = now_ms
        if now_ms - recovery.high_current_since_ms < self.stall_duration_ms:
            return
        recovery.high_current_active = False
        self._reset_feed_pid()
        if recovery.reverse_attempted:
            recovery.state = BLOCKED
            self.ramped_turntable = 0.
        else:
            recovery.state = REVERSING
            recovery.reverse_attempted = True
            recovery.reverse_since_ms = now_ms
            self.ramped_turntable = -self.reverse_speed_rpm

    def _single_motor_current(self, pid, target, feedback, now_ms):
        if now_ms - feedback.last_update_ms > self.feedback_timeout_ms:
            pid.reset()
            return 0.
        return int(pid.calculate(target, feedback.speed, self._dt))

    # -- control ----------------------------------------------------------
    def step(self, dt, now_ms, feed_enabled, friction_enabled):
        """Advance the launcher by one control tick."""
        if not isfinite(dt) or dt <= 0.:
            dt = .002
        self._dt = dt
        step = self.ramp_step_rpm * dt / self.ramp_interval_s
        if not feed_enabled:
            self._cancel_feed_recovery()
        self.feedback_fault = not self._healthy(now_ms)
        if self.feedback_fault:
            self._stop()
            return self.output
        self.enabled = bool(friction_enabled)
        turntable_target = self.feed_target_rpm if feed_enabled else 0.
        shooter1_target = -self.friction_target_rpm if friction_enabled else 0.
        shooter2_target = self.friction_target_rpm if friction_enabled else 0.
        if self.recovery.state == MONITORING:
            self.ramped_turntable = ramp_towards(self.ramped_turntable, turntable_target, step)
        self.ramped_shooter1 = ramp_towards(self.ramped_shooter1, shooter1_target, step)
        self.ramped_shooter2 = ramp_towards(self.ramped_shooter2, shooter2_target, step)
        if feed_enabled:
            self._update_feed_recovery(now_ms)
        feed_current = 0
        if feed_enabled and self.ramped_turntable != 0.:
            feed_current = self._single_motor_current(self.turntable_pid, self.ramped_turntable,
                                                      self.feed, now_ms)
        self.output[0] = feed_current
        self.output[1] = self._single_motor_current(self.shooter1_pid, self.ramped_shooter1,
                                                     self.friction1, now_ms)
        self.output[2] = 0
        self.output[3] = self._single_motor_current(self.shooter2_pid, self.ramped_shooter2,
                                                     self.friction2, now_ms)
        return self.output

    # -- reporting --------------------------------------------------------
    def state(self):
        """A compact summary for the telemetry panel and the tests."""
        return dict(feed_target_rpm=self.ramped_turntable,
                    friction1_target_rpm=self.ramped_shooter1,
                    friction2_target_rpm=self.ramped_shooter2,
                    feed_rpm=self.feed.speed, friction1_rpm=self.friction1.speed,
                    friction2_rpm=self.friction2.speed,
                    feed_current=self.feed.current,
                    currents=list(self.output),
                    recovery=self.recovery.state,
                    reverse_attempted=self.recovery.reverse_attempted,
                    fault=self.feedback_fault, running=self.enabled)


def load_spec():
    """Read the packaged launcher definition."""
    return json.loads(SPEC.read_text(encoding='utf8'))


def build_controller(spec=None):
    """Create a controller from the packaged definition."""
    spec = spec or load_spec()
    pid = {name: spec['motors'][name]['pid']
           for name in ('feed', 'frictionL', 'frictionR')}
    return ShooterController(spec['control'], pid)
