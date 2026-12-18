"""Offline four-omni chassis dynamics adapter.

Axes are forward, left, CCW. Wheel order RF LF LR RR, positive rolling
direction has a forward component for every wheel. This module only accepts
simulated wheel observations and returns virtual joint quantities.
"""
from dataclasses import dataclass
from math import hypot, isfinite, sqrt

SOURCE_REVISION = '828d42885556acfbd530a345ff9c9a01de331af1'
WHEELS = ('RF', 'LF', 'LR', 'RR')
RATIO = 3591.0 / 187.0
MAX_LINEAR = .9
MAX_TURN = 1.2
TORQUE_PER_AMP = .30  # M3508 P19 output shaft, never multiply by RATIO again
MAX_EFFORT = 14.648 * TORQUE_PER_AMP
_D = sqrt(.5)
# The new source rotates the translation basis relative to its enum labels.
# Map its four channels into the model by matching all three Jacobian columns.
_SOURCE_INDEX = (1, 2, 3, 0)
_SOURCE_GAINS = (.11657, .11657, .11657, .17485)
_K = tuple(_SOURCE_GAINS[i] * RATIO * TORQUE_PER_AMP for i in _SOURCE_INDEX)
_ZERO = (0.,) * 4


@dataclass(frozen=True, slots=True)
class DriveLimits:
    max_linear_mps: float
    max_angular_radps: float
    linear_accel_mps2: float
    angular_accel_radps2: float
    wheel_torque_nm: float


DEFAULT_LIMITS = DriveLimits(MAX_LINEAR, MAX_TURN, 3., 6., MAX_EFFORT)


@dataclass(frozen=True, slots=True)
class WheelCommand:
    targets: tuple[float, float, float, float]  # virtual gearbox output, rad/s
    torques: tuple[float, float, float, float]  # simulated wheel output, N m
    velocity: tuple[float, float, float]        # slewed chassis target, m/s and rad/s
    limited: bool
    valid: bool


_INVALID = WheelCommand(_ZERO, _ZERO, (0.,0.,0.), False, False)


def _slew(value, goal, increment):
    return value + min(increment, max(-increment, goal - value))


class CrossMotion:
    """One independent instance per simulation seat. Call reset on rewind.

    The default geometry retains the upstream software constants. Override
    with measured virtual wheel-centre distances, in metres, as appropriate.
    """
    def __init__(self, wheel_radius=.07, half_track=.27, half_wheelbase=.27):
        if not all(isfinite(x) and .001 <= x <= 3. for x in (wheel_radius, half_track, half_wheelbase)):
            raise ValueError('Expected positive simulation geometry in metres')
        self.limits = DEFAULT_LIMITS
        self.wheel_radius = float(wheel_radius)
        self.half_track = float(half_track)
        self.half_wheelbase = float(half_wheelbase)
        self._gain = _D / self.wheel_radius
        self._span = self.half_track + self.half_wheelbase
        self.reset()

    def reset(self):
        self._previous = (0.,0.,0.)

    def step(self, dt, forward, left, ccw, boost, brake, wheel_rates):
        """Normalized desktop commands, including opposing-key cancellation."""
        if not all(isfinite(x) and abs(x) <= 1.000001 for x in (forward,left,ccw)):
            self.reset()
            return _INVALID
        factor = 1. if boost else .5
        gain = factor * self.limits.max_linear_mps / max(1., hypot(forward,left))
        return self.step_velocity(dt, forward*gain, left*gain, ccw*factor*self.limits.max_angular_radps, brake, wheel_rates)

    def step_velocity(self, dt, forward, left, ccw, brake, wheel_rates):
        """Body velocity targets already expressed in m/s, m/s, rad/s."""
        if (not isfinite(dt) or not 0. < dt <= .1 or len(wheel_rates) != 4 or
                not all(isfinite(x) for x in (forward, left, ccw)) or
                not all(isfinite(x) and abs(x) < 1e6 for x in wheel_rates)):
            self.reset()
            return _INVALID
        if brake:
            # Desktop brake explicitly clears the ramp. It still damps a
            # rolling wheel, unlike a disabled or invalid simulation module.
            self.reset()
        else:
            f,l,w = self._previous
            linear, angular = self.limits.max_linear_mps, self.limits.max_angular_radps
            scale = linear / max(linear, hypot(forward, left))
            dv = self.limits.linear_accel_mps2 * dt
            dw = self.limits.angular_accel_radps2 * dt
            self._previous = (_slew(f,forward*scale,dv), _slew(l,left*scale,dv),
                              _slew(w,min(angular,max(-angular,ccw)),dw))
        f,l,w = self._previous
        a,b,r = (f+l)*self._gain,(f-l)*self._gain,w*self._span*self._gain
        targets = (a+r,b-r,a-r,b+r)
        # Speed error is converted to the source rotor frame and the resulting
        # effort back to the wheel frame. The sign appears twice and cancels.
        effort = tuple(k*(t-float(v)) for k,t,v in zip(_K,targets,wheel_rates))
        peak = max(map(abs,effort))
        maximum = self.limits.wheel_torque_nm
        if peak > maximum:
            limit = maximum / peak
            effort = tuple(x*limit for x in effort)
        return WheelCommand(targets, effort, self._previous, peak > maximum, True)
