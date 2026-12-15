"""Two-axis gimbal controller (continuous yaw + bounded pitch) for Sentry.

Coordinates match the vehicle FLU frame and the room protocol:
* positive yaw turns counter-clockwise (+Z axis);
* positive pitch raises the muzzle (joint axis [0, -1, 0]).
"""
from dataclasses import dataclass
from math import isfinite, pi, remainder

YAW_PIVOT_M = (0.0, 0.0, 0.165)
PITCH_PIVOT_M = (0.0, 0.0, 0.255)
PITCH_RANGE_RAD = (-0.35, 0.42)  # [-20 deg down, +24 deg up] manual range
PITCH_VISION_MAX_RAD = 0.72      # [+41 deg up] elevated Power Rune vision range
PITCH_MECH_RANGE_RAD = (-0.35, 0.78)
# Positions the shared 17 mm launcher frame so ball_z (0.09 m) aligns with the
# pitch pivot (z = 0.255 m) and muzzle_x (0.39 m) clears the upper front face.
LAUNCHER_MOUNT_M = (-0.19, 0.0, -0.09)
MUZZLE_TIP_LOCAL_M = (0.20, 0.0, 0.0)

YAW_EFFORT_LIMIT_NM = 6.0
PITCH_EFFORT_LIMIT_NM = 5.0
YAW_RATE_RAD_S = 2.6
PITCH_RATE_RAD_S = 1.6


def _clamp(value, low, high):
    return max(low, min(high, value))


def _wrap(angle):
    return remainder(angle, 2.0 * pi)


def default_spec():
    """Packaged kinematic and control parameters for the Sentry 2-axis turret."""
    return {
        'name': '哨兵双轴云台',
        'kinematics': {
            'yaw_pivot_m': list(YAW_PIVOT_M),
            'pitch_pivot_m': list(PITCH_PIVOT_M),
            'launcher_mount_m': list(LAUNCHER_MOUNT_M),
            'muzzle_tip_local_m': list(MUZZLE_TIP_LOCAL_M),
            'masses': {
                'yaw': {
                    'mass_kg': 0.85,
                    'com_m': [0.0, 0.0, 0.045],
                    'diaginertia_kg_m2': [0.0045, 0.0045, 0.0055],
                },
                'pitch': {
                    'mass_kg': 0.55,
                    'com_m': [0.0273, 0.0, 0.0],
                    'diaginertia_kg_m2': [0.0022, 0.0028, 0.0028],
                },
                'rotor_inertia_kg_m2': 0.025,
            },
        },
        'axes': {
            'yaw': {
                'joint_axis': [0.0, 0.0, 1.0],
                'joint_range_rad': None,
                'effort_limit_nm': YAW_EFFORT_LIMIT_NM,
                'kp': 22.0,
                'kd': 1.4,
            },
            'pitch': {
                'joint_axis': [0.0, -1.0, 0.0],
                'joint_range_rad': list(PITCH_RANGE_RAD),
                'effort_limit_nm': PITCH_EFFORT_LIMIT_NM,
                'kp': 24.0,
                'kd': 1.5,
            },
        },
        'input': {
            'room_yaw_rate_rad_s': YAW_RATE_RAD_S,
            'room_pitch_rate_rad_s': PITCH_RATE_RAD_S,
        },
    }


@dataclass
class AxisFeedback:
    position: float = 0.0
    velocity: float = 0.0
    effort: float = 0.0
    seen: bool = False


class SentryGimbalController:
    """PD position-hold controller for continuous yaw and bounded pitch."""

    def __init__(self, spec=None):
        self.spec = spec or default_spec()
        axes = self.spec['axes']
        self.yaw_cfg = axes['yaw']
        self.pitch_cfg = axes['pitch']
        self.pitch_min, self.pitch_max = map(float, self.pitch_cfg['joint_range_rad'])
        self.pitch_vision_max = PITCH_VISION_MAX_RAD
        self.feedback = {'yaw': AxisFeedback(), 'pitch': AxisFeedback()}
        self.reset()

    def reset(self):
        self.target = {'yaw': 0.0, 'pitch': 0.0}
        self.output = {'yaw': 0.0, 'pitch': 0.0}
        self.enabled = False
        self.manual = False
        for fb in self.feedback.values():
            fb.position = 0.0
            fb.velocity = 0.0
            fb.effort = 0.0
            fb.seen = False

    def shooter_allowed(self):
        return True

    def update_feedback(self, code, position, velocity, effort):
        fb = self.feedback.get(code)
        if fb is None:
            return
        fb.position = float(position)
        fb.velocity = float(velocity)
        fb.effort = float(effort)
        fb.seen = True

    def step(self, dt, yaw_delta=0.0, pitch_delta=0.0, *, absolute_aim=False,
             aim_yaw=0.0, aim_pitch=0.0):
        if not isfinite(dt) or dt <= 0.0:
            dt = 0.002
        if not (self.feedback['yaw'].seen and self.feedback['pitch'].seen):
            self.enabled = False
            self.output['yaw'] = 0.0
            self.output['pitch'] = 0.0
            return self.output

        self.enabled = True
        if absolute_aim:
            self.manual = False
            if isfinite(aim_yaw):
                self.target['yaw'] = _wrap(float(aim_yaw))
            if isfinite(aim_pitch):
                self.target['pitch'] = _clamp(float(aim_pitch), self.pitch_min, self.pitch_vision_max)
        else:
            self.manual = bool(yaw_delta or pitch_delta)
            if isfinite(yaw_delta):
                self.target['yaw'] = _wrap(self.target['yaw'] + float(yaw_delta))
            if isfinite(pitch_delta):
                self.target['pitch'] = _clamp(
                    self.target['pitch'] + float(pitch_delta), self.pitch_min, self.pitch_max
                )

        yaw_fb = self.feedback['yaw']
        yaw_err = _wrap(self.target['yaw'] - yaw_fb.position)
        yaw_cmd = float(self.yaw_cfg['kp']) * yaw_err - float(self.yaw_cfg['kd']) * yaw_fb.velocity
        yaw_lim = float(self.yaw_cfg['effort_limit_nm'])
        self.output['yaw'] = _clamp(yaw_cmd, -yaw_lim, yaw_lim)

        pitch_fb = self.feedback['pitch']
        pitch_err = self.target['pitch'] - pitch_fb.position
        pitch_cmd = float(self.pitch_cfg['kp']) * pitch_err - float(self.pitch_cfg['kd']) * pitch_fb.velocity
        pitch_lim = float(self.pitch_cfg['effort_limit_nm'])
        self.output['pitch'] = _clamp(pitch_cmd, -pitch_lim, pitch_lim)
        return self.output

    def state(self):
        axes = {}
        for code in ('yaw', 'pitch'):
            fb = self.feedback[code]
            axes[code] = {
                'target': round(self.target[code], 5),
                'position': round(fb.position, 5),
                'velocity': round(fb.velocity, 5),
                'effort': round(self.output[code], 5),
            }
        return {
            'enabled': self.enabled,
            'manual': self.manual,
            'posture': 'extended',
            'state': 'EXTENDED',
            'fault': 'none',
            'shooter_allowed': True,
            'axes': axes,
        }
