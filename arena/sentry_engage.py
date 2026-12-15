"""End-to-end zero-truth camera vision + Kalman engagement policy for Sentry.

Replaces geometric ground-truth target lookup with ``ArmorVisionSystem``:
* renders real offscreen RGB frames from the onboard turret camera using the
  external Hikvision calibration (``profiles/camera-hikvision.json``);
* runs the externally trained legacy-armor neural classifier and 6-state
  Kalman filter (``profiles/armor-detector.json`` + weights ``.npz``);
* uses ONLY Kalman-predicted target position/velocity and ego kinematics to
  compute 17 mm ballistic lead, gimbal setpoints, and heat-safe firing.
"""
from math import atan2, hypot, pi, remainder

import numpy as np

from .armor_vision import ArmorVisionSystem
from .cross import point_velocity

NOMINAL_MUZZLE_SPEED = 23.2
GRAVITY = 9.81
PITCH_MIN_RAD = -0.35
PITCH_MAX_RAD = 0.42
SCAN_YAW_RATE = 0.55
SCAN_PITCH_TARGET = -0.08
FIRE_ERR_YAW_RAD = 0.075
FIRE_ERR_PITCH_RAD = 0.075
HEAT_MARGIN = 20.0


def _clamp(value, low, high):
    return max(low, min(high, value))


class VisionEngagementPolicy:
    """Zero-truth camera perception + Kalman lead + heat-safe turret control."""

    def __init__(self, *, scan_when_idle=True, camera_config=None,
                 detector_config=None, weights_path=None):
        self.scan_when_idle = scan_when_idle
        self.camera_config = camera_config
        self.detector_config = detector_config
        self.weights_path = weights_path
        self._vision = None
        self._bound_key = None
        self._last_now_s = -1e9
        self._renderer_failed = False

    def _ensure_vision(self, world, seat):
        team = int(world.teams[seat])
        key = (id(world.model), int(seat), team)
        if self._bound_key == key:
            if self._vision is not None and world.tick == 0:
                self._vision.reset()
            return self._vision
        self.close()
        self._bound_key = key
        self._renderer_failed = False
        try:
            profiles = getattr(world, 'seat_profiles', None)
            profile = profiles[seat] if profiles else getattr(world, 'profile', 'sentry')
            self._vision = ArmorVisionSystem(
                world.model,
                seat,
                team,
                profile='sentry' if profile == 'mixed' else profile,
                camera_config=self.camera_config,
                detector_config=self.detector_config,
                weights_path=self.weights_path,
            )
        except Exception:
            self._vision = None
            self._renderer_failed = True
        return self._vision

    def close(self):
        if self._vision is not None:
            self._vision.close()
            self._vision = None
        self._bound_key = None

    def status(self):
        if self._vision is None:
            return {'ready': False, 'renderer_failed': self._renderer_failed}
        return dict(self._vision.status(), ready=True)

    def evaluate(self, world, seat, blackboard, now_s):
        if not blackboard.match_active or blackboard.hp <= 0 or world.referee is None:
            return {'active': False}
        car = world.carts[seat]
        if getattr(car, 'gimbal', None) is None or getattr(car, 'shooter', None) is None:
            return {'active': False}

        vision = self._ensure_vision(world, seat)
        if vision is None:
            return {'active': False}
        if now_s < self._last_now_s - 1e-6:
            vision.reset()
        self._last_now_s = now_s

        data = world.data
        track = vision.update(data, now_s)
        _, _, yaw_q = car.gimbal_actuators['yaw']
        _, _, pitch_q = car.gimbal_actuators['pitch']
        cur_yaw = float(data.qpos[yaw_q])
        cur_pitch = float(data.qpos[pitch_q])

        if not track.valid:
            if not self.scan_when_idle:
                return {'active': False}
            pitch_err = _clamp(SCAN_PITCH_TARGET - float(car.gimbal.target['pitch']), -0.02, 0.02)
            return {
                'active': True,
                'yaw': SCAN_YAW_RATE,
                'pitch': 0.0,
                'yaw_step': 0.0,
                'pitch_step': pitch_err,
                'feed': False,
                'fire': False,
                'target_id': None,
                'spin_evade': False,
            }

        # Ballistic lead strictly from Kalman-predicted target pos/vel + ego kinematics.
        muzzle_world = car._station(data, car.geometry['muzzle_x'])
        v_self = point_velocity(world.model, data, car.launcher_body_id, muzzle_world)
        est_pos = np.array(track.pos_world, dtype=float)
        aim_world = est_pos.copy()
        for _ in range(2):
            d_est = float(np.linalg.norm(aim_world - muzzle_world))
            tof = (d_est / NOMINAL_MUZZLE_SPEED) * (1.0 + 0.015 * d_est)
            pred = vision.predict(now_s, dt_ahead=tof)
            if pred is not None:
                pred_pos, _ = pred
                aim_world = pred_pos - v_self * tof
            else:
                aim_world = est_pos - v_self * tof
            aim_world[2] += 0.5 * GRAVITY * tof * tof

        # Solve desired turret yaw & pitch in ego chassis frame.
        pitch_body = int(world.model.body(f'cart_{seat}_pitch').id)
        chassis_rot = data.xmat[car.body_id].reshape(3, 3)
        pivot_world = data.xpos[pitch_body]
        rel_chassis = chassis_rot.T @ (aim_world - pivot_world)
        desired_yaw = atan2(rel_chassis[1], rel_chassis[0])
        desired_pitch = _clamp(
            atan2(rel_chassis[2], hypot(rel_chassis[0], rel_chassis[1])),
            PITCH_MIN_RAD,
            PITCH_MAX_RAD,
        )

        tgt_yaw = float(car.gimbal.target['yaw'])
        tgt_pitch = float(car.gimbal.target['pitch'])
        yaw_step = _clamp(remainder(desired_yaw - tgt_yaw, 2.0 * pi), -0.05, 0.05)
        pitch_step = _clamp(desired_pitch - tgt_pitch, -0.04, 0.04)

        meas_yaw_err = remainder(desired_yaw - cur_yaw, 2.0 * pi)
        meas_pitch_err = desired_pitch - cur_pitch
        snap = world.referee.snapshot(seat)
        heat_ok = (not snap['locked']) and snap['ammo'] > 0 and (snap['heat'] <= snap['heat_max'] - HEAT_MARGIN)
        aligned = abs(meas_yaw_err) <= FIRE_ERR_YAW_RAD and abs(meas_pitch_err) <= FIRE_ERR_PITCH_RAD
        want_feed = bool(heat_ok and aligned)
        want_fire = bool(snap['ammo'] > 0 and not snap['locked'])
        want_spin = bool((track.distance_m < 4.5 or blackboard.under_fire) and not blackboard.in_supply_zone)

        return {
            'active': True,
            'yaw': 0.0,
            'pitch': 0.0,
            'yaw_step': yaw_step,
            'pitch_step': pitch_step,
            'feed': want_feed,
            'fire': want_fire,
            'target_id': 'vision_track',
            'spin_evade': want_spin,
        }
