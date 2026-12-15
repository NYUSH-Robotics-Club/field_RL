"""Simulated camera-FOV + raycast-occluded engagement policy for Sentry.

Strictly obeys line-of-sight and camera field-of-view limits:
* targets must be alive enemies within range, facing the sensor, inside the
  turret camera FOV, and unobstructed by field geometry (`mj_ray`).
* computes 17 mm gravity + drag ballistic lead and drives the Sentry 2-axis
  gimbal, pre-spinning friction wheels on contact and feeding within heat limits.
* performs smooth horizontal turret scanning when no target is visible.
"""
from math import atan2, cos, hypot, pi, remainder, sin

import mujoco as mj
import numpy as np

from .cross import point_velocity
from .cross_referee import SOLIDS

MAX_RANGE_M = 7.5
MIN_RANGE_M = 0.40
FOV_HALF_YAW_RAD = 0.92     # ~52.7 deg half-angle (~105 deg horizontal FOV)
FOV_HALF_PITCH_RAD = 0.62   # ~35.5 deg vertical half-angle
NOMINAL_MUZZLE_SPEED = 23.2
GRAVITY = 9.81
PITCH_MIN_RAD = -0.35
PITCH_MAX_RAD = 0.42
SCAN_YAW_RATE = 0.55        # normalized gimbal yaw input during search
SCAN_PITCH_TARGET = -0.05   # slightly downward horizon scan for chassis armor
FIRE_ERR_YAW_RAD = 0.075
FIRE_ERR_PITCH_RAD = 0.075
HEAT_MARGIN = 20.0          # keep 2 shots below overheat lock


def _clamp(value, low, high):
    return max(low, min(high, value))


def _line_of_sight_clear(model, data, self_root, target_root, origin, target_point):
    """Return True if no non-self, non-target solid geom blocks the ray."""
    delta = target_point - origin
    dist = float(np.linalg.norm(delta))
    if dist < 1e-6:
        return True
    direction = delta / dist
    gid = np.empty(1, dtype=np.int32)
    offset = 0.05
    limit = dist - 0.06
    while offset < limit:
        t = mj.mj_ray(model, data, origin + direction * offset, direction, SOLIDS, True, self_root, gid)
        if t < 0.0 or offset + t >= limit:
            return True
        hit_root = int(model.body_rootid[model.geom_bodyid[gid[0]]])
        if hit_root == target_root:
            return True
        if hit_root != self_root:
            return False
        offset += t + 0.01
    return True


class VisionEngagementPolicy:
    """Line-of-sight visual acquisition, ballistic lead and heat-safe firing."""

    def __init__(self, *, scan_when_idle=True):
        self.scan_when_idle = scan_when_idle
        self._locked_target = None
        self._last_seen_s = -10.0

    def _visible_armor(self, world, seat, cam_pos, cam_rot):
        model, data = world.model, world.data
        self_cart = world.carts[seat]
        self_root = int(model.body_rootid[self_cart.body_id])
        self_team = world.teams[seat]
        best = None

        for idx, other in enumerate(world.carts):
            if idx == seat or world.teams[idx] == self_team or not world.alive(idx):
                continue
            target_root = int(model.body_rootid[other.body_id])
            plates = other.armor_world(data) if hasattr(other, 'armor_world') else []
            if not plates:
                continue
            for plate in plates:
                face = plate['face']
                delta = face - cam_pos
                dist = float(np.linalg.norm(delta))
                if dist < MIN_RANGE_M or dist > MAX_RANGE_M:
                    continue
                # Armor face must point toward our camera (front-side visible).
                if float((-delta) @ plate['normal']) <= 0.15 * dist:
                    continue
                local = cam_rot.T @ delta
                if local[0] <= 0.0:
                    continue
                ang_yaw = abs(atan2(local[1], local[0]))
                ang_pitch = abs(atan2(local[2], hypot(local[0], local[1])))
                if ang_yaw > FOV_HALF_YAW_RAD or ang_pitch > FOV_HALF_PITCH_RAD:
                    continue
                if not _line_of_sight_clear(model, data, self_root, target_root, cam_pos, face):
                    continue
                # Prefer currently locked target (hysteresis) and closer/centered plates.
                bonus = -0.8 if idx == self._locked_target else 0.0
                score = dist + 1.5 * (ang_yaw + ang_pitch) + bonus
                if best is None or score < best[0]:
                    best = (score, idx, other, face, dist)
        return best

    def evaluate(self, world, seat, blackboard, now_s):
        if not blackboard.match_active or blackboard.hp <= 0 or world.referee is None:
            self._locked_target = None
            return {'active': False}
        car = world.carts[seat]
        if getattr(car, 'gimbal', None) is None or getattr(car, 'shooter', None) is None:
            return {'active': False}

        data = world.data
        pitch_body = int(world.model.body(f'cart_{seat}_pitch').id)
        cam_rot = data.xmat[pitch_body].reshape(3, 3)
        cam_pos = data.xpos[pitch_body] + cam_rot @ np.array([0.05, 0.0, 0.045])

        hit = self._visible_armor(world, seat, cam_pos, cam_rot)
        _, _, yaw_q = car.gimbal_actuators['yaw']
        _, _, pitch_q = car.gimbal_actuators['pitch']
        cur_yaw = float(data.qpos[yaw_q])
        cur_pitch = float(data.qpos[pitch_q])

        if hit is None:
            if now_s - self._last_seen_s > 0.6:
                self._locked_target = None
            if not self.scan_when_idle:
                return {'active': False}
            # Smooth horizontal scan while keeping pitch setpoint near armor elevation.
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

        _, target_idx, target_cart, armor_face, dist = hit
        self._locked_target = target_idx
        self._last_seen_s = now_s

        # Ballistic lead with gravity drop and light quadratic air drag.
        muzzle_world = car._station(data, car.geometry['muzzle_x'])
        v_self = point_velocity(world.model, data, car.launcher_body_id, muzzle_world)
        v_target = data.qvel[target_cart.qvel_adr:target_cart.qvel_adr + 3]
        v_rel = v_target - v_self

        aim_world = armor_face.copy()
        for _ in range(2):
            d_est = float(np.linalg.norm(aim_world - muzzle_world))
            tof = (d_est / NOMINAL_MUZZLE_SPEED) * (1.0 + 0.015 * d_est)
            aim_world = armor_face + v_rel * tof
            aim_world[2] += 0.5 * GRAVITY * tof * tof

        # Solve desired turret yaw & pitch in chassis frame.
        chassis_rot = data.xmat[car.body_id].reshape(3, 3)
        pivot_world = data.xpos[pitch_body]
        rel_chassis = chassis_rot.T @ (aim_world - pivot_world)
        desired_yaw = atan2(rel_chassis[1], rel_chassis[0])
        desired_pitch = _clamp(
            atan2(rel_chassis[2], hypot(rel_chassis[0], rel_chassis[1])),
            PITCH_MIN_RAD,
            PITCH_MAX_RAD,
        )

        # Step the gimbal setpoint smoothly toward desired angles (avoid integrating lag).
        tgt_yaw = float(car.gimbal.target['yaw'])
        tgt_pitch = float(car.gimbal.target['pitch'])
        yaw_step = _clamp(remainder(desired_yaw - tgt_yaw, 2.0 * pi), -0.05, 0.05)
        pitch_step = _clamp(desired_pitch - tgt_pitch, -0.04, 0.04)

        # Gate firing on actual measured turret alignment and heat headroom.
        meas_yaw_err = remainder(desired_yaw - cur_yaw, 2.0 * pi)
        meas_pitch_err = desired_pitch - cur_pitch
        snap = world.referee.snapshot(seat)
        heat_ok = (not snap['locked']) and snap['ammo'] > 0 and (snap['heat'] <= snap['heat_max'] - HEAT_MARGIN)
        aligned = abs(meas_yaw_err) <= FIRE_ERR_YAW_RAD and abs(meas_pitch_err) <= FIRE_ERR_PITCH_RAD
        want_feed = bool(heat_ok and aligned)
        want_fire = bool(snap['ammo'] > 0 and not snap['locked'])
        want_spin = bool((dist < 4.5 or blackboard.under_fire) and not blackboard.in_supply_zone)

        return {
            'active': True,
            'yaw': 0.0,
            'pitch': 0.0,
            'yaw_step': yaw_step,
            'pitch_step': pitch_step,
            'feed': want_feed,
            'fire': want_fire,
            'target_id': target_idx,
            'spin_evade': want_spin,
        }
