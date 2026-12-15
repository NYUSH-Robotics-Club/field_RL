"""Simulated robot-mounted camera vision for RMUC Big Energy Mechanism (Power Rune).

Follows the crosstunnel-infantry vision contract:
- CboardVisionTarget.msg / vision_messages.h:
    yaw_error_rad, pitch_error_rad, distance_m, target_state (NONE/CONVERGING/READY), valid
- InfantryAim.msg / control/src/modules.cpp:297-302:
    continuous motor-coordinate aim_yaw, aim_pitch, sample_monotonic_ms, ttl_ms, valid
    fed directly into PosturePlanner::apply_manual via Intent.absolute_aim.
"""
from dataclasses import dataclass
from math import atan2, hypot, pi, tan
import numpy as np

from . import cross_gimbal

TARGET_NONE = 0
TARGET_CONVERGING = 1
TARGET_READY = 2

# Simulated industrial camera mounted on the CrossTunnel head body.
CAM_WIDTH = 640
CAM_HEIGHT = 480
CAM_HFOV_RAD = 64.0 * pi / 180.0
CAM_VFOV_RAD = 48.0 * pi / 180.0
CAM_OFFSET_HEAD = np.array([0.08, 0.0, 0.045], dtype=float)
CAM_PERIOD_MS = 16  # ~60 Hz vision update rate
AIM_TTL_MS = 500

GRAVITY = 9.81
NOMINAL_MUZZLE_SPEED = 23.5
DRAG_LINEAR = 0.02
DRAG_QUADRATIC = 0.02
PIPELINE_LATENCY_S = 0.012


@dataclass
class VisionTarget:
    valid: bool = False
    target_state: int = TARGET_NONE
    yaw_error_rad: float = 0.0
    pitch_error_rad: float = 0.0
    aim_yaw: float = 0.0
    aim_pitch: float = 0.0
    distance_m: float = 0.0
    confidence: float = 0.0
    panel_index: int = -1
    side: int = 1
    in_fov: bool = False
    reachable: bool = False
    auto_fire: bool = False
    pixel_uv: tuple = None
    r_uv: tuple = None
    lead_uv: tuple = None
    sample_ms: int = 0
    sequence: int = 0


def _wrap_pi(angle):
    return (angle + pi) % (2.0 * pi) - pi


def _project(point_world, cam_pos, cam_rot):
    """Project a 3D world point into camera frame (+X fwd, +Y left, +Z up) and normalized image uv."""
    rel = cam_rot.T @ (point_world - cam_pos)
    x, y, z = float(rel[0]), float(rel[1]), float(rel[2])
    if x <= 0.15:
        return None, False
    tan_h = tan(CAM_HFOV_RAD * 0.5)
    tan_v = tan(CAM_VFOV_RAD * 0.5)
    nx = -y / (x * tan_h)   # -1 left .. +1 right
    ny = -z / (x * tan_v)   # -1 top  .. +1 bottom
    u = 0.5 * (nx + 1.0)
    v = 0.5 * (ny + 1.0)
    in_fov = (0.0 <= u <= 1.0) and (0.0 <= v <= 1.0)
    return (round(u, 4), round(v, 4)), in_fov


class RuneVisionTracker:
    """Head-mounted camera detector + ballistic/rotational predictor for the RMUC Power Rune."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.enabled = False
        self.last_sample_ms = -1000
        self.last_fire_ms = -1000
        self.sequence = 0
        self.target = VisionTarget()
        self._was_enabled = False

    def _solve_ballistic_lead(self, muzzle_pos, rune, side, t_now, speed):
        """Iteratively solve flight time with quadratic air drag, rotating panel lead, and gravity drop."""
        idx, p_now, hub_now, _ = rune.active_target(side, t=t_now)
        v_ball = max(12.0, float(speed or NOMINAL_MUZZLE_SPEED))
        p_lead = p_now
        dist = float(np.linalg.norm(p_now - muzzle_pos))
        t_flight = dist / v_ball
        for _ in range(4):
            t_hit = t_now + t_flight + PIPELINE_LATENCY_S
            p_lead = rune.panel_center(side, idx, t=t_hit)
            dist = float(np.linalg.norm(p_lead - muzzle_pos))
            # Integrate scalar speed under linear + quadratic drag to get exact flight time.
            s_rem = dist
            v = v_ball
            t_acc = 0.0
            dt_step = 0.005
            while s_rem > 0.0 and t_acc < 1.5 and v > 2.0:
                step_d = v * dt_step
                if step_d >= s_rem:
                    t_acc += s_rem / v
                    s_rem = 0.0
                    break
                s_rem -= step_d
                v -= (DRAG_LINEAR + DRAG_QUADRATIC * v) * v * dt_step
                t_acc += dt_step
            t_flight = t_acc
        # Compensate gravity drop along +Z world (slightly increased by drag deceleration).
        aim_world = p_lead.copy()
        aim_world[2] += 0.5 * GRAVITY * (t_flight ** 2) * 1.04
        return idx, p_now, hub_now, p_lead, aim_world, dist

    def update(self, data, cart, rune, now_ms, t_now):
        """Compute VisionTarget (CboardVisionTarget + InfantryAim) in motor coordinates."""
        if not self.enabled or rune is None or cart.gimbal is None:
            self.target = VisionTarget(sample_ms=now_ms, sequence=self.sequence)
            return self.target

        # Maintain 60 Hz simulated camera cadence; reuse valid target within TTL.
        if (now_ms - self.last_sample_ms) < CAM_PERIOD_MS and self.target.valid:
            # Refresh fire gate using latest gimbal feedback every tick.
            self._refresh_fire_gate(cart, now_ms)
            return self.target

        self.last_sample_ms = now_ms
        self.sequence += 1

        chassis_rot = data.xmat[cart.body_id].reshape(3, 3)
        head_id = cart.launcher_body_id if getattr(cart, 'launcher_body_id', None) is not None else cart.body_id
        head_rot = data.xmat[head_id].reshape(3, 3)
        head_pos = data.xpos[head_id]
        cam_pos = head_pos + head_rot @ CAM_OFFSET_HEAD

        geo = getattr(cart, 'geometry', None)
        if geo is not None and getattr(cart, 'launcher_body_id', None) is not None:
            muzzle_pos = cart._station(data, geo['muzzle_x'])
        else:
            muzzle_pos = cam_pos

        side = rune.side_for_position(head_pos)
        launch_speed = cart.launch_speed if getattr(cart, 'launch_speed', 0.0) > 10.0 else NOMINAL_MUZZLE_SPEED
        idx, p_now, hub_now, p_lead, aim_world, dist = self._solve_ballistic_lead(
            muzzle_pos, rune, side, t_now, launch_speed)

        pixel_uv, in_fov = _project(p_now, cam_pos, head_rot)
        r_uv, _ = _project(hub_now, cam_pos, head_rot)
        lead_uv, _ = _project(p_lead, cam_pos, head_rot)

        # Compute exact angular error directly in the head/camera frame (+X muzzle, +Y left, +Z up),
        # matching CboardVisionTarget's camera-relative yaw_error_rad / pitch_error_rad contract.
        # This eliminates any bias from chassis slope roll/tilt or big-pitch gravity sag.
        rel_head = head_rot.T @ (aim_world - muzzle_pos)
        rx, ry, rz = float(rel_head[0]), float(rel_head[1]), float(rel_head[2])
        delta_yaw_joint = atan2(ry, rx)
        delta_elev = atan2(rz, max(1e-6, hypot(rx, ry)))
        if 'small' in getattr(cart, 'gimbal_axes', {}):
            # CrossTunnel 3-axis gimbal in continuous motor coordinates.
            delta_small_joint = -delta_elev
            yaw_axis = cart.gimbal_axes['yaw']
            small_axis = cart.gimbal_axes['small']
            yaw_fb = cart.gimbal.feedback['yaw'].position
            small_fb = cart.gimbal.feedback['small'].position
            big_fb = cart.gimbal.feedback['big'].position

            yaw_err = yaw_axis['direction'] * delta_yaw_joint * yaw_axis['reduction']
            aim_yaw = yaw_fb + yaw_err

            pitch_err = small_axis['direction'] * delta_small_joint * small_axis['reduction']
            small_raw_des = small_fb + pitch_err
            cfg = cart.gimbal.c
            p = cfg.posture
            upper = max(cross_gimbal.small_upper_at(cfg, big_fb), p.small_vision_max)
            lo, hi = cross_gimbal.small_buffered_bounds(cfg, p.small_manual_min, upper, big_fb)
            aim_pitch = cross_gimbal.clamp(small_raw_des, lo, hi)
            reachable = (small_raw_des >= lo - 0.04) and (small_raw_des <= hi + 0.04)
        else:
            # 2-axis gimbal (e.g. Sentry: +yaw CCW, +pitch muzzle UP).
            yaw_fb = cart.gimbal.feedback['yaw'].position
            pitch_fb = cart.gimbal.feedback['pitch'].position
            yaw_err = _wrap_pi(delta_yaw_joint)
            aim_yaw = _wrap_pi(yaw_fb + yaw_err)
            pitch_err = delta_elev
            raw_pitch = pitch_fb + pitch_err
            lo = float(getattr(cart.gimbal, 'pitch_min', -0.35))
            hi = float(getattr(cart.gimbal, 'pitch_vision_max', 0.72))
            aim_pitch = max(lo, min(hi, raw_pitch))
            reachable = (raw_pitch >= lo - 0.04) and (raw_pitch <= hi + 0.04)

        aligned = abs(yaw_err) <= 0.032 and abs(pitch_err) <= 0.030 and reachable and in_fov and dist <= 14.0
        state = TARGET_READY if aligned else TARGET_CONVERGING
        confidence = 0.96 if in_fov else 0.55  # 0.55 during coarse slew-to-acquire

        self.target = VisionTarget(
            valid=True,
            target_state=state,
            yaw_error_rad=round(yaw_err, 5),
            pitch_error_rad=round(pitch_err, 5),
            aim_yaw=aim_yaw,
            aim_pitch=aim_pitch,
            distance_m=round(dist, 3),
            confidence=confidence,
            panel_index=idx,
            side=side,
            in_fov=in_fov,
            reachable=reachable,
            auto_fire=False,
            pixel_uv=pixel_uv,
            r_uv=r_uv,
            lead_uv=lead_uv,
            sample_ms=now_ms,
            sequence=self.sequence,
        )
        self._refresh_fire_gate(cart, now_ms)
        return self.target

    def _refresh_fire_gate(self, cart, now_ms):
        t = self.target
        if not (self.enabled and t.valid and cart.gimbal and cart.gimbal.shooter_allowed()):
            t.auto_fire = False
            return
        # Spin up friction wheels as soon as target is valid and converging/ready;
        # feed shots smoothly when locked on (READY) with a brief cadence so we hit
        # cleanly without dumping the entire magazine before flight completes.
        yaw_fb = cart.gimbal.feedback['yaw'].position
        if 'small' in cart.gimbal.feedback:
            pitch_fb = cart.gimbal.feedback['small'].position
            yaw_err = t.aim_yaw - yaw_fb
        else:
            pitch_fb = cart.gimbal.feedback['pitch'].position
            yaw_err = _wrap_pi(t.aim_yaw - yaw_fb)
        pitch_err = t.aim_pitch - pitch_fb
        ready = (t.target_state == TARGET_READY
                 and abs(yaw_err) <= 0.035 and abs(pitch_err) <= 0.032
                 and t.reachable)
        if ready and (now_ms - self.last_fire_ms) >= 320:
            t.auto_fire = True
            self.last_fire_ms = now_ms
        elif ready and (now_ms - self.last_fire_ms) < 160:
            # Keep feed/fire asserted across the ~150 ms chain release window.
            t.auto_fire = True
        else:
            t.auto_fire = False

    def snapshot(self):
        t = self.target
        state_name = ('none', 'converging', 'ready')[t.target_state]
        return dict(
            enabled=bool(self.enabled),
            valid=bool(t.valid),
            state=state_name,
            inFov=bool(t.in_fov),
            reachable=bool(t.reachable),
            autoFire=bool(t.auto_fire),
            yawError=round(t.yaw_error_rad, 4),
            pitchError=round(t.pitch_error_rad, 4),
            distance=round(t.distance_m, 2),
            confidence=round(t.confidence, 2),
            panel=t.panel_index,
            pixel=list(t.pixel_uv) if t.pixel_uv else None,
            hub=list(t.r_uv) if t.r_uv else None,
            lead=list(t.lead_uv) if t.lead_uv else None,
        )
