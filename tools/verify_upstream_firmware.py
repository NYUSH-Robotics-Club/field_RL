"""Verify field_RL gimbal, dual-pitch and launcher controllers against upstream crosstunnel-infantry C/C++ firmware.

Compiles the real C++ control/ sources (GimbalModule, PosturePlanner, AxisController,
board/robot_config.hpp) and C EcatV2_Master/.../pid.c into a temporary directory,
runs step-by-step closed-loop numerical parity checks against arena/cross_gimbal.py
and arena/cross_shooter.py, and executes an integrated MuJoCo dual-pitch + aiming +
armor-hit verification.
"""
from __future__ import annotations

import argparse
import pathlib
import re
import subprocess
import sys
import tempfile

import mujoco as mj
import numpy as np

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from arena import cross_gimbal as cg
from arena import cross_shooter as cs
from arena.world import World

DEFAULT_UPSTREAM = ROOT.parent / "crosstunnel-infantry"

GIMBAL_ORACLE_CPP = r"""
#include "infantry/runtime.hpp"
#include "robot_config.hpp"
#include <cstdio>

int main() {
    auto bcfg = infantry_board_config();
    auto &c = bcfg.control;
    c.commissioned = true;
    c.gravity_calibrated = true;
    c.posture.path_verified = true;
    c.require_imu = false;
    c.require_referee_for_chassis = false;

    infantry::GimbalModule gm;
    infantry::Feedback fb{};
    fb.gimbal_ready = true;
    fb.gimbal_ready_mask = 7;
    for (int i = 0; i < 3; ++i) {
        fb.motor[4 + i].online = true;
        fb.motor[4 + i].healthy = true;
        fb.motor[4 + i].received_ms = 0;
    }

    for (float code : {12446.f, 12780.f, 12783.f, 13490.f, 15000.f, 18021.f}) {
        float u = infantry::small_upper_at(c, infantry::raw_rad(code));
        float ucode = (u + 12.5f) * 65535.f / 25.f;
        std::printf("UPPER %.1f %.6f\n", code, ucode);
    }

    const float dt = 0.002f;
    float vel[3] = {0, 0, 0};
    float pos[3] = {c.posture.yaw_fold_reference, c.posture.small_extended, c.posture.big_extended};
    const float inv_j[3] = {1.f / 0.02f, 1.f / 0.01f, 1.f / 0.08f};
    const float damp[3] = {0.15f, 0.08f, 0.4f};
    for (int step = 0; step < 1900; ++step) {
        uint32_t now = uint32_t(step * 2);
        for (int i = 0; i < 3; ++i) {
            fb.motor[4 + i].position = pos[i];
            fb.motor[4 + i].velocity = vel[i];
            fb.motor[4 + i].received_ms = now;
        }
        infantry::Intent intent{};
        intent.armed = true;
        intent.fresh = true;
        intent.posture = infantry::PostureGoal::Keep;
        if (step == 100) intent.posture = infantry::PostureGoal::Retracted;
        if (step == 900) intent.posture = infantry::PostureGoal::Extended;
        if (step >= 1700 && step < 1800) {
            intent.yaw_delta = 3.0f * dt;
            intent.pitch_delta = -1.5f * dt;
        }
        infantry::OutputFrame out{};
        infantry::MotorMask written{};
        bool invalid = false;
        infantry::OutputWriter writer(out, gm.owns(), written, invalid);
        infantry::Context ctx{c, fb, intent, {}, {}, {}, now, dt};
        gm.update(ctx, writer);
        std::printf("STEP %d %d %d %.6f %.6f %.6f %.6f %.6f %.6f\n",
            step, int(gm.planner().state()), int(gm.fault()),
            out.motor[4].effort, out.motor[5].effort, out.motor[6].effort,
            pos[0], pos[1], pos[2]);
        for (int i = 0; i < 3; ++i) {
            float acc = (out.motor[4 + i].effort - damp[i] * vel[i]) * inv_j[i];
            vel[i] += acc * dt;
            pos[i] += vel[i] * dt;
        }
    }
    return 0;
}
"""

SHOOTER_ORACLE_C = r"""
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include "pid.h"

static uint32_t g_now_us = 0;
uint32_t BspTime_NowUs(void) { return g_now_us; }
uint32_t BspTime_NowMs(void) { return g_now_us / 1000U; }

int main(void) {
    PID_Controller feed_pid, f1_pid, f2_pid;
    g_now_us = 0;
    PID_Init(&feed_pid, 10.f, 1.f, 0.f, 5000.f, 5000.f);
    PID_Init(&f1_pid, 7.f, 0.8f, 0.08f, 12000.f, 20000.f);
    PID_Init(&f2_pid, 7.f, 0.8f, 0.08f, 12000.f, 20000.f);

    float feed_rpm = 0.f, f1_rpm = 0.f, f2_rpm = 0.f;
    float r_feed = 0.f, r_f1 = 0.f, r_f2 = 0.f;
    const float ramp_step = 500.f * 2.f;
    for (int step = 0; step < 300; ++step) {
        g_now_us = (uint32_t)((step + 1) * 2000U);
        bool feed_on = (step >= 10 && step < 220);
        bool fire_on = (step >= 10 && step < 250);
        float t_feed = feed_on ? 1000.f : 0.f;
        float t_f1 = fire_on ? -7500.f : 0.f;
        float t_f2 = fire_on ? 7500.f : 0.f;
        if (r_feed < t_feed) { r_feed += ramp_step; if (r_feed > t_feed) r_feed = t_feed; }
        else if (r_feed > t_feed) { r_feed -= ramp_step; if (r_feed < t_feed) r_feed = t_feed; }
        if (r_f1 < t_f1) { r_f1 += ramp_step; if (r_f1 > t_f1) r_f1 = t_f1; }
        else if (r_f1 > t_f1) { r_f1 -= ramp_step; if (r_f1 < t_f1) r_f1 = t_f1; }
        if (r_f2 < t_f2) { r_f2 += ramp_step; if (r_f2 > t_f2) r_f2 = t_f2; }
        else if (r_f2 > t_f2) { r_f2 -= ramp_step; if (r_f2 < t_f2) r_f2 = t_f2; }

        int16_t o_feed = (feed_on && r_feed != 0.f) ? (int16_t)PID_Calculate(&feed_pid, r_feed, feed_rpm) : 0;
        if (!feed_on) { PID_Reset(&feed_pid); feed_pid.last_measure = feed_rpm; }
        int16_t o_f1 = (int16_t)PID_Calculate(&f1_pid, r_f1, f1_rpm);
        int16_t o_f2 = (int16_t)PID_Calculate(&f2_pid, r_f2, f2_rpm);
        printf("STEP %d %d %d %d\n", step, o_feed, o_f1, o_f2);
        feed_rpm += (o_feed * 0.05f - 0.02f * feed_rpm) * 0.002f;
        f1_rpm += (o_f1 * 0.25f - 0.02f * f1_rpm) * 0.002f;
        f2_rpm += (o_f2 * 0.25f - 0.02f * f2_rpm) * 0.002f;
    }
    return 0;
}
"""


def verify_gimbal(upstream: pathlib.Path, tmp: pathlib.Path) -> None:
    src_file = tmp / "gimbal_oracle.cpp"
    exe = tmp / "gimbal_oracle"
    src_file.write_text(GIMBAL_ORACLE_CPP, encoding="utf8")
    cpp_sources = [
        upstream / "control/src" / name
        for name in (
            "modules.cpp", "posture.cpp", "drive.cpp", "input.cpp",
            "limit_recovery.cpp", "reset_pose.cpp", "commissioning.cpp",
            "runtime.cpp", "wire.cpp", "board.cpp",
        )
    ]
    subprocess.run(
        [
            "g++", "-std=c++20", "-O2",
            f"-I{upstream / 'control/include'}",
            f"-I{upstream / 'control/board'}",
            *[str(p) for p in cpp_sources],
            str(src_file), "-o", str(exe),
        ],
        check=True,
    )
    out = subprocess.check_output([str(exe)], text=True)
    ctrl = cg.build_controller(cg.load_spec())
    cfg = ctrl.c
    cpp_upper = {}
    cpp_steps = {}
    for line in out.splitlines():
        parts = line.split()
        if parts[0] == "UPPER":
            cpp_upper[float(parts[1])] = float(parts[2])
        elif parts[0] == "STEP":
            cpp_steps[int(parts[1])] = (
                int(parts[2]), int(parts[3]),
                [float(parts[4]), float(parts[5]), float(parts[6])],
                [float(parts[7]), float(parts[8]), float(parts[9])],
            )

    assert len(cpp_steps) == 1900, f"expected 1900 C++ steps, got {len(cpp_steps)}"
    assert len(cpp_upper) == 6, f"expected 6 small_upper_at samples, got {len(cpp_upper)}"
    max_upper_diff = 0.0
    for big_code, cpp_val in cpp_upper.items():
        py_val = (cg.small_upper_at(cfg, cg.raw_rad(big_code)) + 12.5) * 65535.0 / 25.0
        max_upper_diff = max(max_upper_diff, abs(py_val - cpp_val))
    assert max_upper_diff < 0.01, f"small_upper_at mismatch: {max_upper_diff}"

    dt = 0.002
    vel = [0.0, 0.0, 0.0]
    pos = [cfg.posture.yaw_fold_reference, cfg.posture.small_extended, cfg.posture.big_extended]
    inv_j = [1.0 / 0.02, 1.0 / 0.01, 1.0 / 0.08]
    damp = [0.15, 0.08, 0.4]
    names = ("yaw", "small", "big")
    state_map = {"unknown": 0, "extended": 1, "align_yaw": 2, "align_pitch": 3,
                 "retracting": 4, "retracted": 5, "extending": 6, "paused": 7, "fault": 8}
    max_pdiff = 0.0
    max_ediff = 0.0
    state_mismatches = 0
    for step in range(1900):
        now = step * 2
        for i, ax in enumerate(names):
            ctrl.update_feedback(ax, pos[i], vel[i], 0.0, now)
        goal = cg.KEEP
        yd = pd = 0.0
        if step == 100:
            goal = cg.GOAL_RETRACTED
        if step == 900:
            goal = cg.GOAL_EXTENDED
        if 1700 <= step < 1800:
            yd = 3.0 * dt
            pd = -1.5 * dt
        eff = ctrl.step(dt, now, cg.Intent(yaw_delta=yd, pitch_delta=pd, posture=goal))
        pe = [eff["yaw"], eff["small"], eff["big"]]
        cs_state, cf, ce, cp = cpp_steps[step]
        assert cf == 0, f"upstream C++ fault at step {step}: {cf}"
        if state_map.get(ctrl.state()["posture"], -1) != cs_state:
            state_mismatches += 1
        max_ediff = max(max_ediff, max(abs(pe[i] - ce[i]) for i in range(3)))
        max_pdiff = max(max_pdiff, max(abs(pos[i] - cp[i]) for i in range(3)))
        for i in range(3):
            acc = (pe[i] - damp[i] * vel[i]) * inv_j[i]
            vel[i] += acc * dt
            pos[i] += vel[i] * dt

    assert max_pdiff < 1e-3, f"gimbal position parity exceeded 1e-3 rad: {max_pdiff}"
    assert max_ediff < 0.05, f"gimbal effort parity exceeded 0.05 Nm: {max_ediff}"
    assert state_mismatches <= 4, f"too many posture state mismatches: {state_mismatches}"
    assert cpp_steps[1899][0] == 1, f"upstream C++ did not end extended: {cpp_steps[1899][0]}"
    assert ctrl.state()["posture"] == "extended" and ctrl.state()["fault"] == "none"
    print(f"PASS gimbal & dual-pitch C++ parity: max_pos_diff={max_pdiff:.6f} rad, "
          f"max_effort_diff={max_ediff:.5f} Nm, state_mismatches={state_mismatches}, "
          f"small_upper_diff={max_upper_diff:.5f} code")


def verify_shooter(upstream: pathlib.Path, tmp: pathlib.Path) -> None:
    up = upstream / "EcatV2_Master/src/application/basic_move/native/upstream"
    src_file = tmp / "shooter_oracle.c"
    exe = tmp / "shooter_oracle"
    src_file.write_text(SHOOTER_ORACLE_C, encoding="utf8")
    subprocess.run(
        [
            "gcc", "-O2",
            f"-I{up / 'modules/algorithm'}",
            f"-I{up / 'bsp/time'}",
            str(up / "modules/algorithm/pid.c"),
            str(src_file), "-lm", "-o", str(exe),
        ],
        check=True,
    )
    out = subprocess.check_output([str(exe)], text=True)
    lines = [line for line in out.splitlines() if line.startswith("STEP ")]
    assert len(lines) == 300, f"expected 300 C shooter PID steps, got {len(lines)}"
    ctrl = cs.build_controller()
    feed_rpm = f1_rpm = f2_rpm = 0.0
    max_diff = 0
    for line in lines:
        parts = line.split()
        step = int(parts[1])
        co = [int(parts[2]), int(parts[3]), int(parts[4])]
        now = (step + 1) * 2
        ctrl.update_feedback("feed", feed_rpm, 0.0, now)
        ctrl.update_feedback("frictionL", f1_rpm, 0.0, now)
        ctrl.update_feedback("frictionR", f2_rpm, 0.0, now)
        po_full = ctrl.step(0.002, now, 10 <= step < 220, 10 <= step < 250)
        po = [po_full[0], po_full[1], po_full[3]]
        max_diff = max(max_diff, max(abs(po[i] - co[i]) for i in range(3)))
        feed_rpm += (po[0] * 0.05 - 0.02 * feed_rpm) * 0.002
        f1_rpm += (po[1] * 0.25 - 0.02 * f1_rpm) * 0.002
        f2_rpm += (po[2] * 0.25 - 0.02 * f2_rpm) * 0.002

    assert max_diff <= 2, f"shooter C pid.c parity exceeded 2 ticks: {max_diff}"
    print(f"PASS shooter C pid.c + ramp parity (300 steps): max_esc_tick_diff={max_diff} (out of 20000)")


def verify_mujoco_closed_loop() -> None:
    w = World("ul1", profile="cross", free=True)
    shooter, target = w.carts[0], w.carts[1]
    idle = (0.0, 0.0, 0.0, False, False, False, False, 0.0, 0.0, None)
    # 1) Retract and re-extend via dual-pitch planner in live MuJoCo
    for _ in range(900):
        w.step([(0.0, 0.0, 0.0, False, False, False, False, 0.0, 0.0, "retract"), idle])
        if shooter.gimbal.state()["posture"] == "retracted":
            break
    assert shooter.gimbal.state()["posture"] == "retracted", "failed to retract in MuJoCo"
    for _ in range(900):
        w.step([(0.0, 0.0, 0.0, False, False, False, False, 0.0, 0.0, "extend"), idle])
        if shooter.gimbal.state()["posture"] == "extended":
            break
    assert shooter.gimbal.state()["posture"] == "extended", "failed to re-extend in MuJoCo"

    # 2) Clear unobstructed lane and aim with small-pitch controller to score multi-shot hits
    q0, q1 = shooter.qpos_adr, target.qpos_adr
    w.data.qpos[q0:q0 + 7] = [-1.5, -1.6, 0.1388, 1.0, 0.0, 0.0, 0.0]
    w.data.qpos[q1:q1 + 7] = [1.5, -1.6, 0.1388, 0.0, 0.0, 0.0, 1.0]
    w.data.qvel[:] = 0.0
    mj.mj_forward(w.model, w.data)
    for _ in range(100):
        w.step([idle, idle])
    center = target.armor_world(w.data)[0]["center"]
    geo = shooter.geometry
    small_q = shooter.gimbal_actuators["small"][2]
    speed = float(cs.load_spec()["control"]["friction_target_rpm"]) * 2 * np.pi / 60.0 * geo["wheel_radius"]
    for _ in range(8):
        mj.mj_forward(w.model, w.data)
        base = w.data.xmat[shooter.launcher_body_id].reshape(3, 3)
        muzzle = w.data.xpos[shooter.launcher_body_id] + base @ np.array([geo["muzzle_x"], 0.0, geo["ball_z"]])
        horiz = float(np.linalg.norm((center - muzzle)[:2]))
        drop = center[2] - muzzle[2]
        want = -float(np.arctan2(drop + 9.81 * horiz ** 2 / (2.0 * speed ** 2), horiz))
        err = want - float(w.data.qpos[small_q])
        if abs(err) < 0.003:
            break
        cmd = max(-0.3, min(0.3, -err / 0.02))
        for _ in range(120):
            if abs(want - float(w.data.qpos[small_q])) < 0.002:
                break
            w.step([(0.0, 0.0, 0.0, False, False, False, False, 0.0, cmd, None), idle])
    fire = (0.0, 0.0, 0.0, False, False, True, True, 0.0, 0.0, None)
    for _ in range(700):
        w.step([fire, idle])
        if len(w.referee.hits) >= 2:
            break
    assert len(w.referee.hits) >= 2, f"expected >=2 hits, got {len(w.referee.hits)}"
    assert w.referee.hp[1] <= 160.0
    print(f"PASS MuJoCo closed-loop dual-pitch + multi-shot hit: hits={len(w.referee.hits)}, "
          f"target_hp={w.referee.hp[1]}, heat={w.referee.heat[0]:.1f}")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--upstream", type=pathlib.Path, default=DEFAULT_UPSTREAM)
    args = ap.parse_args()
    upstream = args.upstream.resolve()
    if not (upstream / "control/src/posture.cpp").is_file():
        print(f"ERROR: upstream crosstunnel-infantry repo not found at {upstream}", file=sys.stderr)
        return 2
    with tempfile.TemporaryDirectory(prefix="rm_fw_verify_") as td:
        tmp = pathlib.Path(td)
        verify_gimbal(upstream, tmp)
        verify_shooter(upstream, tmp)
    verify_mujoco_closed_loop()
    print("ALL UPSTREAM FIRMWARE & CLOSED-LOOP CHECKS PASSED")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
