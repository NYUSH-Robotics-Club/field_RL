"""Run deterministic driving checks without a display, controller or network.

From the project root: python -m tools.drive_check [--output results/drive.json]
Results compare generic simulation trajectories with requested motion only.
"""
import argparse
import json
import math
from pathlib import Path
import sys

import mujoco as mj
import numpy as np

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from arena.cart import Cart, body


def run_checks():
    xml = ('<mujoco><compiler angle="radian"/>'
           '<option timestep=".002" integrator="implicitfast"/>'
           '<worldbody><geom type="plane" size="10 10 .1"/>'
           + body(0, (0., 0., 0., 0.)) + '</worldbody></mujoco>')
    model = mj.MjModel.from_xml_string(xml)
    data = mj.MjData(model)
    cart = Cart(model, 0)
    step = model.opt.timestep
    runs = []
    # Expected speeds follow the desktop keyboard convention, not measured hardware.
    for name, f, l, w, boost, desired in (
        ('straight', 1., 0., 0., False, (.45, 0., 0.)),
        ('boost', 1., 0., 0., True, (.90, 0., 0.)),
        ('reverse', -1., 0., 0., True, (-.90, 0., 0.)),
        ('strafe', 0., 1., 0., True, (0., .90, 0.)),
        ('diagonal', 1., 1., 0., True, (.90 / math.sqrt(2), .90 / math.sqrt(2), 0.)),
        ('turn_left', 0., 0., 1., True, (0., 0., 1.2)),
        ('turn_right', 0., 0., -1., False, (0., 0., -.6)),
    ):
        mj.mj_resetData(model, data)
        mj.mj_forward(model, data)
        for _ in range(round(.5 / step)):
            cart.drive(data, 0., 0., 0., False, True)
            mj.mj_step(model, data)
        start = data.qpos[:2].copy()
        velocities = []
        for _ in range(round(2. / step)):
            cart.drive(data, f, l, w, boost, False)
            mj.mj_step(model, data)
            velocities.append(data.qvel[[0, 1, 5]])
        end = data.qpos[:2].copy()
        heading = 2. * math.atan2(data.qpos[6], data.qpos[3])
        avg = np.mean(velocities[-round(.5 / step):], axis=0)
        within_tolerance = np.allclose(avg, desired, atol=.005, rtol=.04)
        last_moving = 0
        for i in range(round(1. / step)):
            # Retain the command while braking to test that the brake wins.
            cart.drive(data, f, l, w, boost, True)
            mj.mj_step(model, data)
            if np.linalg.norm(data.qvel[:2]) >= .02 or abs(data.qvel[5]) >= .02:
                last_moving = i + 1
        stopping_distance = np.linalg.norm(data.qpos[:2] - end)
        stopped = last_moving * step < .8 and stopping_distance < .2
        healthy = np.isfinite(data.qpos).all() and not any(w.number for w in data.warning)
        runs.append({
            'case': name, 'passed': bool(healthy and stopped and within_tolerance),
            'target_vx_vy_wz': np.round(desired, 6).tolist(),
            'mean_vx_vy_wz': avg.round(6).tolist(),
            'displacement_xy_m': (end - start).round(6).tolist(),
            'heading_change_rad': round(heading, 6),
            'brake_distance_m': round(float(stopping_distance), 6),
            'brake_settling_s': round((last_moving + 1) * step, 6),
        })
    return {
        'model': 'generic_cart', 'mujoco': mj.__version__, 'physics_step_s': step,
        'drive_s': 2., 'steady_window_s': .5, 'brake_s': 1.,
        'velocity_units': ['m/s', 'm/s', 'rad/s'],
        'passed': all(r['passed'] for r in runs), 'runs': runs,
    }


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    result = run_checks()
    raw = json.dumps(result, indent=2, allow_nan=False)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(raw + '\n', encoding='utf-8')
    print(raw)
    sys.exit(0 if result['passed'] else 1)
