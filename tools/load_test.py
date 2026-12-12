"""Run the same in-memory World as the driving server, without networking or rendering.

python -m tools.load_test --seconds 30 --fields ul1 ul3 uc --output results/load.json

The clock is unpaced. Test duration is simulated seconds per field. Startup and
model compilation are separate. Each stat uses a bounded amount of memory.
"""
import argparse
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import platform
import sys
from time import perf_counter_ns

import mujoco as mj
import numpy as np

if __package__ in (None, ''):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from arena.world import FIELDS, PERIOD, World

# Follow a local segment from the spawn point. Recompute the joystick at 50 Hz.
# The returned five values are the server's normal forward, left, turn, boost, brake.
def joystick(world, time):
    phase = math.tau * time / 2.8
    offset = .27 * (1. - math.cos(phase))
    speed = .27 * math.tau / 2.8 * math.sin(phase)
    controls = []
    for cart, (x, y, _, heading) in zip(world.carts, world.spawns):
        p, q, _, w, a, b, c = world.data.qpos[cart.qpos_adr:cart.qpos_adr+7]
        yaw = math.atan2(2.*(w*c+a*b), 1.-2.*(b*b+c*c))
        vx = (speed + 1.8 * offset) * math.cos(heading) + 1.8 * (x - p)
        vy = (speed + 1.8 * offset) * math.sin(heading) + 1.8 * (y - q)
        co, si = math.cos(yaw), math.sin(yaw)
        controls.append(((co * vx + si * vy) / .9, (-si * vx + co * vy) / .9,
                         math.sin(heading - yaw), True, False))
    return controls


def run(field, seconds):
    loaded_at = perf_counter_ns()
    world = World(field)
    compiled = (perf_counter_ns() - loaded_at) / 1e9
    n = len(world.carts)
    # Fixed 1 us bins rounded up; count isolated long pauses separately.
    hist = np.zeros(100001, dtype=np.int64)
    total = over = longest = 0
    steps = math.ceil(seconds / PERIOD)
    dt_ns = round(PERIOD * 1e9)
    qi = np.array([c.qpos_adr for c in world.carts])[:, None] + np.arange(3)
    vi = np.array([c.qvel_adr for c in world.carts])[:, None] + np.arange(3)
    start = world.data.qpos[qi]
    floor = np.asarray(world.spawns)[:, 2]
    low, high = start[:, 2] - floor, start[:, 2] - floor
    farthest = np.zeros(n)
    peak_v = np.zeros(n)
    vertical_v = np.zeros(n)
    path = np.zeros(n)
    last = start[:, :2].copy()
    rules = dict(min_center_above_spawn_m=.075, max_center_above_spawn_m=.40,
                 max_vertical_speed_mps=2., max_excursion_m=1.1)
    first = perf_counter_ns()
    for k in range(steps):
        if k % 10 == 0:
            controls = joystick(world, k * PERIOD)
        stamp = perf_counter_ns()
        world.step(controls)
        ns = perf_counter_ns() - stamp
        longest = max(longest, ns)
        over += ns > dt_ns
        total += ns
        hist[min(len(hist)-1, (ns+999)//1000)] += 1
        p, v = world.data.qpos[qi], world.data.qvel[vi]
        z = p[:, 2] - floor
        np.minimum(low, z, out=low)
        np.maximum(high, z, out=high)
        np.maximum(vertical_v, np.abs(v[:, 2]), out=vertical_v)
        np.maximum(peak_v, np.hypot(v[:, 0], v[:, 1]), out=peak_v)
        current = p[:, :2]
        np.maximum(farthest, np.hypot(*(current-start[:, :2]).T), out=farthest)
        path += np.hypot(*(current-last).T)
        last = current

    wall = (perf_counter_ns() - first) / 1e9
    cumulative = np.cumsum(hist)
    def quantile(q):
        return int(np.searchsorted(cumulative, math.ceil(q * steps))) / 1000

    # For these short local routes only, floor height is approximated from the
    # spawn point. The thresholds cannot certify the rest of the terrain.
    below = bool(np.any(low < rules['min_center_above_spawn_m']))
    launched = bool(np.any(high > rules['max_center_above_spawn_m']) or
                    np.any(vertical_v > rules['max_vertical_speed_mps']))
    lost = bool(np.any(farthest > rules['max_excursion_m']))
    moved = bool(np.all(farthest > .1)) if seconds >= 1. else bool(np.any(farthest > 0.))
    healthy = bool(np.isfinite(world.data.qpos).all() and np.isfinite(world.data.qvel).all()
                   and not any(w.number for w in world.data.warning))
    cars = []
    for j in range(n):
        cars.append(dict(id=j, start_xyz_m=start[j].round(5).tolist(), end_xyz_m=p[j].round(5).tolist(),
                         max_excursion_m=round(float(farthest[j]), 5), path_m=round(float(path[j]), 5),
                         peak_xy_mps=round(float(peak_v[j]), 5), peak_abs_z_mps=round(float(vertical_v[j]), 5),
                         min_center_above_spawn_m=round(float(low[j]), 5),
                         max_center_above_spawn_m=round(float(high[j]), 5)))
    return dict(field=field, count=n, geom_count=world.model.ngeom, steps=steps,
                simulated_s=round(steps*PERIOD, 6), wall_s=round(wall, 6), load_s=round(compiled, 4),
                real_time_factor=round(steps*PERIOD/wall, 3),
                step_real_time_factor=round(steps*dt_ns/total, 3),
                step_ms=dict(mean=round(total/steps/1e6, 5), p50=quantile(.5), p95=quantile(.95),
                             p99=quantile(.99), max=round(longest/1e6, 5)),
                over_budget_steps=over, over_budget_pct=round(100 * over/steps, 4),
                histogram_last_bin_100ms=int(hist[-1]),
                below_floor_suspected=below, launch_suspected=launched, escaped_route=lost,
                moved=moved, healthy=healthy, checks=rules, cars=cars,
                passed=bool(healthy and moved and not (below or launched or lost)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=float, default=30.)
    parser.add_argument('--fields', choices=FIELDS, nargs='+', default=['ul1', 'ul3', 'uc'])
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds < .1:
        parser.error('--seconds must be at least 0.1')
    result = dict(started_utc=datetime.now(timezone.utc).isoformat(), os=platform.system(),
                  arch=platform.machine(), mujoco=mj.__version__, seconds_per_field=args.seconds,
                  step_s=PERIOD, fields=args.fields, status='running', runs=[])
    def save():
        if args.output:
            args.output.parent.mkdir(parents=True, exist_ok=True)
            tmp = args.output.with_suffix(args.output.suffix + '.tmp')
            tmp.write_text(json.dumps(result, indent=2, allow_nan=False) + '\n', encoding='utf8')
            tmp.replace(args.output)
    save()
    for field in args.fields:
        print(f'{field}: {args.seconds:g} simulated s', file=sys.stderr, flush=True)
        try:
            row = run(field, args.seconds)
        except Exception as exc:
            row = dict(field=field, passed=False, error=f'{type(exc).__name__}: {exc}')
        result['runs'].append(row)
        save()
    result['passed'] = all(row['passed'] for row in result['runs'])
    result['status'] = 'complete'
    save()
    print(json.dumps(result, indent=2, allow_nan=False))
    return 0 if result['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
