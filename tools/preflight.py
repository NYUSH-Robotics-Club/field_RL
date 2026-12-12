"""Hardware smoke tests for one MuJoCo world and one 1080p view."""
import argparse
from collections import deque
from datetime import datetime, timezone
import json
import os
from threading import Thread
from time import perf_counter_ns, sleep

from host_info import collect_host
from scene import PROJECT, REVISION, STEP, make_model, mj, np, reference, rolling

STEPS = 1500


def measure_physics(model):
    data = rolling(model)
    times = []
    start = data.qpos[::15].copy()
    for _ in range(STEPS):
        before = perf_counter_ns()
        mj.mj_step(model, data)
        times.append((perf_counter_ns() - before) / 1e6)
    if any(w.number for w in data.warning) or not np.isfinite(data.qpos).all():
        raise RuntimeError("MuJoCo warning or non-finite pose")
    distance = np.abs(data.qpos[::15] - start)
    if np.min(distance) < 1 or not data.ncon:
        raise RuntimeError("Rolling/contact check failed")
    avg = float(np.mean(times))
    return dict(mean_ms=round(avg, 4), p99_ms=round(float(np.percentile(times, 99)), 4),
                realtime_factor=round(1000 * STEP / avg, 2),
                min_travel_m=round(float(distance.min()), 2), steps=STEPS)


def measure_view(model):
    from OpenGL import GL
    data = rolling(model)
    display = mj.MjData(model)
    poses = deque([data.qpos.copy()], maxlen=1)
    options = mj.MjvOption()
    options.geomgroup[3] = 0
    lag = []
    frame_times = []
    period = round(STEP * 1e9)

    def simulate():
        for i in range(STEPS):
            wait = start + period * i - perf_counter_ns()
            if wait > 0:
                sleep(wait / 1e9)
            mj.mj_step(model, data)
            if i % 4 == 0:
                poses.append(data.qpos.copy())
            lag.append((perf_counter_ns() - start - period * (i + 1)) / 1e6)

    with mj.Renderer(model, width=1920, height=1080, max_geom=model.ngeom+128) as renderer:
        def render():
            display.qpos[:] = poses[-1]
            mj.mj_forward(model, display)
            renderer.update_scene(display, camera="cartcam", scene_option=options)
            renderer.scene.flags[mj.mjtRndFlag.mjRND_SHADOW] = 0
            return renderer.render()

        for _ in range(15):
            frame = render()
        if np.std(frame) < 1:
            raise RuntimeError("Empty camera image")
        gpu = (GL.glGetString(GL.GL_RENDERER) or b"unknown").decode(errors="replace")
        worker = Thread(target=simulate)
        start = perf_counter_ns()
        worker.start()
        try:
            while worker.is_alive():
                before = perf_counter_ns()
                render()
                frame_times.append((perf_counter_ns() - before) / 1e6)
        finally:
            worker.join()
    if len(lag) != STEPS or not frame_times:
        raise RuntimeError("Incomplete timed run")
    return dict(gl_renderer=gpu, rtx4060_active="4060" in gpu and "NVIDIA" in gpu.upper(),
                fps=round(1000/float(np.mean(frame_times)), 1),
                frame_p95_ms=round(float(np.percentile(frame_times, 95)), 2),
                physics_late_pct=round(float(np.mean(np.array(lag) > 0))*100, 2),
                physics_elapsed_s=round(STEPS * STEP + lag[-1]/1000, 4))


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--uc", action="store_true", help="Fetch the pinned third-party UC geometry")
    cli.add_argument("--physics-only", action="store_true", help="Do not create a graphics context")
    cli.add_argument("--cars", type=int, choices=(1, 6, 10, 12), default=[1, 6, 10], nargs="+")
    args = cli.parse_args()
    host = collect_host()
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
    mode = "uc-reference" if args.uc else "flat"
    path = PROJECT / "results" / f"{host['os']}-{mode}-{stamp}.json"
    path.parent.mkdir(exist_ok=True)
    report = dict(host=host, utc=stamp, scene=mode, source_commit=REVISION if args.uc else None,
                  mujoco=mj.__version__, step_ms=STEP*1000, resolution=None if args.physics_only else [1920,1080],
                  requested_cars=args.cars, runs=[], status="incomplete")

    def save():
        path.write_text(json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False), encoding="utf-8")

    print("Local report:", path, flush=True)
    save()
    if not args.physics_only and host["os"] == "Linux" and not any(
            os.environ.get(k) for k in ("DISPLAY", "WAYLAND_DISPLAY", "MUJOCO_GL")):
        print("No desktop. Run with --physics-only or from a graphical session.")
        return 2
    assets = reference() if args.uc else None
    for count in args.cars:
        print(f"{mode}, {count} cart(s)...", flush=True)
        model = make_model(count, assets)
        run = dict(cars=count, geoms=model.ngeom, physics=measure_physics(model))
        report["runs"].append(run)
        save()
        if not args.physics_only:
            run["view"] = measure_view(model)
            if host["nvidia_gpus"] and not run["view"]["rtx4060_active"]:
                print("NOTE: OpenGL did not report an active NVIDIA RTX 4060.")
        print(json.dumps(run, ensure_ascii=True), flush=True)
        save()
        del model
    report["status"] = "complete"
    save()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
