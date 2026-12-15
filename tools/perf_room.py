"""Time a real single-player room on a fresh loopback port. Run with -m tools.perf_room."""
import argparse
import asyncio
from collections import defaultdict
from contextlib import ExitStack
from hashlib import sha256
import json
from pathlib import Path
import tempfile
import threading
import time
from unittest.mock import patch

import aiohttp
from aiohttp import web
import mujoco as mj
import numpy as np

from arena import armor_vision as vision
from arena.cart import Cart
from arena.cross import CrossCart
from arena.cross_referee import Referee
from arena.lidar import Scanner
from arena.nav_grid import GroundMap
from arena.nav_session import NavigationSlot
from arena.sentry import SentryCart
from arena.session import Room
from arena.world import World
from server import application


def instrument(stack, samples):
    """Inclusive elapsed and thread CPU. Include worker calls for batched rays."""
    def watch(owner, name, label):
        original = getattr(owner, name)

        def timed(*args, **kwargs):
            if name != 'mj_multiRay' and threading.current_thread().name != 'physics':
                return original(*args, **kwargs)
            start = time.perf_counter_ns()
            cpu = time.thread_time_ns()
            try:
                return original(*args, **kwargs)
            finally:
                samples[label].append((time.perf_counter_ns() - start, time.thread_time_ns() - cpu))
        stack.enter_context(patch.object(owner, name, timed))

    for owner, names in [
        (Room, 'advance publish'), (World, 'step frame'), (NavigationSlot, 'step'),
        (Scanner, 'scan_local'), (GroundMap, 'update'), (Referee, 'scan'),
        (vision.ArmorVisionSystem, 'update _detect_in_frame'), (vision.Pinhole, 'render'),
        (vision.ArmorKalmanTracker, 'update state_at'),
        (mj, 'mj_step mj_step1 mj_step2 mj_kinematics mj_ray mj_multiRay'), (json, 'dumps'),
    ]:
        for name in names.split():
            watch(owner, name, owner.__name__ + '.' + name)
    for cls in (Cart, CrossCart, SentryCart):
        watch(cls, 'armor_world', 'armor_world')


async def measure(url, profile, mode, seconds, samples):
    async with aiohttp.ClientSession() as client, client.ws_connect(url + '/ws') as ws:
        async def state():
            while True:
                msg = await ws.receive(timeout=10)
                p = json.loads(msg.data)
                if p['type'] == 'error' or p.get('error'):
                    raise RuntimeError(p)
                if p['type'] == 'state' and p['ready'] and not p['loading']:
                    return p, len(msg.data.encode())

        await state()
        await ws.send_json(dict(type='seat', i=0))
        if mode == 'auto':
            await ws.send_json(dict(type='navigation', enabled=True, seat=0,
                                    mode='auto' if profile == 'sample' else 'autonomous'))
        warmup = last = time.monotonic()
        first = None
        next_input = warmup
        manual = mode == 'manual'
        while True:
            if last >= next_input:
                await ws.send_json(dict(type='input', f=int(manual), feed=manual, fire=manual))
                next_input = last + .04
            p, size = await state()
            last = time.monotonic()
            if last - warmup < 2:
                continue
            if mode == 'auto' and not p['navigation']['enabled']:
                raise RuntimeError('lost navigation lease')
            if first is None:
                first = last
                t0 = p['t']
                cpu = time.process_time()
                sizes, gaps, rates = [], [], []
                samples.clear()
            else:
                sizes.append(size)
                gaps.append((last - prev) * 1000)
                rates.append(p['hz'])
                if last - first >= seconds:
                    break
            prev = last
        elapsed = last - first
        cpu = time.process_time() - cpu
        ticks = round((p['t'] - t0) * 500)
        if not ticks:
            raise RuntimeError('no simulation progress')
        phases = {}
        for name, values in tuple(samples.items()):
            wall, thread = np.array(values).T / 1e6
            phases[name] = dict(n=len(wall), ms=wall.mean(), p95=np.percentile(wall, 95),
                                ms_tick=wall.sum()/ticks, ms_sec=wall.sum()/elapsed,
                                thread_pct=thread.sum()/elapsed/10)
        return dict(profile=profile, mode=mode, seconds=elapsed, ticks=ticks, hz=ticks/elapsed,
                    reported_hz=np.mean(rates), rtf=ticks/elapsed/500, cpu_pct=100*cpu/elapsed,
                    msg_s=len(sizes)/elapsed, bytes_msg=np.mean(sizes), KB_s=sum(sizes)/elapsed/1000,
                    gap_ms=np.percentile(gaps, [50, 95, 99]).tolist(), phases=phases)


async def run(args, profile, mode):
    with tempfile.TemporaryDirectory() as folder, ExitStack() as stack:
        samples = defaultdict(list)
        if not args.browser:
            instrument(stack, samples)
        room = Room('ul3', Path(folder), profile=profile)
        runner = web.AppRunner(application(room), access_log=None)
        await runner.setup()
        try:
            await web.TCPSite(runner, '127.0.0.1', 0).start()
            url = 'http://127.0.0.1:' + str(runner.addresses[0][1])
            if args.browser:
                proc = await asyncio.create_subprocess_exec(
                    'node', 'tools/perf_browser.mjs', url, profile, args.browser, str(args.seconds))
                if await proc.wait():
                    raise RuntimeError('Chrome probe failed')
            else:
                result = await measure(url, profile, mode, args.seconds, samples)
                result['bodies'] = room.world.model.nbody
                result['free_joints'] = int((room.world.model.jnt_type == mj.mjtJoint.mjJNT_FREE).sum())
                print(json.dumps(result), flush=True)
        finally:
            await runner.cleanup()


def digest(profile):
    """Fixed input timeline for byte-level A/B checks, independent of host speed."""
    with tempfile.TemporaryDirectory() as folder:
        room = Room('ul3', folder, profile=profile)
        room.load()
        try:
            room.command('driver', dict(type='_join'), 0.)
            room.command('driver', dict(type='seat', i=0), 0.)
            h = sha256()
            for tick in range(1500):
                now = tick / 500
                if tick % 20 == 0:
                    moving = 100 <= tick < 400
                    room.command('driver', dict(type='input', f=int(moving), feed=moving, fire=moving), now)
                if tick == 500:
                    mode = 'auto' if profile == 'sample' else 'autonomous'
                    room.command('driver', dict(type='navigation', seat=0, enabled=True, mode=mode), now)
                room.advance(now, 1)
                h.update(room.world.data.qpos.tobytes())
                h.update(room.world.data.qvel.tobytes())
                room.publish()
                h.update(room.packet.encode())
            if room.world.tick != 1500 or not room.navigation.driver:
                raise RuntimeError('incomplete reference run')
            print(profile, h.hexdigest(), flush=True)
        finally:
            room.close_vision()


async def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--profiles', nargs='+', choices=['mixed', 'sentry', 'sample'])
    cli.add_argument('--seconds', type=float, default=6)
    mode_group = cli.add_mutually_exclusive_group()
    mode_group.add_argument('--modes', nargs='+', choices=['idle', 'manual', 'auto'])
    mode_group.add_argument('--browser', choices=['headed', 'headless'])
    mode_group.add_argument('--digest', action='store_true', help=digest.__doc__)
    args = cli.parse_args()
    profiles = args.profiles or (['mixed'] if args.browser else ['mixed', 'sentry', 'sample'])
    if args.browser and 'sample' in profiles:
        cli.error('the browser sequence requires a Sentry in seat 0')
    for profile in profiles:
        if args.digest:
            digest(profile)
            continue
        modes = args.modes or ['idle', 'manual', 'auto']
        for mode in (['chrome'] if args.browser else modes):
            await run(args, profile, mode)


if __name__ == '__main__':
    asyncio.run(main())
