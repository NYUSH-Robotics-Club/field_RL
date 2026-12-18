"""Measure a fresh four-room server on loopback. Run python -m tools.benchmark_rooms.

Print JSON to stdout. Each active room has one manual WebSocket driver. CPU is
server process CPU time / wall time (100% is one core). RSS is resident bytes
at the end of each interval. The separate driver process is excluded.
"""
import argparse
import asyncio
import ctypes
import json
import os
from pathlib import Path
import secrets
import socket
import sys
import tempfile
import time

import aiohttp

from tools.host_info import collect_host

ROOT = Path(__file__).resolve().parents[1]
IDS = ('default', 'two', 'three', 'four')


def usage(pid):
    """Cumulative CPU seconds and current RSS. No psutil or process polling loop."""
    if sys.platform == 'darwin':
        # sys/resource.h rusage_info_v0. Mach ticks on Apple Silicon aren't ns.
        class Usage(ctypes.Structure):
            _fields_ = [('uuid', ctypes.c_uint8 * 16)] + [
                (key, ctypes.c_uint64) for key in ('user', 'system', 'wakeups', 'interrupts',
                                                   'pageins', 'wired', 'rss', 'physical', 'start', 'end')]

        data = Usage()
        scale = (ctypes.c_uint32 * 2)()
        if (ctypes.CDLL(None).mach_timebase_info(ctypes.byref(scale)) or
                ctypes.CDLL('libproc.dylib').proc_pid_rusage(pid, 0, ctypes.byref(data))):
            raise RuntimeError('Cannot measure the server process')
        return (data.user + data.system) * scale[0] / scale[1] / 1e9, data.rss
    # Linux /proc/<pid>/stat fields 14, 15 and 24, after dropping pid and comm.
    fields = Path(f'/proc/{pid}/stat').read_text().rsplit(')', 1)[1].split()
    cpu = (int(fields[11]) + int(fields[12])) / os.sysconf('SC_CLK_TCK')
    return cpu, int(fields[21]) * os.sysconf('SC_PAGE_SIZE')


async def drive(client, params, accepted):
    async with client.ws_connect('/ws', params=params, compress=15) as ws:
        await ws.send_json(dict(type='seat', i=0))
        seq = 0
        while True:
            packet = await ws.receive_json(timeout=5)
            if packet['type'] == 'error' or packet.get('error'):
                raise RuntimeError(packet)
            if packet['type'] == 'state':
                current = packet['cars'][0].get('inputSeq')
                if current is not None:
                    accepted[params['room']] = current
                seq += 1
                await ws.send_json(dict(type='input', f=.25, r=.45, inSeq=seq))


async def measure(client, key, proc, args):
    rows = []
    drivers = []
    accepted = {}
    spec = dict(field=args.field, profile=args.profile)

    async def api(method='GET', path='/api/rooms', *, room=None, data=None, expected=(200, 201)):
        query = dict(key=key)
        if room:
            query['room'] = room
        async with client.request(method, path, params=query, json=data) as response:
            body = await response.json()
            if response.status not in expected:
                raise RuntimeError((method, path, response.status, body))
            return body

    async def ready(room):
        async with asyncio.timeout(30):
            while proc.returncode is None:
                try:
                    state = await api(path='/api/status', room=room, expected=(200, 503))
                    if state.get('error'):
                        raise RuntimeError(state)
                    if state.get('ok'):
                        return
                except aiohttp.ClientConnectionError:
                    pass
                await asyncio.sleep(.05)
            raise RuntimeError('Server exited during startup')

    async def sample(label, count):
        await asyncio.sleep(.6)
        before = await api()
        if (before['count'], before['max_rooms'], before['full']) != (count, 4, count == 4):
            raise RuntimeError(before)
        start_t = {row['id']: row['t'] for row in before['rooms']}
        initial = accepted.copy()
        cpu0, _ = usage(proc.pid)
        start = time.monotonic()
        await asyncio.sleep(args.seconds)
        cpu1, rss = usage(proc.pid)
        elapsed = time.monotonic() - start
        after = await api()
        times = {row['id']: round(row['t'] - start_t[row['id']], 4) for row in after['rooms']}
        inputs = {name: seq - initial.get(name, 0) for name, seq in accepted.items()}
        for i, name in enumerate(IDS[:count]):
            if i < len(drivers):
                if times[name] <= 0 or drivers[i].done() or inputs.get(name, 0) <= 0:
                    raise RuntimeError(f'No active driver in {name}')
            elif times[name] != 0:
                raise RuntimeError(f'Empty room {name} kept running')
        rows.append(dict(phase=label, rooms=count, active=len(drivers),
                         seconds=round(elapsed, 4), cpu_pct=round((cpu1-cpu0)*100/elapsed, 3),
                         rss_bytes=rss, rss_mib=round(rss / 2**20, 3), sim_elapsed_s=times,
                         input_seq_delta=inputs))

    for count, name in enumerate(IDS, 1):
        if name != 'default':
            await api('POST', data=dict(id=name, **spec))
        await ready(name)
        await sample('empty', count)
    denied = await api('POST', data=dict(id='fifth', **spec), expected=(429,))
    async with asyncio.TaskGroup() as group:
        for name in IDS:
            drivers.append(group.create_task(drive(client, dict(room=name, key=key), accepted)))
            await sample('driving', 4)
        for task in drivers:
            task.cancel()
    drivers.clear()
    accepted.clear()
    async with asyncio.timeout(10):
        while any(room['clients'] for room in (await api())['rooms']):
            await asyncio.sleep(.05)
    await sample('disconnected', 4)
    for name in IDS[1:]:
        await api('DELETE', '/api/rooms/' + name)
    await sample('after_delete', 1)
    return dict(**spec, max_rooms=4, overflow=dict(status=429, reason=denied['reason']), samples=rows)


async def run(args):
    with tempfile.TemporaryDirectory() as tmp:
        with socket.socket() as sock:
            sock.bind(('127.0.0.1', 0))
            port = sock.getsockname()[1]
        if port == 8765:
            raise RuntimeError('Reserved room port')
        key = secrets.token_urlsafe(32)
        path = Path(tmp) / 'key'
        path.write_text(key, encoding='ascii')
        proc = await asyncio.create_subprocess_exec(
            sys.executable, 'server.py', '--port', str(port), '--loopback-only', '--lan-key-file',
            str(path), '--recordings', tmp, '--max-rooms', '4', '--field', args.field,
            '--profile', args.profile, cwd=ROOT, stdout=asyncio.subprocess.DEVNULL)
        try:
            async with aiohttp.ClientSession(base_url=f'http://127.0.0.1:{port}') as client:
                report = await measure(client, key, proc, args)
        finally:
            if proc.returncode is None:
                proc.terminate()
                try:
                    await asyncio.wait_for(proc.wait(), timeout=10)
                except TimeoutError:
                    proc.kill()
                    await proc.wait()
    print(json.dumps(dict(host=collect_host(), port=port, **report), indent=2, ensure_ascii=False))


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--field', choices=['ul1', 'ul3', 'uc'], default='ul1')
    cli.add_argument('--profile', choices=['sample', 'heavy', 'sentry', 'cross', 'mixed'], default='sample')
    cli.add_argument('--seconds', type=float, default=3., help='Wall seconds per measurement window')
    args = cli.parse_args()
    if sys.platform not in ('linux', 'darwin') or not 1 <= args.seconds <= 20:
        cli.error('Requires macOS or Linux and 1–20 seconds per window')
    asyncio.run(run(args))
