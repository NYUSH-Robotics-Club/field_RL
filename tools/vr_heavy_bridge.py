"""Forward calibrated RFU input to a Heavy simulation seat. No hardware output."""
import argparse
import asyncio
import contextlib
import json
import logging
import math
import os
from pathlib import Path
import socket
import time
from urllib.parse import urlsplit

import aiohttp


LOG = logging.getLogger(__name__)


def gained(packet, gain=None, mapper=False):
    """Scale RFU translation only. Constant origins cancel on clutch engagement."""
    data = packet.get('data', packet)
    if not isinstance(data, dict) or 'position' not in data or packet.get('topic', 'teleop_target') != 'teleop_target':
        return packet
    if gain is None:
        scale = data.get('scale', .3) if mapper else 1.
        if not isinstance(scale, (float, int)) or not math.isfinite(scale) or scale <= 0:
            raise ValueError('Invalid mapper scale')
        gain = 1./scale
    if gain == 1.:
        return packet
    position = data['position']
    if not isinstance(position, list) or any(type(x) not in (float, int) for x in position):
        return packet  # Server rejects malformed tracking and enters hold.
    payload = dict(data, position=[x*gain for x in position])
    return dict(packet, data=payload) if 'data' in packet else payload


def replay_packet(record, wall, monotonic):
    """Rebase both clocks, preserving recorded publisher-to-recorder latency."""
    data = record['data']
    delay = record['received_unix'] - data['timestamp']
    return dict(record, data=dict(data, receive_age_ms=max(0., delay*1000), timestamp=wall-delay,
                                  host_published_unix_ns=round((wall-delay)*1e9),
                                  host_received_monotonic_ns=round((monotonic-delay)*1e9)))


def mapper_packet(packet, elapsed_ms):
    # The mapper may run on a different host. Its measured source age
    # includes tracking delay. Conservatively add the entire HTTP round trip.
    age = packet.get('receive_age_ms')
    if type(age) not in (float, int) or not math.isfinite(age) or age < 0:
        return packet
    stamp = time.time()-(age+elapsed_ms)/1000
    return dict(packet, receive_age_ms=age+elapsed_ms, timestamp=stamp,
                host_published_unix_ns=round(stamp*1e9))


async def packets(args, source):
    if args.replay:
        first = None
        with args.replay.open(encoding='utf8') as stream:
            for line in stream:
                record = json.loads(line)
                if record.get("topic") != "teleop_target":
                    continue
                if first is None:
                    first = record['received_unix']
                    start, wall = time.monotonic(), time.time()
                offset = record['received_unix']-first
                await asyncio.sleep(max(0., start+offset-time.monotonic()))
                yield replay_packet(record, wall+offset, start+offset)
    elif args.udp:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.setblocking(False)
            sock.bind(('127.0.0.1', args.udp))
            while True:
                yield json.loads(await asyncio.get_running_loop().sock_recv(sock, 8192))
    elif args.ws:
        async with source.ws_connect(args.ws, max_msg_size=8192) as upstream:
            async for frame in upstream:
                if frame.type == aiohttp.WSMsgType.TEXT:
                    yield frame.json()
            raise ConnectionError('Upstream disconnected')
    elif args.mapper:
        last = None
        while True:
            started = time.monotonic()
            async with source.get(args.mapper, timeout=aiohttp.ClientTimeout(total=2.)) as response:
                response.raise_for_status()
                packet = await response.json()
            if last is None and packet.get('orientation') is False:
                LOG.warning('Mapper orientation disabled. Enable it upstream or use --zmq.')
            sample = packet['count'], packet.get('following'), packet.get('gate_open')
            if sample != last:
                last = sample
                yield mapper_packet(packet, (time.monotonic()-started)*1000) if args.mapper_clock else packet
            await asyncio.sleep(.012)
    else:
        import zmq.asyncio  # Optional, only for the tracker hub.
        with zmq.asyncio.Context() as ctx, ctx.socket(zmq.SUB) as sub:
            sub.setsockopt(zmq.LINGER, 0)
            sub.setsockopt(zmq.RCVHWM, 4)
            sub.setsockopt(zmq.SUBSCRIBE, b'teleop_target')
            sub.connect(args.zmq)
            while True:
                topic, payload = await sub.recv_multipart()
                if topic == b'teleop_target':
                    packet = json.loads(payload)
                    packet['receive_age_ms'] = (time.monotonic_ns()-packet['host_received_monotonic_ns'])/1e6
                    yield packet


class Status:
    def __init__(self):
        self.next_log = 0.

    def warn(self, message):
        now = time.monotonic()
        if now >= self.next_log:
            LOG.warning('%s', message)
            self.next_log = now+2.


async def monitor(ws, seat, driver, ready, status=None, companion=None):
    status = status or Status()
    async for frame in ws:
        if frame.type != aiohttp.WSMsgType.TEXT:
            break
        msg = frame.json()
        if msg['type'] == 'error':
            reason = msg['message']
            if reason == '该驾驶席已有人':
                raise ConnectionError(reason)
            if reason in ('请求无效', '无效驾驶席'):
                raise ValueError(reason)
            status.warn(reason)
            continue
        if msg['type'] != 'state' or not msg.get('ready'):
            continue
        cars = msg['cars']
        if not 0 <= seat < len(cars) or not cars[seat].get('drive', {}).get('arm'):
            raise ValueError('Select a CAD Heavy seat')
        owner, arm = cars[seat]['driver'], cars[seat]['drive']['arm']
        if companion is not None:
            if owner and arm.get('control_mode') == 'vr_arm':
                if ready.is_set() and companion['driver'] != owner:
                    raise ConnectionError('Heavy driver changed')
                companion.update(seat=seat, driver=owner)
                ready.set()
            elif ready.is_set():
                raise ConnectionError('Heavy VR control ended')
        elif owner == driver:
            if arm.get('control_mode') == 'kb_mouse':
                if not ready.is_set() and not arm.get('drive_locked'):
                    await ws.send_json(dict(type='heavy_control_mode', mode='vr_arm'))
            else:
                ready.set()
        elif ready.is_set():
            raise ConnectionError('Driver seat changed')
    raise ConnectionError('Simulation disconnected')


async def run(args):
    url = urlsplit(args.url)
    if url.scheme not in ('http', 'https') or not url.hostname or url.username or url.query or url.fragment:
        raise ValueError('Provide the HTTP(S) origin and set RM_ROOM_KEY separately')
    origin = f'{url.scheme}://{url.netloc}'
    query = dict(room=args.room, key=os.getenv('RM_ROOM_KEY', ''))
    timeout = aiohttp.ClientTimeout(sock_connect=5.)
    async with aiohttp.ClientSession(timeout=timeout) as client, aiohttp.ClientSession(timeout=timeout) as source:
        delay, status = .25, Status()
        while True:
            ready = asyncio.Event()
            try:
                await stream(args, origin, query, client, source, ready, status)
                return
            except* (aiohttp.ClientError, OSError) as failures:
                # Never restart a partially delivered recording. Do not log
                # exception URLs, which may include the room key.
                cause = failures.exceptions[0]
                if (args.replay and ready.is_set() or
                        isinstance(cause, aiohttp.ClientResponseError) and cause.status in (401, 403, 404)):
                    raise
                if ready.is_set():
                    delay = .25
                status.warn(f'{type(cause).__name__}: retrying seat {args.seat} in {delay:g}s')
            await asyncio.sleep(delay)
            delay = min(5., delay*2)


async def stream(args, origin, query, client, source, ready, status):
    async with client.ws_connect(origin+'/ws', params=query, origin=origin, heartbeat=10.) as ws:
        frame = await asyncio.wait_for(ws.receive(), 10.)
        if frame.type != aiohttp.WSMsgType.TEXT:
            raise ConnectionError('Missing hello')
        hello = frame.json()
        driver = hello['id']
        auth = {'X-Debugger-Id': driver, 'X-Debugger-Token': hello['debugToken']}

        # A keyed room can delegate arm-only input without changing the
        # browser seat owner. A standalone bridge owns a free seat itself.
        companion = {} if hello.get('heavyCompanion') and not getattr(args, 'standalone', False) else None

        async def send(packet):
            msg = dict(packet, type='vr_arm')
            if companion is not None:
                msg.update(companion)
            if args.http:
                async with client.post(origin+'/api/vr-arm', params=query, headers=auth,
                                       json=msg, allow_redirects=False, timeout=2.) as response:
                    if response.status in (400, 409, 503):
                        status.warn((await response.json())['reason'])
                    else:
                        response.raise_for_status()
            else:
                await ws.send_json(msg)

        async with asyncio.TaskGroup() as group:
            reader = group.create_task(monitor(ws, args.seat, driver, ready, status, companion))
            if companion is None:
                await ws.send_json(dict(type='seat', i=args.seat))
                await asyncio.wait_for(ready.wait(), 10.)
            else:
                await ready.wait()
            try:
                async for packet in packets(args, source):
                    await send(gained(packet, args.gain, bool(args.mapper)))
            finally:
                if not ws.closed:
                    with contextlib.suppress(aiohttp.ClientError, OSError, TimeoutError):
                        await asyncio.wait_for(send(dict(enabled=False)), .5)
                reader.cancel()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--url', default='http://127.0.0.1:8765')
    parser.add_argument('--room', default='default')
    parser.add_argument('--seat', type=int, required=True)
    parser.add_argument('--standalone', action='store_true', help='Claim a free seat instead of following a browser driver')
    parser.add_argument('--http', action='store_true', help='POST with live WS driver token')
    parser.add_argument('--gain', type=float, help='RFU multiplier (default 1, mapper 1/scale)')
    parser.add_argument('--mapper-clock', action='store_true',
                        help='Rebase mapper timestamps from receive_age_ms on the bridge host')
    group = parser.add_mutually_exclusive_group()
    group.add_argument('--replay', type=Path, help='Stage 2 JSONL, original timing')
    group.add_argument('--mapper', help='virtual gripper HTTP /api/state URL')
    group.add_argument('--ws', help='upstream JSON websocket URL')
    group.add_argument('--udp', type=int, help='loopback JSON datagram port')
    group.add_argument('--zmq', help='local tracker hub, e.g. tcp://127.0.0.1:8130 (requires pyzmq)')
    args = parser.parse_args()
    if not any((args.udp, args.mapper, args.zmq, args.ws, args.replay)):
        args.zmq = 'tcp://127.0.0.1:8130'
    if args.zmq:
        try:
            import zmq.asyncio
        except ImportError:
            parser.error('Install pyzmq for direct tracking or select --mapper, --ws, --udp or --replay')
    if args.gain is not None and not (math.isfinite(args.gain) and args.gain > 0):
        parser.error('--gain must be finite and positive')
    try:
        asyncio.run(run(args))
    except KeyboardInterrupt:
        pass
    except (aiohttp.ClientError, ExceptionGroup, OSError, ValueError) as exc:
        # aiohttp exception URLs can contain the room key.
        cause = exc.exceptions[0] if isinstance(exc, ExceptionGroup) else exc
        parser.error(str(cause) if type(cause) == ValueError else type(cause).__name__)


if __name__ == '__main__':
    main()
