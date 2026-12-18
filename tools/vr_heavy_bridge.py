"""Forward calibrated RFU input to a Heavy simulation seat. No hardware output."""
import argparse
import asyncio
import contextlib
import json
import os
from pathlib import Path
import socket
import time
from urllib.parse import urlsplit

import aiohttp


def replay_packet(record, wall, monotonic):
    """Rebase both clocks, preserving recorded publisher-to-recorder latency."""
    data = record['data']
    delay = record['received_unix'] - data['timestamp']
    return dict(record, data=dict(data, receive_age_ms=max(0., delay*1000), timestamp=wall-delay,
                                  host_published_unix_ns=round((wall-delay)*1e9),
                                  host_received_monotonic_ns=round((monotonic-delay)*1e9)))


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
                yield frame.json()
    elif args.mapper:
        last = None
        while True:
            async with source.get(args.mapper) as response:
                response.raise_for_status()
                packet = await response.json()
            if packet['count'] != last:
                last = packet['count']
                yield packet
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


async def monitor(ws, seat, driver, ready):
    async for frame in ws:
        msg = frame.json()
        if msg['type'] == 'error':
            raise ValueError(msg['message'])
        if msg['type'] != 'state' or not msg.get('ready'):
            continue
        cars = msg['cars']
        if not 0 <= seat < len(cars) or not cars[seat].get('drive', {}).get('arm'):
            raise ValueError('Select a CAD Heavy seat')
        if cars[seat]['driver'] == driver:
            ready.set()
        elif ready.is_set():
            raise ValueError('Driver seat changed')
    raise ValueError('Simulation disconnected')


async def run(args):
    url = urlsplit(args.url)
    if url.scheme not in ('http', 'https') or not url.hostname or url.username or url.query or url.fragment:
        raise ValueError('Provide the HTTP(S) origin and set RM_ROOM_KEY separately')
    origin = f'{url.scheme}://{url.netloc}'
    query = dict(room=args.room, key=os.getenv('RM_ROOM_KEY', ''))
    async with aiohttp.ClientSession() as client, aiohttp.ClientSession() as source:
        async with client.ws_connect(origin+'/ws', params=query, origin=origin) as ws:
            hello = await ws.receive_json()
            driver = hello['id']
            auth = {'X-Debugger-Id': driver, 'X-Debugger-Token': hello['debugToken']}

            async def send(packet):
                msg = dict(packet, type='vr_arm')
                if args.http:
                    async with client.post(origin+'/api/vr-arm', params=query, headers=auth,
                                           json=msg, allow_redirects=False) as response:
                        if response.status != 200:
                            raise ValueError((await response.json())['reason'])
                else:
                    await ws.send_json(msg)

            ready = asyncio.Event()
            async with asyncio.TaskGroup() as group:
                reader = group.create_task(monitor(ws, args.seat, driver, ready))
                await ws.send_json(dict(type='seat', i=args.seat))
                await asyncio.wait_for(ready.wait(), 10.)
                try:
                    async for packet in packets(args, source):
                        await send(packet)
                finally:
                    if not ws.closed:
                        with contextlib.suppress(aiohttp.ClientError):
                            await send(dict(enabled=False))
                    reader.cancel()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--url', default='http://127.0.0.1:8765')
    parser.add_argument('--room', default='default')
    parser.add_argument('--seat', type=int, required=True)
    parser.add_argument('--http', action='store_true', help='POST with live WS driver token')
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument('--replay', type=Path, help='Stage 2 JSONL, original timing')
    group.add_argument('--mapper', help='virtual gripper HTTP /api/state URL')
    group.add_argument('--ws', help='upstream JSON websocket URL')
    group.add_argument('--udp', type=int, help='loopback JSON datagram port')
    group.add_argument('--zmq', help='local tracker hub, e.g. tcp://127.0.0.1:8130 (requires pyzmq)')
    try:
        asyncio.run(run(parser.parse_args()))
    except KeyboardInterrupt:
        pass
    except (aiohttp.ClientError, ExceptionGroup, OSError, ValueError) as exc:
        # aiohttp exception URLs can contain the room key.
        cause = exc.exceptions[0] if isinstance(exc, ExceptionGroup) else exc
        parser.error(str(cause) if type(cause) == ValueError else type(cause).__name__)


if __name__ == '__main__':
    main()
