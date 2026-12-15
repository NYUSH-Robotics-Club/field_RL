"""Measure control-frame RTT on a read-only render feed, without joining a room."""
import argparse
import asyncio
import json
import time

import aiohttp
import numpy as np


async def probe(client, host):
    samples = []
    async with client.ws_connect(f'http://{host}/render', autoping=False) as ws:
        for i in range(24):
            payload = str(i).encode()
            start = time.monotonic()
            await ws.ping(payload)
            async with asyncio.timeout(3):
                while True:
                    msg = await ws.receive()
                    if msg.type == aiohttp.WSMsgType.PONG and msg.data == payload:
                        break
                    if msg.type == aiohttp.WSMsgType.PING:
                        await ws.pong(msg.data)
                    elif msg.type != aiohttp.WSMsgType.TEXT:
                        raise RuntimeError(f'Unexpected WS message type {msg.type}')
            samples.append((time.monotonic() - start)*1000)
            await asyncio.sleep(.13)
    print(json.dumps(dict(host=host, samples_ms=samples, mean_ms=np.mean(samples),
                          median_ms=np.median(samples), p95_ms=sorted(samples)[-2])))


async def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('hosts', nargs='+', metavar='HOST:PORT')
    async with aiohttp.ClientSession() as client:
        for host in cli.parse_args().hosts:
            await probe(client, host)


if __name__ == '__main__':
    asyncio.run(main())
