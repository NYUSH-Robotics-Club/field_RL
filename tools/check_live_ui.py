"""Run the entire Node test suite, including Chrome, on disposable loopback rooms."""
import asyncio
from contextlib import AsyncExitStack
import os
from pathlib import Path
import sys
import tempfile

from aiohttp import web

from arena.session import Room
from server import application


async def main():
    env = os.environ.copy()
    env.setdefault('CHROME_CHANNEL', 'chrome')
    env.setdefault('OPERATOR_PYTHON', sys.executable)
    with tempfile.TemporaryDirectory() as folder:
        async with AsyncExitStack() as stack:
            for key, profile in [('SENTRY_URL', 'sentry'), ('MIXED_URL', 'mixed'), ('ODIN1_URL', 'sample')]:
                room = Room('ul3', Path(folder) / profile, profile=profile)
                runner = web.AppRunner(application(room), access_log=None)
                await runner.setup()
                stack.push_async_callback(runner.cleanup)
                await web.TCPSite(runner, '127.0.0.1', 0).start()
                env[key] = f'http://127.0.0.1:{runner.addresses[0][1]}'
                async with asyncio.timeout(30):
                    while room.loading or room.pending:
                        await asyncio.sleep(.05)
                if room.fault:
                    raise RuntimeError(room.fault)
            tests = sorted(Path('tests').glob('*.mjs'))
            proc = await asyncio.create_subprocess_exec(env.get('NODE', 'node'), '--test', *tests, env=env)
            return await proc.wait()


if __name__ == '__main__':
    raise SystemExit(asyncio.run(main()))
