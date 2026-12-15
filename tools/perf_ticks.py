"""Five seconds of UL3 mixed simulation per mode. Run with -m tools.perf_ticks."""
from collections import defaultdict
from contextlib import ExitStack
import json
import tempfile
import threading
from time import perf_counter
from unittest.mock import patch

import mujoco as mj
import numpy as np

from arena import armor_vision
from arena.lidar import Scanner
from arena.nav_grid import GroundMap
from arena.session import Room
from OpenGL import GL


TICKS = 2500


class TimedRoom(Room):
    """Keep the real wall clock, splitting catch-up batches for tick timing."""

    def __init__(self, folder, mode):
        self.mode = mode
        self.published = []
        self.samples = defaultdict(list)
        self.gl = {}
        super().__init__('ul3', folder, profile='mixed')

    def load(self):
        super().load()

        def send(op, **kwargs):
            self.command('driver', dict(type=op, **kwargs), perf_counter())

        send('_join')
        send('seat', i=0)
        if self.mode != 'manual':
            send('navigation', seat=0, enabled=True, mode='autonomous')
        if self.mode == 'operator':
            send('armorVision', seat=0, enabled=True)
        self.start = perf_counter()

    def advance(self, now, steps):
        for _ in range(steps):
            tick = self.world.tick
            if tick % 20 == 0:
                self.command('driver', dict(type='input', f=int(self.mode == 'manual')), now)
            start = perf_counter()
            super().advance(now, 1)
            self.end = perf_counter()
            self.samples['tick'].append((self.end-start)*1000)
            if self.world.tick != tick+1 or (self.mode != 'manual' and not self.navigation.driver):
                raise RuntimeError('Unexpected pause or loss of navigation')
            if self.world.tick == TICKS:
                self.stop.set()
                return

    def publish(self):
        super().publish()
        if self.members:
            self.published.append(perf_counter())

    def fail(self, message):
        self.stop.set()
        super().fail(message)

    def watch(self, stack, owner, name):
        original = getattr(owner, name)

        def timed(*args, **kwargs):
            start = perf_counter()
            result = original(*args, **kwargs)
            self.samples[name].append((perf_counter()-start)*1000)
            if name == '__init__' and not self.gl:
                self.gl = dict(vendor=GL.glGetString(GL.GL_VENDOR).decode(),
                               renderer=GL.glGetString(GL.GL_RENDERER).decode())
            return result

        stack.enter_context(patch.object(owner, name, timed))

    def measure(self):
        with ExitStack() as stack:
            for owner, name in [(mj.Renderer, '__init__'), (mj.Renderer, 'render'),
                                (mj.Renderer, 'update_scene'), (armor_vision, 'find_lightbars'),
                                (GroundMap, 'update'), (Scanner, 'scan_local')]:
                self.watch(stack, owner, name)
            worker = threading.Thread(target=self.run, name='physics')
            worker.start()
            worker.join()
        if self.fault or len(self.samples['tick']) != TICKS:
            raise RuntimeError(self.fault or 'Incomplete run')
        if self.mode != 'manual' and not self.samples['render']:
            raise RuntimeError('No camera renders')
        elapsed = self.end-self.start
        self.samples['publish_interval'] = np.diff(self.published)*1000
        timings = {name: dict(n=len(ms), mean=round(float(np.mean(ms)), 3),
                              p95=round(float(np.percentile(ms, 95)), 3), max=round(float(max(ms)), 3))
                   for name, ms in self.samples.items()}
        return dict(mode=self.mode, gl=self.gl, hz=round(TICKS/elapsed, 2),
                    publish_hz=round(len(self.published)/elapsed, 2),
                    ticks_over_15ms=sum(ms > 15 for ms in self.samples['tick']), ms=timings)


if __name__ == '__main__':
    for mode in ('manual', 'auto', 'operator'):
        with tempfile.TemporaryDirectory() as folder:
            print(json.dumps(TimedRoom(folder, mode).measure()), flush=True)
