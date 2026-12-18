"""Room lifecycle on the aiohttp event loop. One physics owner per room."""
import asyncio
import contextlib
import json
import math
import queue
import re
import secrets
import threading
import time

from .debug_lock import DebugLocks
from .feeds import Feeds
from .session import Room
from .terrain import spawns
from .world import FIELDS, lineup


class RoomLimit(ValueError):
    pass


class RoomSlot:
    def __init__(self, name, room, locks):
        room.room_id = self.id = name
        room.debug_locks = locks
        self.room = room
        self.feeds = Feeds(room)
        self.clients = {}
        self.connected = asyncio.Event()
        self.actors = {}
        self.engine = threading.Thread(target=room.run, daemon=True, name='physics-' + name)
        self.last_active = time.monotonic()
        self.closing = False
        self.updates = None
        self.flash_gate = asyncio.Semaphore(2)
        self.rollback_gate = asyncio.Semaphore(1)

    @property
    def empty(self):
        return not (self.clients or self.feeds.readers or self.room.navigation.driver)

    def status(self):
        packet = json.loads(self.room.packet)
        idle = self.empty
        return dict(id=self.id, field=packet['field'], profile=packet['profile'],
                    clients=len(self.clients), cars=len(packet['cars']),
                    paused=packet['paused'] or (self.id != 'default' and idle),
                    t=packet['t'], idle_s=round(time.monotonic()-self.last_active, 2) if idle else 0.,
                    loading=packet['loading'], hz=packet['hz'])

    async def close_sockets(self):
        sockets = [ws for ws, _ in self.clients.values()] + list(self.feeds.readers)
        if sockets:
            await asyncio.gather(*(asyncio.wait_for(ws.close(code=1001), 1) for ws in sockets),
                                 return_exceptions=True)

    async def shutdown(self):
        self.closing = True
        await self.close_sockets()
        for actor in self.actors.values():
            self.room.debug_locks.disconnect(actor)
        self.room.stop.set()
        # Wake an idle room blocked in Queue.get. A full queue is already awake.
        with contextlib.suppress(queue.Full):
            self.room.queue.put_nowait((None, {'type': '_stop'}, time.monotonic()))
        self.updates.cancel()
        await asyncio.gather(self.updates, return_exceptions=True)
        await asyncio.to_thread(self.engine.join)
        while not self.room.queue.empty():
            _, job, _ = self.room.queue.get_nowait()
            if job.get('type') == '_flash':
                job['result'].cancel()
        self.feeds.sampler.cache_clear()
        if self.id != 'default':
            # Drop scanner and model references even if a closing HTTP handler
            # still retains the slot. GL contexts were closed by Room.run.
            self.room.navigation.sensors = self.room.navigation.tracker = None
            self.room.navigation.round = self.room.world = None
            self.room.archive = None


class RoomManager:
    def __init__(self, max_rooms=4, *, lock_ttl=120, idle_timeout=0):
        if type(max_rooms) is not int or not 1 <= max_rooms <= 16:
            raise ValueError('房间数上限须为 1 到 16 的整数')
        if not math.isfinite(idle_timeout) or idle_timeout < 0:
            raise ValueError('空闲回收时间无效')
        self.max_rooms = max_rooms
        self.idle_timeout = idle_timeout
        self.locks = DebugLocks(lock_ttl)
        self.slots = {}
        self.gate = asyncio.Lock()
        self.closing = False

    def start(self, default, notifier):
        self.notifier = notifier
        self._start('default', default)

    def _start(self, name, room):
        slot = self.slots[name] = RoomSlot(name, room, self.locks)
        slot.engine.start()
        slot.updates = asyncio.create_task(self.notifier(slot))
        return slot

    def status(self):
        rooms = [slot.status() for slot in self.slots.values()]
        return dict(rooms=rooms, count=len(rooms), max_rooms=self.max_rooms,
                    full=len(rooms) >= self.max_rooms)

    async def create(self, raw):
        async with self.gate:
            if self.closing:
                raise ValueError('服务正在关闭')
            count = len(self.slots)
            if count >= self.max_rooms:
                raise RoomLimit(f'已达到房间数上限 ({count}/{self.max_rooms})，请加入现有房间或关闭空闲房间')
            if raw.keys() - {'id', 'field', 'profile', 'seatProfiles'}:
                raise ValueError('未知房间参数')
            name = raw.get('id', 'room-' + secrets.token_hex(4))
            if type(name) is not str or not re.fullmatch('[A-Za-z0-9][A-Za-z0-9_-]{0,31}', name):
                raise ValueError('房间 ID 需为 1 至 32 位字母、数字、短横线或下划线，首位为字母或数字')
            if name in self.slots:
                raise ValueError('房间 ID 已使用')
            field, profile, seats = raw.get('field', 'ul1'), raw.get('profile', 'sample'), raw.get('seatProfiles')
            if field not in FIELDS or type(profile) is not str or ('seatProfiles' in raw and type(seats) is not list):
                raise ValueError('无效的场地或车型')
            await asyncio.to_thread(lineup, profile, len(spawns(field)), seats)
            # Never interpolate an untrusted room ID into a local file path.
            root = self.slots['default'].room.folder / 'rooms'
            if root.is_symlink():
                raise ValueError('录像目录无效')
            folder = root / ('room-' + name.encode().hex())
            if folder.is_symlink():
                raise ValueError('录像目录无效')
            slot = self._start(name, Room(field, folder, profile=profile, seat_profiles=seats))
            try:
                async with asyncio.timeout(30):
                    while slot.room.loading or slot.room.pending:
                        if not slot.engine.is_alive():
                            raise ValueError('房间初始化中断')
                        await asyncio.sleep(.01)
                if slot.room.fault:
                    raise ValueError('无法加载指定车型或场地')
                slot.last_active = time.monotonic()
                return slot.status()
            except BaseException:
                await slot.shutdown()
                del self.slots[name]
                raise

    async def delete(self, name, *, idle=False):
        if name == 'default':
            raise ValueError('默认房间不可删除')
        async with self.gate:
            slot = self.slots.get(name)
            if not slot:
                raise KeyError(name)
            if idle and (not slot.empty or time.monotonic() - slot.last_active < self.idle_timeout):
                return
            await slot.shutdown()
            del self.slots[name]

    async def reap(self):
        while True:
            await asyncio.sleep(min(5., max(.1, self.idle_timeout / 2)))
            for name, slot in list(self.slots.items()):
                if name != 'default' and slot.empty and time.monotonic() - slot.last_active >= self.idle_timeout:
                    with contextlib.suppress(KeyError):
                        await self.delete(name, idle=True)

    async def shutdown(self):
        self.closing = True
        async with self.gate:
            await asyncio.gather(*(slot.shutdown() for slot in self.slots.values()))
            self.slots.clear()
