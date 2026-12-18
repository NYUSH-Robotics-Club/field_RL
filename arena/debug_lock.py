"""One model lease table shared by every simulation thread in one server."""
from contextlib import contextmanager
from dataclasses import dataclass, field
import math
import re
import threading
import time

from .cad_package import check_id
from .world import INSTALLED


def model_key(profile):
    if profile in INSTALLED:
        return 'profile:' + profile
    if type(profile) is str and profile.startswith('custom:'):
        return 'custom:' + check_id(profile[7:])
    raise ValueError('无效的调试车型')


def validate_key(key):
    if type(key) is not str or key != model_key(key.removeprefix('profile:')):
        raise ValueError('请提供 profile:<内置车型> 或 custom:<车型 ID>')
    return key


@dataclass(frozen=True)
class Debugger:
    name: str
    secret: str = field(repr=False)
    closed: threading.Event = field(default_factory=threading.Event, compare=False, repr=False)

    def __post_init__(self):
        if type(self.name) is not str or not re.fullmatch(r'[\w.@:+-]{1,96}', self.name):
            raise ValueError('调试者名称无效')


@dataclass
class Lease:
    actor: Debugger
    room: str
    expires: float
    busy: bool = False

    def public(self, key, now):
        return dict(model_key=key, debugger_id=self.actor.name, room=self.room,
                    remaining_s=max(1, math.ceil(self.expires - now)))


class Conflict(ValueError):
    def __init__(self, key, lease, now):
        self.info = lease.public(key, now)
        super().__init__(f"{key} 正由 {lease.actor.name} 调试，租约剩余 {self.info['remaining_s']} 秒")


class DebugLocks:
    """Reserve keys under a short mutex. Never hold it during physics, I/O or awaits."""
    def __init__(self, ttl=120, clock=time.monotonic):
        if not 0 < ttl <= 3600:
            raise ValueError('租期应在 0 到 3600 秒之间')
        self.ttl = ttl
        self.clock = clock
        self._mutex = threading.Lock()
        self._leases = {}

    def _live(self, key, now):
        lease = self._leases.get(key)
        if lease and not lease.busy and (lease.expires <= now or lease.actor.closed.is_set()):
            del self._leases[key]
            return None
        return lease

    def _check(self, key, actor, now):
        if actor.closed.is_set():
            raise ValueError('调试连接已断开')
        lease = self._live(validate_key(key), now)
        if lease and (lease.actor != actor or lease.busy):
            raise Conflict(key, lease, now)
        return lease

    def status(self):
        with self._mutex:
            now = self.clock()
            return [lease.public(key, now) for key in sorted(self._leases)
                    if (lease := self._live(key, now))]

    def acquire(self, key, actor, room, *, renew=False):
        with self._mutex:
            now = self.clock()
            previous = self._check(key, actor, now)
            if renew and not previous:
                raise ValueError('原租约已结束，请重新获取调试锁')
            lease = self._leases[key] = Lease(actor, room, now + self.ttl)
            return dict(lease.public(key, now), acquired=not previous)

    def release(self, key, actor):
        with self._mutex:
            if self._check(key, actor, self.clock()):
                del self._leases[key]
                return True
            return False

    def disconnect(self, actor):
        with self._mutex:
            actor.closed.set()
            self._leases = {k: v for k, v in self._leases.items() if v.busy or v.actor != actor}

    @contextmanager
    def editing(self, key, actor, room, *, restore=None):
        # A topology rollback may also restore a different locked model.
        # Pin both during the transaction. Keep only the requested lease afterwards.
        keys = (key, restore) if restore and restore != key else (key,)
        with self._mutex:
            now = self.clock()
            old = {k: self._check(k, actor, now) for k in keys}
            for k in keys:
                self._leases[k] = Lease(actor, room, now + self.ttl, busy=True)
        committed = False
        try:
            yield
            committed = True
        finally:
            with self._mutex:
                now = self.clock()
                for k, previous in old.items():
                    if committed and k == key and not actor.closed.is_set():
                        self._leases[k] = Lease(actor, room, now + self.ttl)
                    elif previous and not previous.actor.closed.is_set() and previous.expires > now:
                        self._leases[k] = previous
                    else:
                        del self._leases[k]
