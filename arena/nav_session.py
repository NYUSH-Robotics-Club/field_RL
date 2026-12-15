"""Single owner lease for the UL3 sample. No background controller thread."""
from .nav_adapter import NavigationSensors, available
from .nav_packet import SEAT
from .navigation import Navigator


class NavigationSlot:
    def __init__(self):
        self.owner = self.driver = None
        self.last = 0.
        self.next_tick = 0
        self.sensors = self.tracker = self.round = None

    def bind(self, world):
        # A new League is installed only on load/reset. Lease cancellation,
        # mode switches, manual driving and replay never reset the observer.
        if world.league is not self.round:
            self.cancel()
            self.round = world.league
            self.next_tick = 0
            self.sensors = self.tracker = None
        elif self.tracker is not None and world.tick != self.next_tick:
            # A time jump lost encoder samples, possibly even the opening
            # placement. Leave manual controls alone until the next round.
            self.cancel()
            self.sensors = self.tracker = None
        if self.sensors is None and available(world) and self.next_tick == world.tick == 0:
            self.sensors = NavigationSensors(world)
            self.tracker = Navigator()

    def step(self, world, manual):
        if self.tracker is None:
            return manual
        command = self.tracker.control(self.sensors.read(world))
        self.next_tick += 1
        return command if self.driver else manual

    def cancel(self, uid=None):
        if uid is None or self.owner == uid:
            if self.driver:
                self.driver.disable()
            self.owner = self.driver = None

    def command(self, room, uid, msg, when):
        if (type(msg.get('seat')) is not int or msg['seat'] != SEAT
                or room.members.get(uid) != SEAT or not available(room.world)):
            raise ValueError('仅标准样车红方 01 的当前驾驶员可操作地面导航')
        if type(msg.get('enabled')) is not bool:
            raise ValueError('请指定地面导航开关')
        if msg['enabled']:
            if (room.cursor is not None or room.paused or room.loading or room.pending
                    or room.world.ended or room.fault or room.stop.is_set()):
                raise ValueError('请在正常运行的现场启用导航')
            previous = room.controls.get(uid)
            if previous and when - previous[0] < .25 and any(previous[1][:5]):
                raise ValueError('请松开手动驾驶和制动键')
            self.bind(room.world)
            if self.tracker is None:
                raise ValueError('缺少开局传感器记录，请重置本局')
            self.tracker.enable(msg.get('mode', 'auto'))
            self.driver = self.tracker
            self.owner, self.last = uid, when
        else:
            if self.owner != uid:
                return
            self.cancel(uid)
        room.controls.pop(uid, None)
        room.step_deltas.pop(uid, None)

    def input(self, uid, when, controls):
        if self.owner == uid:
            # Only a fresh, neutral chassis input renews the lease.
            if when - self.last >= .25 or any(controls[:5]):
                self.cancel()
            else:
                self.last = when

    def check(self, room, now):
        if room.world is not None:
            self.bind(room.world)
        if self.driver and (room.members.get(self.owner) != SEAT or now - self.last >= .25
                            or room.world is None or room.pending or room.loading
                            or room.paused or room.cursor is not None or room.stop.is_set()
                            or room.fault or room.world.ended or not available(room.world)):
            self.cancel()

    def status(self):
        if self.tracker:
            return self.tracker.status()
        return dict(seat=SEAT, enabled=False, mode=None, state='off')
