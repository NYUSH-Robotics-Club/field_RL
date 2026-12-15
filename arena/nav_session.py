"""Single owner lease for the UL3 prototype. No background controller thread."""
from .navigation import Navigator, SEAT, available


class NavigationSlot:
    def __init__(self, engagement_policy=None):
        self.engagement_policy = engagement_policy
        self.owner = self.driver = None
        self.last = 0.

    def cancel(self, uid=None):
        if uid is None or self.owner == uid:
            self.owner = self.driver = None

    def command(self, room, uid, msg, when):
        if (type(msg.get('seat')) is not int or msg['seat'] != SEAT
                or room.members.get(uid) != SEAT or not available(room.world)):
            raise ValueError('仅 UL3 标准样车或哨兵红方 01 的当前驾驶员可操作地面导航')
        if type(msg.get('enabled')) is not bool:
            raise ValueError('请指定地面导航开关')
        if msg['enabled']:
            if (room.cursor is not None or room.paused or room.loading or room.pending
                    or room.world.ended or room.fault or room.stop.is_set()):
                raise ValueError('请在正常运行的现场启用导航')
            previous = room.controls.get(uid)
            if previous and when - previous[0] < .25 and any(previous[1][:5]):
                raise ValueError('请松开手动驾驶和制动键')
            self.driver = Navigator(room.world, msg.get('mode'), engagement_policy=self.engagement_policy)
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
        if self.driver and (room.members.get(self.owner) != SEAT or now - self.last >= .25
                            or room.world is not self.driver.world or room.pending or room.loading
                            or room.paused or room.cursor is not None or room.stop.is_set()
                            or room.fault or room.world.ended or not available(room.world)):
            self.cancel()

    def status(self, referee=None):
        result = (self.driver.status() if self.driver else
                  dict(seat=SEAT, enabled=False, mode=None, state='off'))
        if referee is not None:
            result.update(healing=referee['healing'], in_supply_zone=referee['in_supply_zone'])
        return result
