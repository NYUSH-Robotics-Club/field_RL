"""One Red-01 observer per round and at most one driver on the room thread."""
from .nav_adapter import NavigationSensors, available
from .nav_packet import SEAT, STOP
from .navigation import Navigator
from .sentry_bt import NullEngagementPolicy, SentryBehaviorTree, SentryBlackboard


class SentryDriver:
    """A lease shares the round's sensor history. Only the BT lease owns a decision latch."""

    def __init__(self, world, sensors, tracker, mode, engagement_policy=None):
        self.world = world
        self.sensors = sensors
        self.tracker = tracker
        self.bt = self.board = None
        self.engagement = {}
        if mode == 'autonomous':
            if world.referee is None:
                raise ValueError('自主决策需要哨兵裁判系统')
            self.bt = SentryBehaviorTree()
            self.policy = engagement_policy if engagement_policy is not None else NullEngagementPolicy()
            tracker.disable()
        else:
            tracker.enable(mode)
        tracker.arrivals = 0

    def disable(self):
        self.tracker.disable()

    def status(self):
        result = self.tracker.status()
        if self.bt:
            result.update(enabled=True, mode='autonomous', bt_goal=self.bt.decision.goal,
                          bt_branch=self.bt.root.active_branch, bt_node=self.bt.root.active_node,
                          spin_evade=self.engagement.get('spinning', False),
                          engagement_active=self.engagement.get('active', False))
            if self.board is not None:
                result.update(bt_state=self.bt.status.name)
        return result

    def control(self):
        packet = self.sensors.read(self.world)
        nav = self.tracker
        if not self.bt:
            return nav.control(packet)
        live = nav.observe(packet)
        self.engagement = {}
        p = nav.pose
        self.board = SentryBlackboard.observe(self.world, SEAT, packet.t, nav.state, (p.x, p.y, p.yaw))
        decision = self.bt.tick(self.board)
        if not live or decision.goal is None:
            nav.disable()
            nav.state = 'inactive' if live else 'stopped'
            return STOP
        if nav.mode != decision.goal:
            nav.enable(decision.goal, autonomous=True)
        if decision.hold:
            if nav.state != 'holding':
                nav.arrivals += 1
            nav.state, nav.fsm, nav.move = 'holding', 'supply', STOP
            nav.path.clear()
            self.engagement = self.policy.evaluate(self.world, SEAT, self.board, packet.t)
            return self._with_overrides(STOP, self.engagement)
        move = nav.command(packet)
        if nav.state not in ('scanning', 'driving', 'holding') or nav.fsm in ('evade', 'recovery'):
            return move
        self.engagement = self.policy.evaluate(self.world, SEAT, self.board, packet.t)
        # Chassis yaw remains navigation-owned throughout transit. The
        # optional policy cannot promote a request to a steering command.
        if nav.state == 'holding' and nav.fsm == 'defend' and decision.spin_evade:
            self.engagement = dict(self.engagement, spinning=True)
            move = (0., 0., .35, True, False)
        return self._with_overrides(move, self.engagement)

    @staticmethod
    def _with_overrides(move, overrides):
        """Adapt optional policy fields without mutating the cached chassis command."""
        if not overrides.get('active', False):
            return move
        return (*move, overrides.get('feed', False), overrides.get('fire', False),
                overrides.get('yaw', 0.), overrides.get('pitch', 0.), None,
                overrides.get('yaw_step', 0.), overrides.get('pitch_step', 0.), 'chassis', False)


class NavigationSlot:
    def __init__(self, engagement_policy=None):
        self.engagement_policy = engagement_policy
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

    def step(self, world, manual, *, realtime=False):
        if self.tracker is None:
            return manual
        if realtime and self.driver is None:
            # Predict from every encoder/gyro sample, including tick zero.
            # Leave the scan clock untouched for the first active read.
            packet = self.sensors.read(world, scan=False)
            nav = self.tracker
            nav.observe(packet)
            command = manual
        elif isinstance(self.driver, SentryDriver):
            command = self.driver.control()
        else:
            command = self.tracker.control(self.sensors.read(world))
        self.next_tick += 1
        return command if self.driver else manual

    def cancel(self, uid=None):
        if uid is None or self.owner == uid:
            if self.driver:
                self.driver.disable()
            self.owner = self.driver = None
            self.last = 0.

    def command(self, room, uid, msg, when):
        host = room.world.profile == 'sentry' and uid == next(iter(room.members), None)
        occupant = next((u for u in room.members if room.members[u] == SEAT), None)
        if (type(msg.get('seat')) is not int or msg['seat'] != SEAT
                or not (host or uid == occupant) or not available(room.world)):
            raise ValueError('请驾驶 UL3 红方 01，或由哨兵房主操作导航')
        if type(msg.get('enabled')) is not bool:
            raise ValueError('请指定地面导航开关')
        if msg['enabled']:
            if (room.cursor is not None or room.paused or room.loading or room.pending
                    or room.world.ended or room.fault or room.stop.is_set()):
                raise ValueError('请在正常运行的现场启用导航')
            previous = room.controls.get(occupant)
            if previous and when - previous[0] < .25 and any(previous[1][:5]):
                raise ValueError('请先松开红方 01 的驾驶和制动键')
            self.bind(room.world)
            if self.tracker is None:
                raise ValueError('缺少开局传感器记录，请重置本局')
            if room.world.profile == 'sentry':
                self.driver = SentryDriver(room.world, self.sensors, self.tracker,
                                           msg.get('mode', 'patrol'), self.engagement_policy)
            else:
                self.tracker.enable(msg.get('mode', 'auto'))
                self.driver = self.tracker
            # Host Sentry navigation belongs to the connection. A guest or
            # standard sample driver still renews a seat-bound lease.
            self.owner, self.last = uid, None if host else when
        else:
            if not self.driver:
                return  # A late stop must not erase a manual takeover.
            self.cancel()
        room.controls.pop(occupant, None)
        room.step_deltas.pop(occupant, None)

    def input(self, uid, when, controls):
        """Only called for Red-01. Its human driver always has priority."""
        if any(controls[:5]):
            self.cancel()
        elif self.owner == uid and self.last is not None:
            if when - self.last >= .25:
                self.cancel()
            else:
                self.last = when

    def check(self, room, now):
        if room.world is not None:
            self.bind(room.world)
        if not self.driver:
            return
        expired = self.last is not None and (
            room.members.get(self.owner) != SEAT or now - self.last >= .25 or room.paused)
        if (expired or self.owner not in room.members or room.pending or room.loading
                or room.cursor is not None or room.stop.is_set()
                or room.fault or not available(room.world) or room.world.ended):
            self.cancel()

    def status(self, referee=None):
        observer = self.driver or self.tracker
        result = (observer.status() if observer else
                  dict(seat=SEAT, enabled=False, mode=None, state='off'))
        if referee is not None:
            result.update(healing=referee['healing'], in_supply_zone=referee['in_supply_zone'])
        if self.driver and self.last is None:
            result.update(hosted=True)
        return result
