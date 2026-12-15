"""UL3 ground navigation. All motion goes through the existing wheel drive."""
import math

import mujoco as mj
import numpy as np

from . import cart, sentry
from .lidar import Scanner
from .nav_grid import GroundMap
from .sentry_bt import NullEngagementPolicy, SentryBehaviorTree, SentryBlackboard
from .world import PERIOD, STOP


SEAT = 0
MODES = ('patrol', 'center', 'hold', 'supply', 'autonomous')
FOLLOW_TICKS = 10
ARRIVAL = .05
LOOKAHEAD = .32
WINDOW = 6


def available(world):
    if world is None or world.field != 'ul3' or str(SEAT) in world.vehicles:
        return False
    return ((world.profile == 'sample' and isinstance(world.carts[SEAT], cart.Cart))
            or (world.profile == 'sentry' and isinstance(world.carts[SEAT], sentry.SentryCart)))


def footprint(world, car):
    """Circumscribe all chassis collision proxies, including the wheel bodies."""
    if isinstance(car, sentry.SentryCart):
        # The CAD sweep covers all steering angles, even between scans.
        return world.default['envelope']['conservative']['radius_m']
    m, d = world.model, world.data
    radius = .33
    for i in np.flatnonzero(m.body_rootid[m.geom_bodyid] == car.body_id):
        if not (m.geom_contype[i] or m.geom_conaffinity[i]):
            continue
        offset = d.geom_xpos[i] - d.xpos[car.body_id]
        if m.geom_type[i] == mj.mjtGeom.mjGEOM_SPHERE:
            extent = math.hypot(*offset[:2]) + m.geom_size[i, 0]
        else:
            center, half = m.geom_aabb[i].reshape(2, 3)
            rot = d.geom_xmat[i].reshape(3, 3)
            corners = np.array(np.meshgrid(*zip(-half, half))).reshape(3, -1).T
            points = offset + (corners + center) @ rot.T
            extent = np.linalg.norm(points[:, :2], axis=1).max()
        radius = max(radius, float(extent))
    return radius


class Navigator:
    """One instance per owner activation. Call control before every physics step."""

    def __init__(self, world, mode, *, engagement_policy=None):
        if isinstance(mode, str):
            mode = mode.lower()
        if not available(world) or mode not in MODES or world.ended:
            raise ValueError('仅 UL3 标准样车或哨兵红方 01 支持地面导航，请检查模式和本局状态')
        if mode == 'autonomous' and (world.profile != 'sentry' or world.referee is None):
            raise ValueError('自主决策仅适用于带裁判系统的 UL3 哨兵')
        self.world = world
        self.car = world.carts[SEAT]
        self.mode = self.route = mode
        self.bt = SentryBehaviorTree() if mode == 'autonomous' else None
        self.policy = engagement_policy if engagement_policy is not None else NullEngagementPolicy()
        self.engagement = {}
        # Both drives use half speed without boost. Match the sample's m/s.
        self.translation = cart.MAX_LINEAR / sentry.MAX_LINEAR if world.profile == 'sentry' else 1.
        self.arrival = .022 if world.profile == 'sentry' else ARRIVAL
        self.grid = GroundMap(world, footprint(world, self.car))
        # Autonomous mode uses only Odin1 returns for dynamic obstacles.
        self.clearances = [] if self.bt else [
            (c.qpos_adr, self.grid.radius + footprint(world, c) + .04) for c in world.carts[1:]]
        self.routes = {'patrol': ((-4.75, .65), (-4.75, -2.2), (-2., -2.2)),
                       'center': (self.grid.center,), 'hold': (self.grid.center,),
                       'supply': (self.grid.supply,)}
        self.index = self.arrivals = 0
        self.path = []
        self.state = 'planning'
        self.move = STOP
        self.last_tick = world.tick - 1
        self.round = world.league
        self.next_scan = self.next_plan = self.next_follow = world.tick
        self.scanner = Scanner(world, 'odin1', live=True, native=True, noise=False)
        self.returns = 0
        if self.bt:
            self._decide()

    @property
    def goal(self):
        return self.routes[self.route][self.index] if self.route else None

    def status(self):
        result = dict(seat=SEAT, enabled=True, mode=self.mode, state=self.state, goal=self.goal,
                      waypoint=self.index, arrivals=self.arrivals, remaining=len(self.path),
                      returns=self.returns, occupied=int(np.count_nonzero(self.grid.expires)))
        if self.bt:
            result.update(bt_state=self.bt.status.name, bt_branch=self.bt.root.active_branch,
                          bt_node=self.bt.root.active_node, bt_goal=self.route,
                          spin_evade=self.bt.decision.spin_evade,
                          engagement_active=self.engagement.get('active', False))
        return result

    def _decide(self):
        world, car = self.world, self.car
        x, y = world.data.qpos[car.qpos_adr:car.qpos_adr+2]
        rotation = world.data.xmat[car.body_id]
        pose = (float(x), float(y), math.atan2(rotation[3], rotation[0]))
        self.board = SentryBlackboard.observe(world, SEAT, world.tick * PERIOD, self.state, pose)
        decision = self.bt.tick(self.board)
        if self.route != decision.goal:
            self.route = decision.goal
            self.index = 0
            self.next_plan = self.next_follow = world.tick
            self._stop('planning')
        return decision

    def _stop(self, reason):
        self.state = reason
        self.move = STOP
        self.path = []
        return STOP

    def _safe(self, pos, vel):
        # Use fresh qpos/qvel on every 2 ms step, independently of A* and
        # scan cadence. The ground guard cannot be cleared by range readings.
        speed = math.hypot(*vel)
        if (not math.isfinite(speed) or speed > .65 or not .10 <= pos[2] <= .21
                or not all(map(math.isfinite, pos)) or not self.grid.free(pos, static=True)):
            return False
        if speed > .01:
            projected = (pos[0] + .24 * vel[0], pos[1] + .24 * vel[1])
            if not self.grid.free(projected, static=True):
                return False
        return True

    def control(self):
        world, car = self.world, self.car
        tick = world.tick
        if (self.state == 'stopped' or tick < self.last_tick or self.round is not world.league
                or world.carts[SEAT] is not car or not available(world)):
            return self._stop('stopped')
        self.last_tick = tick
        if self.bt:
            self.engagement = {}
            decision = self._decide()
            if decision.goal is None:
                return self._stop('stopped' if world.ended else 'inactive')
        elif world.ended:
            return self._stop('stopped')
        pos = world.data.qpos[car.qpos_adr:car.qpos_adr + 3]
        vel = world.data.qvel[car.qvel_adr:car.qvel_adr + 2]
        if not self._safe(pos, vel):
            return self._stop('unsafe')
        if self.bt and decision.hold:
            if self.state != 'holding':
                self.arrivals += 1
            return self._stop('holding')
        xy = tuple(pos[:2])
        if tick >= self.next_scan:
            scan = self.scanner.scan(SEAT, for_mapping=True)
            self.returns = scan['count']
            self.grid.update([scan], tick * PERIOD)
            # Anchor to the sensor clock. A 15 Hz frame spans 33 or 34 steps.
            self.next_scan = math.ceil((scan['frame'] + 1) / (PERIOD * self.scanner.profile['hz']))
            if not self.returns:
                return self._stop('no_scan')
        if not self.returns:
            return STOP
        # A close-contact veto covers sparse beams and the minimum range.
        # No object identities or motion histories enter the map or route.
        for adr, clearance in self.clearances:
            if math.dist(xy, world.data.qpos[adr:adr+2]) < clearance:
                return self._stop('blocked')
        if tick >= self.next_follow:
            self.next_follow = tick + FOLLOW_TICKS
            self.move = self._follow(xy, tick)
        # Recheck the proposed direction even between controller updates, e.g.
        # after a displacement with little residual velocity.
        if self.move != STOP:
            r = world.data.xmat[car.body_id]
            # Keep the same physical preview distance across drive tiers.
            f, l = self.move[0] / self.translation, self.move[1] / self.translation
            ahead = xy[0] + .12 * (r[0]*f + r[1]*l), xy[1] + .12 * (r[3]*f + r[4]*l)
            if not self.grid.free(ahead, static=True):
                return self._stop('unsafe')
        if not self.bt or self.state not in ('driving', 'holding'):
            return self.move
        self.engagement = self.policy.evaluate(world, SEAT, self.board, self.board.now_s)
        return self._with_overrides(self.move, decision, self.engagement)

    @staticmethod
    def _with_overrides(move, decision, overrides):
        """Adapt optional simulator fields without mutating the cached chassis command."""
        active = overrides.get('active', False)
        if not move[4] and (decision.spin_evade or (active and overrides.get('spin_evade'))):
            move = (*move[:2], .35, *move[3:])
        if not active:
            return move
        return (*move, overrides.get('feed', False), overrides.get('fire', False),
                overrides.get('yaw', 0.), overrides.get('pitch', 0.), None,
                overrides.get('yaw_step', 0.), overrides.get('pitch_step', 0.), 'chassis', False)

    def _follow(self, xy, tick):
        grid = self.grid
        if not grid.free(xy):
            return self._stop('blocked')
        distance = math.dist(xy, self.goal)
        if distance <= self.arrival or (self.state == 'holding' and distance < .14):
            if self.state != 'holding':
                self.arrivals += 1
            if self.route != 'patrol':
                return self._stop('holding')
            self.index = (self.index + 1) % len(self.routes[self.route])
            self.next_plan = tick
            return self._stop('planning')

        # Replan on a newly obstructed path. Limit retries for an occupied goal.
        if self.path and any(not grid.free(p) for p in self.path):
            self.path = []
            self.next_plan = tick
        if not self.path:
            if tick < self.next_plan:
                return self._stop('blocked')
            self.path = grid.plan(xy, self.goal)
            self.next_plan = tick + 150
            if not self.path:
                return self._stop('blocked')
        # A shortcut can bypass the first corner by more than the reach
        # tolerance. Consume the prefix through the last reached local point.
        for end in range(min(len(self.path) - 1, WINDOW), 0, -1):
            if math.dist(xy, self.path[end - 1]) < .15:
                del self.path[:end]
                break
        # Only shorten a corner if the whole segment is free after inflation.
        for waypoint in reversed(self.path[:WINDOW]):
            gap = math.dist(xy, waypoint)
            if 0 < gap <= LOOKAHEAD and grid.segment(xy, waypoint):
                break
        else:
            return self._stop('blocked')
        rotation = self.world.data.xmat[self.car.body_id].reshape(3, 3)
        dx, dy = (waypoint[0] - xy[0]) / gap, (waypoint[1] - xy[1]) / gap
        scale = self.translation * min(.92, distance * 3., gap * 4.)
        self.state = 'driving'
        return (float(scale * (dx * rotation[0, 0] + dy * rotation[1, 0])),
                float(scale * (dx * rotation[0, 1] + dy * rotation[1, 1])),
                0., False, False)
