"""UL3 ground navigation from detached sensor packets."""
import math

from .nav_grid import GroundMap
from .nav_localization import Localizer, wrap
from .nav_packet import MODES, SEAT, STOP, MixedDriveCalibration, SensorPacket


CENTER = (0., 0.)  # public mission objective
ARRIVAL = .065
LOOKAHEAD = .48


def bearing(a, b):
    return math.atan2(b[1]-a[1], b[0]-a[0])


class Navigator:
    """One continuous observer per round, independent of driving authority."""

    def __init__(self):
        self.pose = Localizer()
        self.grid = GroundMap()
        self.home = self.calibration = None
        self.returns = self.scans = self.plans = self.arrivals = 0
        self.last_scan = -math.inf
        self.trail = []
        self.disable()

    def disable(self):
        self.mode = self.goal = None
        self.state = self.fsm = 'off'
        self.path = []
        self.move = STOP

    def enable(self, mode='auto'):
        if mode == 'hold':
            mode = 'center'
        if mode not in MODES:
            raise ValueError('无效导航模式')
        self.mode = mode
        self.fsm = 'explore'
        self.state = 'scanning'
        self.path = []
        self.move = STOP
        self.goal = self.home if mode == 'supply' else CENTER
        self.next_plan = self.next_follow = 0.
        self.sweep = None
        self.exit_view = None
        self.blocked_since = self.secured = self.backoff = None
        self.returning = False
        self.reached = False
        self.evade_until = 0.
        self.progress = None

    def status(self):
        p = self.pose
        return dict(seat=SEAT, enabled=self.mode is not None, mode=self.mode,
                    state=self.state, fsm=self.fsm, goal=self.goal, arrivals=self.arrivals,
                    remaining=len(self.path), returns=self.returns, scans=self.scans,
                    pose=(p.x, p.y, p.yaw) if self.home else None,
                    inCenterZone=bool(self.home and max(abs(p.x), abs(p.y)) <= 1.5),
                    atCenter=bool(self.home and math.dist(p.xy, CENTER) <= .15),
                    seen=int(self.grid.seen.sum()), occupied=int((self.grid.odds > .25).sum()),
                    overhead=int(self.grid.overhead.sum()), matches=p.matches, plans=self.plans)

    def control(self, packet: SensorPacket):
        if self.observe(packet):
            return self.command(packet)
        return STOP

    def observe(self, packet: SensorPacket):
        if type(packet) is not SensorPacket:
            raise TypeError('Expected SensorPacket')
        if packet.phase not in ('match', 'free') or (packet.remaining is not None and packet.remaining <= 0):
            self.disable()
            self.state = self.fsm = 'stopped'
            return False
        if self.calibration is None:
            self.calibration = packet.calibration
        elif packet.calibration != self.calibration:
            raise ValueError('本局不可更换导航标定')
        self.pose.predict(packet)
        if self.home is None:
            self.home = self.pose.xy
        if packet.xyz is not None:
            self.returns = len(packet.xyz)
            self.last_scan = packet.t
            self.scans += 1
            if self.returns:
                self.grid.update(packet, self.pose)
                if not self.trail or math.dist(self.pose.xy, self.trail[-1][1]) > .075:
                    self.trail = self.trail[-15:] + [(packet.t, self.pose.xy)]
        return True

    def command(self, packet: SensorPacket):
        if self.mode is None:
            return STOP
        if not self.returns or packet.t - self.last_scan > .15:
            self.move, self.fsm, self.state = STOP, 'recovery', 'no_scan'
            self.path.clear()
        elif packet.t >= self.next_follow or packet.xyz is not None:
            self.next_follow = packet.t + .02
            self.move = self._follow(packet)
        return self.move

    def _turn(self, target):
        error = wrap(target-self.pose.yaw)
        return max(-1., min(1., 2.6*error/self.calibration.max_angular_radps))

    def _sweep(self):
        if self.sweep is None:
            self.sweep = [self.pose.yaw + 1.65, self.pose.yaw - 1.65]
        if self.sweep:
            error = wrap(self.sweep[0]-self.pose.yaw)
            if abs(error) < .09:
                self.sweep.pop(0)
        if self.sweep:
            self.fsm, self.state = 'explore', 'scanning'
            return 0., 0., self._turn(self.sweep[0]), True, False
        return None

    def _patrol_goal(self):
        # Sample the central disc relative to the current approach. Prefer
        # the next clear sector; never depend on a field waypoint list.
        angle = bearing(CENTER, self.pose.xy)
        for i in range(8):
            a = angle + math.pi/2 + i*math.pi/4
            goal = (.78*math.cos(a), .78*math.sin(a))
            if self.grid.free(goal) and math.dist(self.pose.xy, goal) > .5:
                return goal
        return CENTER

    def _contest_goal(self):
        # Contest within the public control area even when the very centre
        # is occupied. Reacquire the exact point as soon as the rays clear.
        if self.grid.free(CENTER):
            return CENTER
        if self.goal and math.dist(self.goal, CENTER) <= 1. and self.grid.free(self.goal):
            return self.goal
        angle = bearing(CENTER, self.pose.xy)
        for i in range(12):
            a = angle + i*math.pi/6
            point = (.9*math.cos(a), .9*math.sin(a))
            if self.grid.free(point):
                return point
        return CENTER

    def _mission(self, packet: SensorPacket):
        if self.mode == 'supply' or self.returning:
            return 'supply', self.home
        if self.mode == 'auto':
            secure = packet.owner == 'red' and 'blue' not in packet.active
            urgent = (packet.remaining is not None and packet.remaining < 15 or
                      packet.scores and packet.scores[0] < packet.scores[1])
            if not secure or urgent:
                self.secured = None
            elif self.secured is None and math.dist(self.pose.xy, CENTER) < .15:
                self.secured = packet.t
            if self.secured is None or packet.t - self.secured < 3.:
                return 'contest', self._contest_goal()
        if self.mode == 'center':
            return 'contest', self._contest_goal()
        if self.goal != CENTER and not self.reached and self.grid.free(self.goal):
            return 'patrol', self.goal
        if math.dist(self.pose.xy, CENTER) > .95:
            return 'patrol', self._contest_goal()
        return 'patrol', self._patrol_goal()

    def _exit_heading(self, xy):
        """Look for an observed forward exit if the reverse trail expired."""
        if len(self.grid.nearby) and self.grid.can_turn(xy):
            nearest = min(self.grid.nearby, key=lambda p: math.dist(xy, p))
            away = bearing(nearest, xy)
            end = xy[0]+.32*math.cos(away), xy[1]+.32*math.sin(away)
            if self.grid.retreat_clear(xy, end) and self.grid.seen[self.grid.cell(end)]:
                return away
        return None

    def _recover(self, now, *, retreat=False):
        """Turn to observe an escape, backing only along fresh travel history."""
        self.path.clear()
        self.state = 'blocked'
        if self.blocked_since is None:
            self.blocked_since = now
            self.block_heading = self.pose.yaw
        elapsed = now - self.blocked_since
        self.fsm = 'evade' if elapsed < .7 else 'recovery'
        xy = self.pose.xy
        free = self.grid.free(xy)
        # Finish a viable exit before changing missions. A prolonged
        # blockage with no exit still requests an automatic return.
        away = self._exit_heading(xy) if elapsed > 2. and not free else None
        if away is None and elapsed > 6. and self.mode == 'auto' and math.dist(xy, self.home) > .7:
            self.returning = True
        if (retreat or not free or self.grid.clearance < self.grid.radius + .18
                or self.backoff is not None or elapsed > 1.):
            if self.backoff is None:
                for stamp, point in reversed(self.trail):
                    if now - stamp > 5.:
                        break
                    if (.24 < math.dist(point, xy) < .42 and self.grid.retreat_clear(xy, point)
                            and abs(wrap(bearing(xy, point)-self.pose.yaw)) > 2.65):
                        self.backoff = point
                        self.retreat_until = now + 4.
                        break
            if self.backoff is not None:
                gap = math.dist(self.backoff, self.pose.xy)
                error = wrap(bearing(self.pose.xy, self.backoff)-self.pose.yaw)
                end = (xy[0]-gap*math.cos(self.pose.yaw), xy[1]-gap*math.sin(self.pose.yaw))
                if (gap < .075 or now > self.retreat_until or abs(error) <= 2.65
                        or not self.grid.retreat_clear(xy, end)):
                    self.backoff = None
                    return STOP
                return -min(.22, .18/self.calibration.max_linear_mps), 0., 0., False, False
        if retreat or not self.grid.can_turn(xy):
            return STOP
        if away is not None:
            # Face the exit and recheck it with the forward scan.
            error = wrap(away-self.pose.yaw)
            turn = self._turn(away)
            if abs(error) > .15:
                return 0., 0., turn, True, False
            if (self.grid.clearance > self.grid.radius + .32 and
                    self.grid.motion.crossing(now, xy, away, .15, self.grid.radius) is None):
                # On reaching a free cell, count measured forward progress
                # just as on a planned leg. Yaw alone cannot clear the timer.
                self.state = 'driving'
                self.exit_view = wrap(away + math.pi)
                scale = min(.22, .15/self.calibration.max_linear_mps)
                return scale*math.cos(error), scale*math.sin(error), turn, True, False
            return STOP
        target = self.block_heading + 1.45*math.sin(elapsed*1.1)
        return 0., 0., self._turn(target), True, False

    def _pass_clear(self, track, now, xy, heading, gap):
        """Select a short outward tangent only after a slow, observed approach."""
        if track.lane is None:
            if math.dist(xy, track.inspect_xy) < .16 or now-track.moving <= .2:
                return False
            side = wrap(bearing(xy, track.predict(now))-heading)
            tangent = heading - math.copysign(.16, side)
            track.lane = xy[0]+1.25*math.cos(tangent), xy[1]+1.25*math.sin(tangent)
        # Revalidate the full leg on every control update. A blocked pass
        # falls back to the regular planner and cannot restart on this track.
        if (gap > 1. and math.dist(xy, track.lane) > .20
                and abs(wrap(bearing(xy, track.lane)-heading)) < 1.2
                and self.grid.segment(xy, track.lane, observed=True)):
            return True
        track.monitor = False
        return False

    def _follow(self, packet: SensorPacket):
        xy, grid, now = self.pose.xy, self.grid, packet.t
        # A manual approach may have stopped inside the planner's inflation
        # margin. Get out on the measured track before spending it on a spin.
        if not grid.free(xy) or not grid.can_turn(xy) or self.backoff is not None:
            return self._recover(now)
        sweep = self._sweep()
        if sweep:
            return sweep
        mission, goal = self._mission(packet)
        if goal != self.goal:
            self.goal, self.path = goal, []
            self.reached = False
            self.next_plan = 0.
        self.fsm = mission
        gap = math.dist(xy, goal)
        arrival = ARRIVAL
        if isinstance(self.calibration, MixedDriveCalibration):
            # Patrol changes direction on the next update without a settling
            # interval. Leave extra room for accumulated odometry error.
            arrival = .008 if mission == 'patrol' else .012
        if gap < arrival or self.reached and gap < .13:
            if not self.reached:
                self.arrivals += 1
            self.reached = True
            self.state = 'holding'
            # Intentional dwell time is not a stalled motion attempt.
            self.progress = self.blocked_since = self.backoff = None
            self.path.clear()
            if self.returning:
                self.returning = False
                self.sweep = None
            return STOP
        self.reached = False
        if self.progress is None:
            self.progress = now, xy
        elif math.dist(self.progress[1], xy) > .08 and self.state == 'driving':
            self.progress = now, xy
            self.blocked_since = None
        elif now - self.progress[0] > 4. and self.blocked_since is None:
            self.next_plan = now + 1.5
            return self._recover(now)
        if self.path and any(not grid.free(p) for p in self.path):
            self.path.clear()
            self.next_plan = now
            self.evade_until = now + .6
        if now >= self.next_plan:
            self.plans += 1
            self.path = grid.plan(xy, goal)
            self.next_plan = now + (.65 if self.path else .25)
        if not self.path:
            # A forward exit leaves the former blockage behind the LiDAR.
            # Reobserve it before sweeping around the new travel direction.
            if self.exit_view is not None and abs(wrap(self.exit_view-self.pose.yaw)) > .10:
                self.fsm, self.state = 'recovery', 'scanning'
                return 0., 0., self._turn(self.exit_view), True, False
            self.exit_view = None
            return self._recover(now)
        self.exit_view = None
        if now < self.evade_until:
            self.fsm = 'evade'
        # Consume shortcuts, then choose the furthest visible safe prefix.
        for i in range(min(len(self.path)-1, 8), 0, -1):
            if math.dist(xy, self.path[i-1]) < .16:
                del self.path[:i]
                break
        for point in reversed(self.path[:8]):
            length = math.dist(point, xy)
            if 0 < length <= LOOKAHEAD and grid.segment(xy, point):
                break
        else:
            self.next_plan = now
            return self._recover(now)
        heading = bearing(xy, point)
        watch = grid.motion.watch(now, xy, heading)
        passing = watch is not None and self._pass_clear(watch, now, xy, heading, gap)
        if passing:
            heading = bearing(xy, watch.lane)
        # Align the lens with the path, but resolve translation in chassis axes.
        offset = self.calibration.sensor_yaw if isinstance(self.calibration, MixedDriveCalibration) else 0.
        facing = heading - offset
        travel = wrap(heading-self.pose.yaw)
        error = wrap(facing-self.pose.yaw)
        turn = self._turn(facing)
        cruise = min(.80 if passing else .68, self.calibration.max_linear_mps)
        conflict = grid.motion.crossing(now, xy, heading, cruise, grid.radius, self.pose.speed)
        if conflict is not None:
            if passing:
                watch.monitor = False
            if grid.motion.unsafe_stop(now, xy, heading, self.pose.speed, grid.radius):
                return self._recover(now, retreat=True)
            self.state, self.fsm = 'blocked', 'evade'
            self.evade_until = now + .5
            # Keep the crossing in view while yielding; do not chase a gap
            # that is closing faster than this chassis can change direction.
            target = bearing(xy, conflict)
            if abs(wrap(target-offset-self.pose.yaw)) > .48:
                return 0., 0., self._turn(target-offset), True, False
            return STOP
        self.state = 'driving'
        # Keep the travel vector inside the forward field of view, reserving
        # room for the swept footprint. Slow down at corners and frontiers.
        cell = grid.cell(point)
        clearance_limit = max(0., (grid.clearance-grid.radius-.07)*2.6)
        if passing and abs(error) < .60:
            speed = min(cruise, clearance_limit)
        else:
            # A short final leg into the known home pose can use the mixed
            # chassis' faster settling time. Keep all clearance and crossing
            # constraints, including the waypoint cap on intermediate legs.
            docking = (mission == 'supply' and isinstance(self.calibration, MixedDriveCalibration)
                       and point == goal and gap < .20)
            approach = 3.2 * gap if docking else min(1.55*gap, 1.7*length)
            speed = min(.68 if grid.seen[cell] else .36, approach, .24 + .28*gap,
                        .92/grid.cost[cell], clearance_limit)
            if watch is not None and watch.monitor and not passing:
                speed = min(speed, .18)
                side = wrap(bearing(xy, watch.predict(now))-heading)
                turn = self._turn(facing + max(-.32, min(.32, side)))
            if speed <= .001:
                return self._recover(now)
            speed *= max(0., 1.-(error/.65)**2)
        if self.pose.speed > speed + .2:
            speed *= .5
        scale = min(1., speed / self.calibration.max_linear_mps)
        return float(scale*math.cos(travel)), float(scale*math.sin(travel)), turn, True, False
