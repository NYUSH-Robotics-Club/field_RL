"""RMUL 2027 V1.0.0 match ledger. No scene, control or camera dependencies.

The scene supplies accepted referee events and sampled chassis centres. Durations
are integer milliseconds on the round clock, including during replay recording.
"""
from dataclasses import dataclass
from math import ceil, floor, inf
from .league import LOT_GOLD, duration

SIDES = ('red', 'blue')
BUFFER_J = 60.
GRACE_MS = 2000
# Simulator extensions to the timed respawn in §3.3.2.2.
GOLD_PER_SECOND = 10
LIMP_LINEAR = .5
LIMP_YAW = 1.


@dataclass(frozen=True)
class Attributes:
    role: str
    number: int
    hp: int
    watts: int
    allowance: int
    heat: int
    cooling: int
    speed: float


DUEL = Attributes('infantry', 3, 200, 120, 200, 80, 12, 25)
SENTRY = Attributes('sentry', 7, 400, 100, 750, 260, 30, 25)
HEAVY = Attributes('heavy', 1, 100, 50, 0, 0, 0, 0)
UPGRADED = Attributes('heavy', 1, 450, 50, 0, 250, 66, 16.5)


def infantry(chassis='hp', launcher='cooling'):
    if chassis not in ('hp', 'power') or launcher not in ('cooling', 'burst'):
        raise ValueError('无效步兵性能选项')
    hp, watts = (350, 75) if chassis == 'hp' else (300, 90)
    heat, cooling = (88, 24) if launcher == 'cooling' else (230, 14)
    return Attributes('infantry', 3, hp, watts, 0, heat, cooling, 25)


def roster(field, profile, teams):
    if isinstance(profile, (tuple, list)):
        # Mixed rooms choose chassis per seat, independently on each side.
        roles = {'sentry': SENTRY, 'cross': infantry(), 'sample': infantry(), 'heavy': HEAVY}
        for vehicle in profile:
            yield DUEL if field == 'ul1' else roles['sample' if vehicle.startswith('custom:') else vehicle]
        return
    # Keep the driver's selected role in the first seat on both sides.
    order = (SENTRY, infantry(), HEAVY) if profile == 'sentry' else (infantry(), SENTRY, HEAVY)
    counts = [0, 0]
    for team in teams:
        yield DUEL if field == 'ul1' else order[counts[team]]
        counts[team] += 1


def supply(x, y):
    """Red-local coordinates. Exclude the chamfered workbench in Fig. 3-6."""
    if not (-6 <= x <= -3.5 and 2 <= y <= 4):
        return False
    dx, dy = abs(x + 5.625), abs(y - 3.775)
    return dx > .375 or dy > .225000001 or dx + dy > .550000001


def highland(x, y):
    return (1.9 - 1e-9 <= abs(x) <= 3.1 + 1e-9 and
            .2 - 1e-9 <= (y if x < 0 else -y) <= 1.4 + 1e-9)


def _round(value):
    return floor(value + .5 + 1e-9)


@dataclass(slots=True)
class Seat:
    stats: Attributes
    team: int
    total_allowance: int
    selected: bool = False
    deaths: int = 0
    dead_since: int | None = None
    respawn_ms: int = 0
    weak: bool = False
    immune_until: int = 0
    supply_until: int = -1
    high_until: int = -1
    tunnel_card: str = ''
    tunnel_ms: int = 0
    cooling_until: int = 0
    forbidden_since: int | None = None
    heat_locked: bool = False
    permanent_heat: bool = False
    speed_until: float = 0
    power_until: int = 0
    penalty_until: int = 0
    blind_until: int = 0
    yellows: int = 0
    yellow_rate: float = 0
    last_yellow: int = -31000
    ejected: bool = False
    offline: bool = False
    failed_modules: int = 0
    speed_offline: bool = False
    installed: bool = False
    last_large: int = -4000
    blocked_large: bool = False
    packet_loss: float = 0.
    linked_since: int | None = None
    next_linked_card: int = 0
    disabled_since: int | None = None
    posthumous: int = 0
    heal_credit: float = 0

    @property
    def heavy(self):
        return self.stats.role == 'heavy'

    @property
    def side(self):
        return SIDES[self.team]

    def chassis_until(self):
        return max(self.power_until, self.penalty_until)

    def activate_supply(self, now):
        self.supply_until = now + GRACE_MS
        self.weak, self.immune_until = False, 0

    def clear_zones(self):
        self.supply_until = self.high_until = -1
        self.tunnel_card = ''
        self.forbidden_since = None
        self.heal_credit = 0


class Match:
    """Formal-only state attached to a Referee for the life of one round."""

    def __init__(self, ref, league, teams, profile):
        self.ref, self.league = ref, league
        self.duel = league.field == 'ul1'
        self.seats = [Seat(stats, team, stats.allowance)
                      for stats, team in zip(roster(league.field, profile, teams), teams, strict=True)]
        self.now = 0
        self.attack = [0, 0]
        self.shots = [0, 0]
        self.first_shot = [inf, inf]
        self.first_loss = [inf, inf]
        self.pending_deaths = []
        self.buffer = [BUFFER_J] * len(teams)
        self._last_zone = 0

    def select(self, i, chassis, launcher):
        s = self.seats[i]
        if self.duel or self.now or s.selected or s.stats.role != 'infantry':
            raise ValueError('仅可在开局前选择一次步兵性能')
        s.stats = infantry(chassis, launcher)
        self.ref.max[i] = self.ref.hp[i] = s.stats.hp
        s.selected = True

    def running_ul3(self, now):
        return (not self.duel and not self.league.free and not self.league.finished
                and now < duration('ul3') * 1000)

    def can_exchange(self, i):
        s = self.seats[i]
        return (self.running_ul3(self.now) and self.live(i) and s.supply_until >= self.now
                and (s.heavy or self.infantry_launcher(i)) and self.league.coins[s.side] >= LOT_GOLD)

    def infantry_launcher(self, i):
        return self.seats[i].stats.role == 'infantry' and self.ref.cars[i] == 'small'

    def exchange(self, i, lots):
        s = self.seats[i]
        if not self.can_exchange(i):
            raise ValueError('仅限激活己方补给区的步兵或重装兑换')
        count = self.league.exchange(s.team, lots, heavy=s.heavy)
        self.ref.ammo[i] += count
        s.total_allowance += count
        return count

    def can_recover(self, i, now):
        s = self.seats[i]
        return (self.ref.hp[i] <= 0 and s.dead_since is not None and s.respawn_ms > 0
                and not s.offline and not s.ejected and self.running_ul3(now))

    def limp_home(self, i):
        return self.can_recover(i, self.now) and self.now >= self.seats[i].chassis_until()

    def revive_cost(self, i, now):
        if not self.can_recover(i, now):
            return 0
        s = self.seats[i]
        remaining = max(0, s.dead_since + s.respawn_ms - now)
        return GOLD_PER_SECOND * ceil(remaining / 1000)

    def buy_revive(self, i, now):
        cost = self.revive_cost(i, now)
        if not cost:
            raise ValueError('当前无法买活')
        self.league.spend(self.seats[i].team, cost)
        self._respawn(i)
        if self.ref.in_supply_zone[i]:
            self.seats[i].activate_supply(now)
        return cost

    def live(self, i):
        return self.ref.hp[i] > 0 and not self.seats[i].offline and not self.seats[i].ejected

    def eligible(self, i):
        return self.live(i) and not self.seats[i].weak

    def immune(self, i):
        s = self.seats[i]
        return self.now < s.immune_until or (s.heavy and not s.installed and s.supply_until >= self.now)

    def lock_reason(self, i):
        s = self.seats[i]
        if s.offline or s.speed_offline:
            return 'offline'
        if s.weak:
            return 'weak'
        if s.heat_locked or s.permanent_heat:
            return 'heat'
        if s.speed_until > self.now:
            return 'speed'
        if s.heavy and (not s.installed or self.ref.cars[i] != 'large'):
            return 'module'
        return None

    def heat_check(self, i):
        s = self.seats[i]
        value = self.ref.heat[i]
        # Fig. 3-12 explicitly includes equality, omitted by the prose on p.31.
        if value >= s.stats.heat + (200 if s.heavy else 100):
            s.permanent_heat = True
        elif value > s.stats.heat:
            s.heat_locked = True

    def shot(self, i, speed, now):
        s = self.seats[i]
        self.now = now
        team = s.team
        self.shots[team] += 1
        self.first_shot[team] = min(now, self.first_shot[team])
        if s.heavy:
            s.last_large = now
            if s.stats == HEAVY:
                s.stats = UPGRADED
                self.ref.max[i] = UPGRADED.hp
        limit = s.stats.speed
        if speed > limit:
            if s.heavy:
                seconds = 15 if speed <= limit * 1.1 else 20 if speed <= limit * 1.2 else inf
            else:
                seconds = 15 if speed - limit < 5 else 20 if speed - limit < 10 else inf
            s.speed_until = max(s.speed_until, now + seconds * 1000)
        self.heat_check(i)

    def report_large(self, i):
        # Table 3-12 exceptions include attempts reported after a death or
        # with zero allowance, even when no new allowance can be consumed.
        s = self.seats[i]
        if s.dead_since is not None:
            s.posthumous += 1
        if s.posthumous >= 3 or self.ref.ammo[i] <= 0:
            s.blocked_large = True

    def large_blocked(self, i):
        s = self.seats[i]
        return (not s.heavy or self.now - s.last_large >= 4000 or s.blocked_large or s.packet_loss >= .05
                or (s.disabled_since is not None and self.now - s.disabled_since >= 3000))

    def workbench(self, i, installed, *, at_bench):
        """Accept a local latch event. Upgrading capacity never heals damage."""
        s = self.seats[i]
        if not s.heavy or not self.live(i) or not at_bench:
            raise ValueError('重装模块只能在工作台更换')
        s.installed = installed
        if installed and s.stats == HEAVY and self.ref.cars[i] == 'large':
            s.stats = UPGRADED
            self.ref.max[i] = UPGRADED.hp

    def power(self, i, watts, now):
        """One 100 ms settlement per call, Fig. 3-13."""
        s = self.seats[i]
        z = self.buffer[i] - (watts - s.stats.watts) * .1
        self.buffer[i] = min(BUFFER_J, max(0., z))
        if z <= 0 and watts > s.stats.watts and now >= s.power_until:
            s.power_until = now + 5000

    def _lose(self, i, amount, *, attack=False, floor_hp=0):
        r, s = self.ref, self.seats[i]
        loss = min(_round(amount), max(0, r.hp[i] - floor_hp))
        if loss:
            r.hp[i] -= loss
            r.last_damage_ms[i] = self.now
            self.first_loss[s.team] = min(self.first_loss[s.team], self.now)
            if attack:
                self.attack[1-s.team] += loss
            if not r.hp[i]:
                self.death(i)
        return loss

    def impact(self, i, amount, shooter=None):
        """Apply a validated match damage event. A collision has no attacker."""
        if not self.live(i) or self.immune(i):
            return 0
        s = self.seats[i]
        if s.high_until >= self.now:
            amount *= .75
        attack = shooter is not None and self.seats[shooter].team != s.team
        loss = self._lose(i, amount, attack=attack)
        if self.duel and attack and self.live(shooter):
            r = self.ref
            r.hp[shooter] = min(r.max[shooter], r.hp[shooter] + _round(loss / 2))
        return loss

    def death(self, i):
        r, s = self.ref, self.seats[i]
        if s.dead_since is not None:
            return
        s.respawn_ms = 0
        s.deaths += 1
        s.dead_since = self.now
        s.disabled_since = self.now
        s.posthumous = 0
        s.weak = s.heat_locked = False
        s.immune_until = 0
        s.clear_zones()
        self.league.clear_seat(i)
        r.heat[i] = 0
        self.buffer[i] = BUFFER_J
        self.pending_deaths.append(i)

    def settle(self):
        """Close one simulation step, including simultaneous eliminations."""
        if not self.pending_deaths:
            return
        if self.duel:
            self.league.finished = True
        else:
            self.league.deaths(self.seats[i].team for i in self.pending_deaths)
            for i in self.pending_deaths:
                s = self.seats[i]
                # Whole points accrue at one per second. Keep the length fixed for this death.
                scale = self.league.recovery(s.team)[1]
                s.respawn_ms = 1000 * ceil(5 * s.deaths * scale - 1e-9)
        self.pending_deaths.clear()

    def _respawn(self, i):
        r, s = self.ref, self.seats[i]
        s.dead_since = None
        s.respawn_ms = 0
        s.weak = True
        s.immune_until = self.now + 30000
        r.hp[i] = _round(r.max[i] * .2)
        r.last_damage_ms.pop(i, None)
        for index in range(len(r.faces[i])):
            r._last.pop((i, index), None)

    def modules(self, i, *, offline=False, failed=0, speed_offline=False, packet_loss=0.):
        """Latest referee link and module flags, consumed on the 2 Hz clock."""
        s = self.seats[i]
        if type(failed) is not int or not 0 <= failed <= 5:
            raise ValueError('无效离线模块数量')
        if not 0 <= packet_loss <= 1:
            raise ValueError('无效丢包率')
        s.packet_loss = packet_loss
        s.offline, s.failed_modules, s.speed_offline = offline, failed, speed_offline
        if offline:
            s.clear_zones()
            self.league.clear_seat(i)
            self.ref.in_supply_zone[i] = False
            if s.disabled_since is None:
                s.disabled_since = self.now

    def yellow(self, i=None):
        """A missing seat denotes a bilateral yellow card (Table 6-2)."""
        offender = self.seats[i] if i is not None else None
        if offender is not None:
            offender.yellows += 1
            offender.yellow_rate = (offender.yellow_rate * 2
                                    if self.now - offender.last_yellow <= 30000 else .15)
            offender.last_yellow = self.now
        for j, s in enumerate(self.seats):
            if (offender and s.team != offender.team) or not self.live(j):
                continue
            rate = s.yellow_rate if i == j else .05
            self._lose(j, rate * s.stats.hp, attack=True, floor_hp=1)
            if i == j and s.stats == SENTRY:
                s.penalty_until = self.now + 2000
            elif s.stats != SENTRY:
                s.blind_until = max(self.now, s.blind_until) + (5000 if i == j else 2000)
        if offender and offender.yellows >= 3:
            self.red(i)

    def linked(self, i, active):
        # R43 requires a referee determination of intentional attachment.
        s = self.seats[i]
        if active and s.linked_since is None:
            s.linked_since = self.now
            s.next_linked_card = self.now + 10000
        elif not active:
            s.linked_since = None

    def red(self, i):
        self.seats[i].ejected = True
        self._lose(i, self.ref.hp[i], attack=True)

    def tick(self, now):
        r = self.ref
        previous, self.now = self.now, now
        for i, s in enumerate(self.seats):
            while s.linked_since is not None and now > s.next_linked_card and not s.ejected:
                self.yellow(i)
                s.next_linked_card += 20000
            if r.hp[i] <= 0 and s.dead_since is None:
                self.death(i)
            if s.dead_since is not None:
                if s.offline:
                    s.dead_since += now - previous
                elif (not self.duel and not s.ejected and s.respawn_ms
                      and now - s.dead_since >= s.respawn_ms):
                    self._respawn(i)
            if s.heavy and self.live(i) and r.ammo[i] > 0 and s.packet_loss < .05:
                s.disabled_since = None
                s.posthumous = 0
                s.blocked_large = False
            if now // 100 != previous // 100:
                periods = now // 100 - previous // 100
                boosted = max(0, min(now // 100, s.cooling_until // 100) - previous // 100)
                if r.heat[i] > 0:
                    r.heat[i] = max(0., round(r.heat[i] - s.stats.cooling * (periods + boosted * .5) / 10, 8))
                if not r.heat[i]:
                    s.heat_locked = False
            if now // 500 != previous // 500:
                if s.offline:
                    seconds = now // 1000 - previous // 1000
                    self._lose(i, seconds * _round(.05 * s.stats.hp))
                elif s.failed_modules:
                    self._lose(i, (now // 500 - previous // 500) * 4 * s.failed_modules)

    def zones(self, positions, now):
        self.now = now
        previous, self._last_zone = self._last_zone, now
        r = self.ref
        for i, (position, s) in enumerate(zip(positions, self.seats, strict=True)):
            x, y = map(float, position[:2])
            if s.team:
                x, y = -x, -y
            home = supply(x, y)
            # Physical occupancy survives death, unlike the active supply bonus.
            entered = home and not r.in_supply_zone[i]
            r.in_supply_zone[i] = home
            if not self.live(i):
                # A new friendly-zone entry completes the timer. No grace,
                # remote card or other zone can activate a defeated robot.
                if not (entered and self.limp_home(i)):
                    continue
                self._respawn(i)
            if 3.5 <= x <= 6 and -4 <= y <= -2:
                if s.forbidden_since is None:
                    s.forbidden_since = now
                while now - s.forbidden_since > 3000:
                    self.yellow(i)
                    if not self.live(i):
                        break
                    s.forbidden_since += 10000
                if not self.live(i):
                    continue
            else:
                s.forbidden_since = None

            high = highland(x, y)
            remote = -2.325 <= x <= -1.5 and 3.06 <= y <= 3.86
            if home or remote:
                card = 'home' if home else 'remote'
                if s.tunnel_card and card != s.tunnel_card and now - s.tunnel_ms <= 3000:
                    s.cooling_until = now + 60000
                s.tunnel_card, s.tunnel_ms = card, now
            elif (high or (abs(x) <= 1.5 and abs(y) <= 1.5) or supply(-x, -y)
                  or (1.5 <= x <= 2.325 and -3.86 <= y <= -3.06)):
                s.tunnel_card = ''
            if high and not s.weak:
                s.high_until = now + GRACE_MS
            was_home = s.supply_until >= previous
            if home:
                s.activate_supply(now)
            active = now <= s.supply_until
            if not active or r.hp[i] >= r.max[i]:
                s.heal_credit = 0
                continue
            periods = now // 100 - previous // 100
            # Never pay for the interval before activation (including a
            # respawn on a supply pad exactly on a settlement boundary).
            if periods and was_home:
                rate = self.league.recovery(s.team)[0]
                s.heal_credit += r.max[i] * rate * periods / 10
                gain = _round(s.heal_credit)
                s.heal_credit -= gain
                r.hp[i] = min(r.max[i], r.hp[i] + gain)

    def result(self):
        hp = self.ref.team_hp([s.team for s in self.seats])
        return self.league.result(hp=hp, attack=self.attack, first_loss=self.first_loss,
                                  shots=self.shots, first_shot=self.first_shot,
                                  full=all(self.ref.hp[i] == s.stats.hp for i, s in enumerate(self.seats)))

    def snapshot(self, i):
        s, r = self.seats[i], self.ref
        reason = self.lock_reason(i)
        rate = 0 if self.duel else self.league.recovery(s.team)[0]
        respawn = 0
        if s.dead_since is not None and not self.duel and not s.ejected:
            respawn = max(0, s.dead_since + s.respawn_ms - self.now)
        return dict(role=s.stats.role, number=s.stats.number, ammo_max=s.total_allowance,
                    heat_max=s.stats.heat, cooling_per_s=s.stats.cooling * (1.5 if s.cooling_until > self.now else 1),
                    muzzle_limit=s.stats.speed, power_limit_w=s.stats.watts,
                    locked=bool(reason), lock_reason=reason, weak=s.weak, deaths=s.deaths,
                    permanent_lock=s.permanent_heat or s.speed_until == inf,
                    shield_s=max(0, s.immune_until - self.now)/1000, invulnerable=self.immune(i),
                    power_cut_s=max(0, s.chassis_until() - self.now)/1000,
                    video_blocked=s.heat_locked or s.blind_until > self.now or s.ejected or s.offline,
                    yellow_cards=s.yellows, ejected=s.ejected, offline=s.offline,
                    highland=s.high_until >= self.now, cooling_s=max(0, s.cooling_until - self.now)/1000,
                    respawn_s=respawn/1000, heal_rate=rate,
                    supply_active=s.supply_until >= self.now,
                    healing=s.supply_until >= self.now and self.live(i) and r.hp[i] < r.max[i],
                    coins=self.league.coins.get(s.side),
                    can_exchange=self.can_exchange(i), limp_home=self.limp_home(i))
