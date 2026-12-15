"""MuJoCo referee event adapter.

Formal RMUL rounds bind a Match ledger on reset. UC, unbound rig tests and
free practice retain the original vehicle-specific rules. Segment tests and
per-module intervals are common to both rule sets (RMUL Tables 3-7 and 3-8).
"""
from math import hypot

import mujoco as mj
import numpy as np

from .cross import FLIGHT, point_velocity
from .terrain import spawns
from .rmul import Match
from .league import AMMO_LOT, LOT_GOLD

SOLIDS = np.array([1, 0, 0, 0, 0, 0], dtype=np.uint8)
MAX_HITS = 32
COOLING_PERIOD_MS = 100
SUPPLY_RADIUS_M = .4
HEAL_PER_PERIOD = 4.
DAMAGE_PAUSE_MS = 1000
EMPTY_REFILL_MS = 1000


def supply_centers(relief=False):
    """UL3 training layout, shared with the navigation supply waypoint."""
    x, y = spawns('ul3', relief=relief)[0][:2]
    return ((x, y), (-x, -y))


def _face_hit(start, end, plate):
    """Return the crossing point when the segment crosses the attacked face.

    The rules call the outer surface of an armor module its attacked face,
    so a hit is a crossing of that surface inside its rectangle and not an
    intersection with the body of the module.
    """
    normal = plate['normal']
    span = float((end-start) @ normal)
    # A hit is a crossing of the outer surface from outside, so the segment
    # has to run against the outward normal. A projectile that passes under a
    # module and leaves through the opposite face is not a hit on that face.
    if span > -1e-12:
        return None
    face = plate['face']
    fraction = float((face-start) @ normal)/span
    if not 0. <= fraction <= 1.:
        return None
    point = start + fraction*(end-start)
    offset = point-face
    if abs(float(offset @ plate['tangent'])) > plate['half'][0]:
        return None
    if abs(float(offset @ plate['up'])) > plate['half'][1]:
        return None
    return point


def _obstacle(model, data, root, start, direction, length):
    """Find the first solid surface on the finite ray outside the shooter's tree."""
    gid = np.empty(1, dtype=np.int32)
    offset = 0.
    while offset <= length:
        t = mj.mj_ray(model, data, start + direction*offset, direction, SOLIDS, True, root, gid)
        if t < 0. or offset + t > length:
            break
        if model.body_rootid[model.geom_bodyid[gid[0]]] != root:
            return offset + t, int(gid[0])
        offset += t + 1e-7
    return None, None


class Referee:
    """Hit points, firing heat and the launcher locks of the 2027 season.

    One referee serves the whole room: it holds the hit point pool of every
    vehicle, the heat of every launcher and the ledger of the scored hits.
    """

    def __init__(self, spec, *, free=False, respawn_delay_s=5., friendly_fire=False, relief=False,
                 on_buy_revive=None):
        self.free = free
        self.on_buy_revive = on_buy_revive
        self.respawn_delay_s = respawn_delay_s
        self.friendly_fire = friendly_fire
        self.supply_centers = supply_centers(relief)
        self.spec = spec
        self.scoring = spec['scoring']
        self.robot = spec['robot']
        self.plates = spec['armor']['plates']
        self.heat_mode = 'standard'
        self.hidden_solids = np.empty(0, dtype=int)
        self._panel_seats = {}
        self.reset()

    def _heat_limits(self, car):
        robot = self.robots[car]
        if not self.capacity[car]:
            return 0., 0.
        if self.free and self.heat_mode == 'practice':
            return 400., 60.
        return float(robot['heat_max']), float(robot['heat_cooling_per_s'])

    def set_heat_mode(self, mode):
        if mode not in ('standard', 'practice'):
            raise ValueError('无效热量模式')
        self.heat_mode = mode
        if mode == 'practice':
            for car in list(self.locks):
                if self.locks[car].get('reason') == 'heat' and not self.locks[car].get('permanent'):
                    del self.locks[car]

    # -- lifecycle --------------------------------------------------------
    def bind_field(self, model):
        """Normalize imported collision groups only in this combat model."""
        solid = (model.geom_contype != 0) | (model.geom_conaffinity != 0)
        model.geom_group[solid] = 0
        self.hidden_solids = np.flatnonzero(solid & (model.geom_rgba[:, 3] == 0.))
        self._panel_seats = {}
        names = {plate.get('box_name') or f"panel{plate['box']}" for plate in self.plates}
        for gid in range(model.ngeom):
            name = model.geom(gid).name
            if name and name.startswith('cart_'):
                _, seat, part = name.split('_', 2)
                if part in names:
                    self._panel_seats[gid] = int(seat)
        self._is_panel = np.zeros(model.ngeom, dtype=bool)
        self._is_panel[list(self._panel_seats)] = True

    def collisions(self, model, data, now_ms):
        """One collision report on contact onset, independent of manifold size."""
        pairs = data.contact.geom
        active = set()
        rows, columns = np.nonzero(self._is_panel[pairs])
        for row, column in zip(rows, columns):
            if data.contact.dist[row] > 0:
                continue
            panel = int(pairs[row, column])
            other = pairs[row, 1-column]
            if model.body_rootid[model.geom_bodyid[panel]] != model.body_rootid[model.geom_bodyid[other]]:
                active.add(panel)
        for panel in active - self._touching:
            if now_ms - self._collision_ms.get(panel, -50) >= 50:
                self.match.impact(self._panel_seats[panel], 2)
                self._collision_ms[panel] = now_ms
        self._touching = active

    def reset(self, league=None, teams=(), profile=None):
        """Restore every vehicle to its starting hit points and heat."""
        self.ammo_max = int(self.robot['ammo_free' if self.free else 'ammo_initial'])
        self._touching = set()
        self._collision_ms = {}
        self.ammo = {}
        self.capacity = {}
        self.robots = {}
        self.faces = {}
        self._respawn_at = {}
        self._now_ms = 0
        self.hp = {}
        self.max = {}
        self.heat = {}
        self.locks = {}
        self.hits = []
        self._last = {}
        self._cooled = 0
        self.last_damage_ms = {}
        self.in_supply_zone = {}
        self._empty_since = {}
        self._zone_ms = 0
        self.cars = {}
        self.match = (Match(self, league, teams, profile)
                      if not self.free and league and league.field in ('ul1', 'ul3') else None)

    def register(self, car, projectile_type, spec=None):
        """Bind one vehicle and give it the starting hit points."""
        self.cars[car] = projectile_type
        spec = spec or self.spec
        robot = self.robots[car] = spec['robot']
        self.faces[car] = spec['armor']['plates']
        if self.match:
            stats = self.match.seats[car].stats
            self.capacity[car] = stats.allowance
            self.max[car] = stats.hp
        else:
            self.capacity[car] = int(robot['ammo_free' if self.free else 'ammo_initial'])
            self.max[car] = float(robot['hp'])
        self.revive(car)

    def revive(self, car):
        self.last_damage_ms.pop(car, None)
        self._empty_since.pop(car, None)
        self.in_supply_zone.setdefault(car, False)
        self.hp[car] = self.max[car]
        self.ammo[car] = self.capacity[car]
        self._respawn_at.pop(car, None)
        for index in range(len(self.faces[car])):
            self._last.pop((car, index), None)
        self.heat[car] = 0.
        self.locks.pop(car, None)

    def track(self, car, projectile_type):
        """Record the projectile type a vehicle carries."""
        self.cars[car] = projectile_type

    def _shop_seat(self, car, now_ms):
        m = self.match
        if (self.free or not m or not m.running_ul3(now_ms)
                or type(car) is not int or car not in self.hp):
            raise ValueError('仅限进行中的 UL3 正赛驾驶席')
        return m.seats[car]

    def _check_buyer(self, car, team, now_ms):
        seat = self._shop_seat(car, now_ms)
        if now_ms != self.match.now:
            raise ValueError('比赛时间已变化')
        if team != seat.side and (type(team) is not int or team != seat.team):
            raise ValueError('只能为己方车辆购买')

    def buy_revive_cost(self, car, now_ms):
        self._shop_seat(car, now_ms)
        return self.match.revive_cost(car, now_ms)

    def buy_revive(self, car, team, now_ms):
        self._check_buyer(car, team, now_ms)
        cost = self.match.buy_revive(car, now_ms)
        if self.on_buy_revive:
            self.on_buy_revive(car)
        return cost

    def buy_ammo_cost(self, car, amount, now_ms):
        self._shop_seat(car, now_ms)
        if not self.match.infantry_launcher(car):
            raise ValueError('仅限装有 17 mm 发射机构的步兵')
        if type(amount) is not int or amount <= 0 or amount % AMMO_LOT:
            raise ValueError(f'购买数量必须是 {AMMO_LOT} 的正整数倍')
        return amount // AMMO_LOT * LOT_GOLD

    def buy_ammo(self, car, team, amount, now_ms):
        self._check_buyer(car, team, now_ms)
        self.buy_ammo_cost(car, amount, now_ms)
        return self.match.exchange(car, amount // AMMO_LOT)

    # -- firing heat and the launcher locks --------------------------------
    def _projectile(self, car):
        return self.cars.get(car, 'small')

    def can_fire(self, car):
        """The launcher of one vehicle may shoot when no lock is active."""
        return (self.hp.get(car, 0.) > 0. and self.ammo.get(car, 0) > 0
                and (not self.match.lock_reason(car) if self.match else car not in self.locks))

    def shot(self, car, projectile_type, muzzle_speed, now_ms):
        """One projectile left the launcher.

        The referee adds the heat of the shot and checks the shooting speed
        against the limit of the rules.
        """
        if self.match and self.match.seats[car].heavy and projectile_type == 'large':
            self.match.report_large(car)
        if not self.can_fire(car):
            return self.heat.get(car, 0.)
        self.ammo[car] -= 1
        self.heat[car] = self.heat.get(car, 0.) + float(self.scoring['heat_per_shot'][projectile_type])
        if self.match:
            self.match.shot(car, muzzle_speed, now_ms)
            return self.heat[car]
        limit = float(self.scoring['muzzle_speed_limit_mps'][projectile_type])
        if muzzle_speed > limit:
            self._lock_speed(car, muzzle_speed-limit, now_ms)
        self._check_heat(car, projectile_type)
        return self.heat[car]

    def _lock_speed(self, car, excess, now_ms):
        """Table 5-3: a too fast projectile locks the launcher."""
        for bound, seconds in self.scoring['speed_lock'][self._projectile(car)]:
            if bound is None or excess < bound:
                if seconds is None:
                    self.locks[car] = dict(reason='speed', permanent=True, until_ms=None)
                else:
                    self.locks[car] = dict(reason='speed', permanent=False,
                                           until_ms=now_ms+int(float(seconds)*1000))
                return

    def _check_heat(self, car, projectile_type):
        """5.1.3: too much heat locks the launcher."""
        heat = self.heat.get(car, 0.)
        limit, _ = self._heat_limits(car)
        if heat <= limit:
            return
        margin = float(self.scoring['heat_q2_margin'][projectile_type])
        if heat > limit+margin:
            self.locks[car] = dict(reason='heat', permanent=True, until_ms=None)
        elif not self.locks.get(car, {}).get('permanent'):
            self.locks.setdefault(car, dict(reason='heat', permanent=False, until_ms=None))

    def _death(self, car, now_ms):
        if self.free:
            self._respawn_at.setdefault(car, now_ms + round(self.respawn_delay_s * 1000))

    def tick(self, now_ms):
        """Use match time for respawns, timed penalties and 10 Hz cooling."""
        previous = self._now_ms
        self._now_ms = now_ms
        if self.match:
            self.match.tick(now_ms)
            return
        periods = (now_ms - self._cooled) // COOLING_PERIOD_MS
        self._cooled += periods * COOLING_PERIOD_MS
        for car in self.hp:
            if self.free and self.hp[car] <= 0:
                self._death(car, previous)
                if now_ms >= self._respawn_at[car]:
                    self.revive(car)
            if periods:
                _, cooling_per_s = self._heat_limits(car)
                cooling = cooling_per_s * periods / 10.
                self.heat[car] = max(0., round(self.heat[car]-cooling, 8))
            lock = self.locks.get(car)
            if not lock or lock['permanent']:
                continue
            if lock['reason'] == 'heat' and self.heat[car] <= 0.:
                del self.locks[car]
            elif lock['reason'] == 'speed' and now_ms >= lock['until_ms']:
                del self.locks[car]
                self._check_heat(car, self._projectile(car))

    def _under_fire(self, car):
        last = self.last_damage_ms.get(car)
        return last is not None and self._now_ms - last < DAMAGE_PAUSE_MS

    def _recovering(self, car):
        return self.in_supply_zone[car] and self.hp[car] > 0 and not self._under_fire(car)

    def update_zones(self, occupant_positions, teams, now_ms):
        """Sample UL3 chassis centres in seat order, after scoring this step."""
        self._now_ms = now_ms
        if self.match:
            if not self.match.duel:
                self.match.zones(occupant_positions, now_ms)
            return
        period = now_ms // COOLING_PERIOD_MS
        previous = self._zone_ms // COOLING_PERIOD_MS
        self._zone_ms = now_ms
        for car, (position, team) in enumerate(zip(occupant_positions, teams, strict=True)):
            x, y = self.supply_centers[team]
            inside = hypot(position[0] - x, position[1] - y) <= SUPPLY_RADIUS_M + 1e-9
            was_inside = self.in_supply_zone[car]
            self.in_supply_zone[car] = inside
            if not self._recovering(car):
                self._empty_since.pop(car, None)
                continue
            # Only credit elapsed boundaries observed inside the friendly bay.
            first = previous + 1 if was_inside else period
            if car in self.last_damage_ms:
                ready = self.last_damage_ms[car] + DAMAGE_PAUSE_MS
                first = max(first, (ready + COOLING_PERIOD_MS - 1) // COOLING_PERIOD_MS)
            if period > previous and period >= first:
                gain = HEAL_PER_PERIOD * (period - first + 1)
                self.hp[car] = min(self.max[car], self.hp[car] + gain)
            if self.capacity[car] and self.ammo[car] == 0:
                since = self._empty_since.setdefault(car, now_ms)
                if now_ms - since >= EMPTY_REFILL_MS:
                    self.ammo[car] = self.capacity[car]
                    del self._empty_since[car]
            else:
                self._empty_since.pop(car, None)

    # -- reporting --------------------------------------------------------
    def snapshot(self, car):
        """Hit points, heat and lock state of one vehicle."""
        value = self.hp.get(car, 0.)
        lock = self.locks.get(car)
        heat_max, cooling = self._heat_limits(car)
        state = dict(hp=round(value, 2), max=round(self.max.get(car, 0.), 2),
                    dead=value <= 0., ammo=self.ammo[car], ammo_max=self.capacity[car],
                    in_supply_zone=self.in_supply_zone[car],
                    healing=self._recovering(car) and value < self.max[car],
                    last_damage_ms=self.last_damage_ms.get(car), under_fire=self._under_fire(car),
                    respawn_s=max(0., (self._respawn_at.get(car, self._now_ms) - self._now_ms)/1000.),
                    heat=round(self.heat.get(car, 0.), 2),
                    heat_max=heat_max, heat_cooling_per_s=cooling,
                    locked=lock is not None,
                    lock_reason=lock['reason'] if lock else None)
        if self.match:
            m = self.match
            state.update(m.snapshot(car))
            state['heat_cooling_per_s'] = state['cooling_per_s']
            gold = state['coins']
            price = m.revive_cost(car, m.now)
            packs = not m.duel and m.infantry_launcher(car)
            state.update(team_gold=gold, buy_revive_cost=price,
                         can_buy_revive=price > 0 and gold >= price,
                         buy_ammo_cost=LOT_GOLD if packs else 0, buy_ammo_pack=AMMO_LOT if packs else 0,
                         can_buy_ammo=packs and state['can_exchange'])
        return state

    def team_hp(self, teams):
        """UL3 totals count live robots only (Table 2-1). UL1 compares individual HP."""
        totals = [0., 0.]
        for car, value in self.hp.items():
            if self.match and not self.match.duel and not self.match.live(car):
                continue
            if 0 <= car < len(teams):
                totals[teams[car]] += value
        return [round(v, 2) for v in totals]

    def frame(self, teams):
        """The referee block published with every simulation frame."""
        info = dict(hits=list(self.hits), hp=self.team_hp(teams),
                    cars=[self.snapshot(i) for i in range(len(teams))])
        if self.match:
            info.update(attack=self.match.attack.copy(), shots=self.match.shots.copy(),
                        coins=self.match.league.coins.copy(), team_gold=self.match.league.coins.copy())
        return info

    # -- scoring ----------------------------------------------------------
    def damage(self, car, projectile_type):
        """The hit point cost of one detected hit."""
        return float(self.scoring['damage_base'][projectile_type])

    def _nearest_armor(self, data, carts, teams, shooter, start, end, length, armor):
        """Return the first eligible face, independent of seat ordering."""
        nearest = None
        for target, other in enumerate(carts):
            if shooter == target or (not self.friendly_fire and teams[shooter] == teams[target]):
                continue
            # Conservative bounding sphere around all CAD armor faces.
            delta = data.xpos[other.body_id] - start
            if delta @ delta > (other.armor_radius + length)**2:
                continue
            if target not in armor:
                armor[target] = other.armor_world(data)
            for plate in armor[target]:
                point = _face_hit(start, end, plate)
                if point is None:
                    continue
                t = float(np.linalg.norm(point-start))
                if nearest is None or t < nearest[0]:
                    nearest = t, target, plate, point
        return nearest

    def _score(self, model, data, carts, shooter, target, plate, point, velocity, now_ms):
        """Only an effective contact starts this module's detection interval."""
        relative = velocity - point_velocity(model, data, carts[target].body_id, point)
        speed = abs(float(relative @ plate['normal']))
        kind = self._projectile(shooter)
        key = target, plate['index']
        interval = self.scoring['detection_interval_ms'][kind]
        if (speed <= self.scoring['min_normal_speed_mps'][kind]
                or (key in self._last and now_ms - self._last[key] < interval)):
            return None
        damage = self.damage(target, kind)
        if self.match:
            if kind == 'large' and self.match.large_blocked(shooter):
                return None
            damage = self.match.impact(target, damage, shooter)
            if not damage:
                return None
        else:
            self.hp[target] = max(0., self.hp[target]-damage)
            self.last_damage_ms[target] = now_ms
            self._empty_since.pop(target, None)
            if self.hp[target] <= 0.:
                self._death(target, now_ms)
        self._last[key] = now_ms
        return dict(t=round(now_ms/1000., 3), shooter=shooter, target=target,
                    plate=self.faces[target][plate['index']]['name'], projectile=kind,
                    speed=round(speed, 3), damage=round(damage, 2),
                    hp=round(self.hp[target], 2), effective=True)

    def scan(self, model, data, carts, teams, now_ms):
        """Resolve each integrated segment once, including shots by disabled cars."""
        self._now_ms = now_ms
        if self.match:
            self.collisions(model, data, now_ms)
        if not any(FLIGHT in cart.ball_stage for cart in carts):
            return []
        if not self.hidden_solids.size:
            return self._scan(model, data, carts, teams, now_ms)
        # mj_ray ignores zero-alpha geoms even when their group is selected.
        # UC's invisible contact proxies must stay hidden for camera rendering.
        alpha = model.geom_rgba[:, 3]
        alpha[self.hidden_solids] = 1.
        try:
            return self._scan(model, data, carts, teams, now_ms)
        finally:
            alpha[self.hidden_solids] = 0.

    def _scan(self, model, data, carts, teams, now_ms):
        events = []
        armor = {}
        for shooter, cart in enumerate(carts):
            for index in cart.flying():
                start = cart.ball_prev[index]
                q = cart.projectile_qpos[index]
                end = data.qpos[q:q+3]
                segment = end - start
                length = float(np.linalg.norm(segment))
                if length < 1e-9:
                    continue
                direction = segment / length
                distance, gid = _obstacle(model, data, cart.body_id, start, direction, length)
                nearest = self._nearest_armor(data, carts, teams, shooter, start, end, length, armor)
                cart.flight_age[index] += cart.dt
                cart.flight_distance[index] += length
                if nearest is None:
                    # A miss over the boundary can fall forever outside the floor.
                    if distance is not None or cart.flight_age[index] >= cart.geometry['flight_timeout']:
                        cart.recycle(data, index)
                    continue
                t, target, plate, point = nearest
                dof = cart.projectile_dofs[index]
                velocity = data.qvel[dof:dof+3].copy()
                cart.recycle(data, index)
                if distance is not None and distance < t - .001 and gid != plate['geom']:
                    continue
                if self.hp[target] <= 0.:
                    continue
                event = self._score(model, data, carts, shooter, target, plate, point, velocity, now_ms)
                if event:
                    events.append(event)
        if events:
            self.hits.extend(events)
            del self.hits[:-MAX_HITS]
        return events
