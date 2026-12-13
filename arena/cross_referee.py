"""The referee model of the RoboMaster 2027 season.

The rules manual V1.0.0 (20261015) decides what a hit is worth:

* table 5-1: an armor module only detects a projectile when the normal
  component of the contact speed is above 12 m/s for a 17 mm projectile and
  above 8 m/s for a 42 mm projectile;
* table 5-2: a detected hit costs 20 hit points with a 17 mm projectile and
  200 with a 42 mm projectile, whatever the speed of the hit;
* 5.1.1: the smallest detection interval is 50 ms for a 17 mm projectile and
  200 ms for a 42 mm projectile;
* table 5-3: a projectile that leaves the launcher faster than the shooting
  speed limit locks the launcher;
* 5.1.3: every shot adds heat and the launcher locks when the heat passes
  its limit.

A projectile covers more than its own diameter on a 2 ms step, so a hit is
found by testing the flight segment of the projectile against the armor
module. The 2027 season gives a robot a single pool of hit points, so a
detected hit is taken from that pool.
"""
from math import isfinite

import numpy as np

MAX_HITS = 32
COOLING_PERIOD_MS = 100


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


class Referee:
    """Hit points, firing heat and the launcher locks of the 2027 season.

    One referee serves the whole room: it holds the hit point pool of every
    vehicle, the heat of every launcher and the ledger of the scored hits.
    """

    def __init__(self, spec):
        self.spec = spec
        self.scoring = spec['scoring']
        self.robot = spec['robot']
        self.plates = spec['armor']['plates']
        self.reset()

    # -- lifecycle --------------------------------------------------------
    def reset(self):
        """Restore every vehicle to its starting hit points and heat."""
        self.hp = {}
        self.max = {}
        self.heat = {}
        self.locks = {}
        self.hits = []
        self._last = {}
        self._cooled = 0
        self.cars = {}

    def register(self, car, projectile_type):
        """Bind one vehicle and give it the starting hit points."""
        self.cars[car] = projectile_type
        self.hp[car] = float(self.robot['hp'])
        self.max[car] = float(self.robot['hp'])
        self.heat[car] = 0.
        self.locks.pop(car, None)

    def track(self, car, projectile_type):
        """Record the projectile type a vehicle carries."""
        self.cars[car] = projectile_type

    # -- firing heat and the launcher locks --------------------------------
    def _projectile(self, car):
        return self.cars.get(car, 'small')

    def can_fire(self, car):
        """The launcher of one vehicle may shoot when no lock is active."""
        return car not in self.locks

    def shot(self, car, projectile_type, muzzle_speed, now_ms):
        """One projectile left the launcher.

        The referee adds the heat of the shot and checks the shooting speed
        against the limit of the rules.
        """
        self.heat[car] = self.heat.get(car, 0.) + float(self.scoring['heat_per_shot'][projectile_type])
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
        limit = float(self.robot['heat_max'])
        if heat <= limit:
            return
        margin = float(self.scoring['heat_q2_margin'][projectile_type])
        if heat > limit+margin:
            self.locks[car] = dict(reason='heat', permanent=True, until_ms=None)
        elif not self.locks.get(car, {}).get('permanent'):
            self.locks.setdefault(car, dict(reason='heat', permanent=False, until_ms=None))

    def tick(self, now_ms):
        """Cool the launchers at 10 Hz and release the expired locks."""
        if now_ms - self._cooled < COOLING_PERIOD_MS:
            return
        self._cooled = now_ms
        cooling = float(self.robot['heat_cooling_per_s'])/10.
        for car in list(self.heat):
            self.heat[car] = max(0., self.heat.get(car, 0.)-cooling)
            lock = self.locks.get(car)
            if not lock or lock.get('permanent'):
                continue
            if lock['reason'] == 'heat':
                if self.heat[car] <= 0.:
                    self.locks.pop(car, None)
            elif lock['reason'] == 'speed' and lock.get('until_ms') is not None:
                if now_ms >= lock['until_ms']:
                    self.locks.pop(car, None)

    # -- reporting --------------------------------------------------------
    def snapshot(self, car):
        """Hit points, heat and lock state of one vehicle."""
        value = self.hp.get(car, 0.)
        lock = self.locks.get(car)
        return dict(hp=round(value, 2), max=round(self.max.get(car, 0.), 2),
                    dead=value <= 0.,
                    heat=round(self.heat.get(car, 0.), 2),
                    heat_max=float(self.robot['heat_max']),
                    locked=lock is not None,
                    lock_reason=lock['reason'] if lock else None)

    def team_hp(self, teams):
        """Total hit points per side, indexed like the team list."""
        totals = [0., 0.]
        for car, value in self.hp.items():
            if 0 <= car < len(teams):
                totals[teams[car]] += value
        return [round(v, 2) for v in totals]

    def frame(self, teams):
        """The referee block published with every simulation frame."""
        return dict(hits=list(self.hits), hp=self.team_hp(teams),
                    cars=[self.snapshot(i) for i in range(len(teams))])

    # -- scoring ----------------------------------------------------------
    def damage(self, car, projectile_type):
        """The hit point cost of one detected hit."""
        return float(self.scoring['damage_base'][projectile_type])

    def scan(self, data, carts, now_ms):
        """Score every new hit of a projectile on an armor module.

        Call this after the integration step so the flight segment of the
        projectile covers the whole step.
        """
        events = []
        for shooter, cart in enumerate(carts):
            if self.hp.get(shooter, 0.) <= 0.:
                continue
            projectile_type = self._projectile(shooter)
            minimum = float(self.scoring['min_normal_speed_mps'][projectile_type])
            interval = float(self.scoring['detection_interval_ms'][projectile_type])
            for index, body in enumerate(cart.projectile_bodies):
                start = cart.ball_prev[index]
                # The split step leaves xpos at the start of the step, so the
                # integrated state gives the end of the flight segment.
                end = data.qpos[cart.projectile_qpos[index]:cart.projectile_qpos[index]+3]
                if not np.all(np.isfinite(end)):
                    continue
                velocity = data.qvel[cart.projectile_dofs[index]:cart.projectile_dofs[index]+3]
                for target, other in enumerate(carts):
                    if target == shooter:
                        continue
                    for plate in other.armor_world(data):
                        if _face_hit(start, end, plate) is None:
                            continue
                        normal = plate['normal']
                        speed = abs(float(velocity @ normal))
                        if speed <= minimum:
                            continue
                        key = (shooter, target, plate['index'])
                        last = self._last.get(key)
                        if last is not None and now_ms-last < interval:
                            continue
                        self._last[key] = now_ms
                        value = self.damage(target, projectile_type)
                        self.hp[target] = max(0., self.hp.get(target, 0.)-value)
                        events.append(dict(t=round(now_ms/1000., 3), shooter=shooter,
                                           target=target, plate=self.plates[plate['index']]['name'],
                                           projectile=projectile_type,
                                           speed=round(speed, 3), damage=round(value, 2),
                                           hp=round(self.hp[target], 2),
                                           effective=True))
                        break
        if events:
            self.hits.extend(events)
            del self.hits[:-MAX_HITS]
        return events
