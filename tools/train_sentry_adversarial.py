"""Reproducible UL3 simulator evaluation and finite parameter search.

Run with python -m tools.train_sentry_adversarial. Scene access is confined
to the scripted Blue drivers and the independent evaluator. Red always goes
through Room's unmodified navigation and observation boundary.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path
import random
import sys
import tempfile

if __package__ in (None, ''):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from arena.sentry_bt import NullEngagementPolicy
from arena.session import Room
from arena.world import PERIOD, STOP


@dataclass(frozen=True)
class Trial:
    scenario: str
    seconds: int
    seed: int = 7
    relief: bool = False
    profile: str = 'mixed'
    vision: bool = True


def pose(world, seat):
    start = world.carts[seat].qpos_adr
    x, y, _, w, a, b, c = world.data.qpos[start:start+7]
    return float(x), float(y), math.atan2(2*(w*c+a*b), 1-2*(b*b+c*c))


class Blue:
    """Closed-loop chassis inputs. Route around the upper side of the highland."""

    def __init__(self, trial, seat):
        self.seat = seat
        self.style = trial.scenario
        rng = random.Random(trial.seed*10 + seat)
        self.phase = rng.uniform(-.8, .8)
        self.speed = rng.uniform(.40, .47) if seat == 3 else rng.uniform(.81, .88)
        self.route = ([(4.55, 1.85), (1.12, 1.88)] if seat == 3 else
                      [(5.38, 2.65), (.08, 2.68)])

    def target(self, t):
        wave = math.sin(.75*t+self.phase)
        if self.style == 'mirror':
            # Match the Red objective with small corrections about the origin.
            return .12+.24*wave, .2
        if self.style == 'blocker':
            return -.35, -1.35+.28*wave
        if self.style == 'flank':
            return -.83, .25+.86*wave
        # Paired runs alternate between the pad and its northern approach.
        # This permits recapture under the league's two-second grace rule.
        phase = (t+self.phase) % 34
        y = 2.12 if phase >= 23 else .82+.25*wave
        if self.style == 'heal' and t >= 42:
            y = 2.15
        return ((.74 if self.seat == 3 else -.52)+.21*wave, y)

    def drive(self, world, t):
        x, y, yaw = pose(world, self.seat)
        if self.route and math.dist((x, y), self.route[0]) < .22:
            self.route.pop(0)
        tx, ty = self.route[0] if self.route else self.target(t)
        angle = math.atan2(ty-y, tx-x)-yaw
        speed = min(self.speed, .85*math.hypot(tx-x, ty-y))
        return speed*math.cos(angle), speed*math.sin(angle), 0., True, False


def forbidden(x, y, radius):
    # Independent swept disk check for the two platforms and both tunnels.
    for side in (-1, 1):
        dx = max(0., -3.5-side*x, side*x+1.5)
        for low, high in ((-1., 3.06), (3.06, 3.86)):
            dy = max(0., low-side*y, side*y-high)
            if math.hypot(dx, dy) <= radius:
                return True
    return False


def setup(folder, trial):
    room = Room('ul3', folder, profile=trial.profile,
                engagement_policy=None if trial.vision else NullEngagementPolicy())
    room.pending_relief = trial.relief
    room.load()
    for msg in (dict(type='_join'), dict(type='seat', i=0),
                dict(type='navigation', seat=0, enabled=True, mode='autonomous')):
        room.command('red', msg, 0.)
    return room


def run(trial, params=None, trace=False):
    with tempfile.TemporaryDirectory() as folder:
        room = setup(folder, trial)
        return evaluate(room, trial, params, trace)


def evaluate(room, trial, params, trace):
    world, slot = room.world, room.navigation
    nav, ref = slot.tracker, world.referee
    if params:
        (nav.cruise_limit, nav.rotation_limit, nav.exit_margin, nav.hold_offset,
         nav.spin_margin, retreat, resume) = params
        slot.driver.bt.retreat, slot.driver.bt.resume = retreat, resume
    blue = [] if trial.scenario == 'breakout' else [Blue(trial, 3)]
    if trial.scenario in ('rush', 'heal'):
        blue.append(Blue(trial, 4))
    moves = [STOP]*6
    radius = world.carts[0].calibration.footprint_radius_m
    home = anchor = pose(world, 0)[:2]
    last = pose(world, 0)[2]
    rotation = 0.
    stats = dict(damage=None, exit=None, center=None, stalls=0, control=0, blue_control=0, presence=0,
                 contest=0, supply=None, healed=None, reexit=None, recapture=None,
                 violations=0, collisions=0, blue_entries=[])
    roots = {car.body_id: i for i, car in enumerate(world.carts)}
    seats = [roots.get(root, -1) for root in world.model.body_rootid[world.model.geom_bodyid]]
    touching = False
    for step in range(round(trial.seconds/PERIOD)):
        t = step*PERIOD
        if trial.scenario == 'heal' and 16 <= t <= 22 and step % 250 == 0:
            # Controlled pressure fixture, independent of visibility and aim.
            ref.hp[0] = min(ref.hp[0], ref.max[0]*(1.-.05*(1+(step-8000)//250)))
            ref.last_damage_ms[0] = step*2
            if ref.hp[0] <= .35*ref.max[0] + 1e-6:
                stats['damage'] = t
        if step % 10 == 0:
            for bot in blue:
                moves[bot.seat] = bot.drive(world, t)
        moves[0] = slot.step(world, STOP)
        owner = world.league.zones[1]['owner']
        world.step(moves)
        now = round((step+1)*PERIOD, 3)
        x, y, yaw = pose(world, 0)
        xy = x, y
        dist = math.dist(home, xy)
        if math.dist(anchor, xy) >= .12:
            anchor, rotation = xy, 0.
        rotation += abs(math.remainder(yaw-last, math.tau))
        last = yaw
        if dist < 1.2 and rotation >= math.tau:
            stats['stalls'] += 1
            rotation -= math.tau
        if dist >= 1.2 and stats['exit'] is None:
            stats['exit'] = now
        inside = max(abs(x), abs(y)) <= 1.5
        if inside:
            stats['presence'] += 1
            if stats['center'] is None:
                stats['center'] = now
        stats['violations'] += int(forbidden(x, y, radius))
        contact = any((seats[i] == 0 and seats[j] > 0) or (seats[j] == 0 and seats[i] > 0)
                      for i, j in world.data.contact.geom)
        stats['collisions'] += int(contact and not touching)
        touching = contact
        if (step+1) % 500 == 0:
            stats['control'] += int(owner == 'red')
            stats['blue_control'] += int(owner == 'blue')
            zone = world.league.zones[1]
            stats['contest'] += int(len(zone['active']) == 2)
            if trace:
                print(int(now), *(tuple(round(v, 2) for v in pose(world, i)[:2]) for i in (0, 3, 4)),
                      nav.state, nav.fsm, tuple(round(v, 2) for v in nav.goal) if nav.goal else None,
                      round(nav.grid.clearance, 2), len(nav.path), ref.hp[0], zone['owner'], flush=True, file=sys.stderr)
        for bot in blue:
            if bot.seat not in stats['blue_entries'] and max(map(abs, pose(world, bot.seat)[:2])) <= 1.5:
                stats['blue_entries'].append(bot.seat)
        if trial.scenario == 'heal' and now > 22:
            if ref.in_supply_zone[0] and stats['supply'] is None:
                stats['supply'] = now
            if stats['supply'] and ref.hp[0] >= .9*ref.max[0] and not stats['healed']:
                stats['healed'] = now
            if stats['healed'] and dist >= 1.2 and not stats['reexit']:
                stats['reexit'] = now
            if (stats['reexit'] and inside and world.league.zones[1]['owner'] == 'red'
                    and not stats['recapture']):
                stats['recapture'] = now
        if world.ended:
            break
    stats['presence'] = round(stats['presence']*PERIOD, 3)
    return dict(**asdict(trial), **stats, params=params)


def suite(seeds, seconds):
    yield Trial('breakout', 25)
    yield Trial('breakout', 25, relief=True)
    yield Trial('rush', 45)
    yield Trial('heal', 75)
    for seed in seeds:
        for style in ('rush', 'flank', 'blocker', 'mirror'):
            yield Trial(style, seconds, seed, relief=seed % 2 == 0)


# Joint candidates keep the public low-HP and recovery guarantees.
# Speed, accumulated radians, swept margin, hold radius, spin margin, HP gates.
CANDIDATES = (
    (1.05, 4.2, .065, .98, .55, .40, .90),
    (.90, 3.6, .075, .85, .65, .42, .92),
    (1.10, 4.6, .060, 1.05, .50, .40, .95),
    (1.00, 3.9, .070, .90, .60, .41, .90),
    (1.10, 4.6, .060, 1.05, .50, .40, .90),
)


def score(rows):
    # Lexicographic selection prevents control seconds buying a violation.
    failures = sum(r['violations'] + r['collisions'] + r['stalls'] for r in rows)
    missing = sum((r['exit'] or math.inf) > 6 or r['center'] is None or
                  (r['scenario'] == 'breakout' and r['center'] > 18) or
                  (r['scenario'] == 'heal' and not r['recapture']) or
                  (r['seconds'] >= 45 and not r['control']) for r in rows)
    # Use the worst control balance first so an easy match cannot mask a loss.
    margins = [r['control']-r['blue_control'] for r in rows]
    return (-failures, -missing, min(margins), sum(margins),
            round(sum(r['presence'] for r in rows), 3))


def worker(job):
    return run(*job)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seeds', nargs='+', type=int, default=[7, 24])
    parser.add_argument('--seconds', type=int, default=60)
    parser.add_argument('--jobs', type=int, default=4)
    parser.add_argument('--sweep', action='store_true', help='rank joint parameter sets on the same trials')
    parser.add_argument('--trace', action='store_true')
    parser.add_argument('--scenario', choices=['breakout', 'rush', 'heal', 'flank', 'blocker', 'mirror'])
    parser.add_argument('--relief', action='store_true')
    args = parser.parse_args()
    trials = list(suite(args.seeds, args.seconds))
    if args.jobs < 1 or not 1 <= args.seconds <= 300:
        parser.error('Use positive jobs and a duration between 1 and 300 seconds.')
    if args.relief and not args.scenario:
        parser.error('--relief applies to a single --scenario. The suite includes both floors.')
    if args.scenario:
        trials = [Trial(args.scenario, args.seconds, seed, args.relief) for seed in args.seeds]
    candidates = CANDIDATES if args.sweep else (None,)
    jobs = [(trial, params, args.trace) for params in candidates for trial in trials]
    with ProcessPoolExecutor(args.jobs) as pool:
        results = []
        for result in pool.map(worker, jobs):
            print(json.dumps(result), flush=True)
            results.append(result)
    if args.sweep:
        ranking = [(score([r for r in results if r['params'] == p]), p) for p in candidates]
        print(json.dumps(dict(ranking=sorted(ranking, reverse=True))), file=sys.stderr)


if __name__ == '__main__':
    main()
