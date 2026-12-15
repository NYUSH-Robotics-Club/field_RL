"""Desktop control-zone scoring subset. See docs/rules.md for scope and sources."""
from math import isfinite

_SECONDS = {"ul1": 120, "ul3": 300, "uc": 420}
_TEAMS = ("red", "blue")
_OPPONENT = {"red": "blue", "blue": "red"}
_MAX = 5
_HOLD = 2

# Outer pad footprints in field metres, matching the UL3 STEP and terrain.py.
# These bounds are a geometric proxy for the competition's activation event.
_RECTS = (
    ("red_high", "红方高地控制区", -2.5, .8, 1.2, 1.2),
    ("center", "中央控制区", 0., 0., 3., 3.),
    ("blue_high", "蓝方高地控制区", 2.5, -.8, 1.2, 1.2),
)


def duration(field: str) -> int:
    """Duration in seconds of the active match phase only."""
    if field not in _SECONDS:
        raise ValueError(f"Unknown competition field: {field!r}")
    return _SECONDS[field]


def _inside(zone, x, y):
    # Include the edge. A tiny tolerance avoids excluding e.g. x = -3.1.
    return (abs(x - zone['x']) <= zone['w'] / 2 + 1e-9 and
            abs(y - zone['y']) <= zone['h'] / 2 + 1e-9)


def _team(name):
    if type(name) is int and name in (0, 1):
        return _TEAMS[name]
    if name not in _TEAMS:
        raise ValueError("Expected red/blue or 0/1")
    return name


def _advance(zone):
    """Return a fresh snapshot so earlier recording frames remain immutable."""
    z = zone.copy()
    active = z['active']
    if len(active) == 1:
        own = active[0]
        other = _OPPONENT[own]
        if z[other] > 0:
            z[other] -= 1
        else:
            z[own] = min(_MAX, z[own] + 1)
            if z[own] == _MAX:
                z['owner'] = own
    elif not active and z['owner'] is not None:
        for side in _TEAMS:
            z[side] = max(0, z[side] - 1)
    # Partial progress alone does not confer ownership. An existing owner
    # keeps control during contention or partial loss until its count hits 0.
    if z['owner'] is not None and z[z['owner']] == 0:
        z['owner'] = None
    return z


class League:
    """Call step once per simulation second with eligible (team, x, y) positions."""

    def __init__(self, field, *, free=False):
        self.free = free
        self._limit = duration(field)
        self._seconds = 0
        self.finished = False  # early termination; the room owns the match clock
        self.scores = dict.fromkeys(_TEAMS, 600) if field == "ul3" and not free else {}
        self.held_seconds = dict.fromkeys(_TEAMS, 0) if field == "ul3" and free else {}
        self.zones = [
            dict(id=key, name=name, x=x, y=y, w=w, h=h, owner=None, red=0, blue=0, active=[])
            for key, name, x, y, w, h in _RECTS
        ] if field == "ul3" else []
        self._until = {}

    @property
    def _running(self):
        return self.zones and not self.finished and (self.free or self._seconds < self._limit)

    def clear_seat(self, seat):
        """Immediately cancel any lingering grace-period hold for an eliminated/revived seat."""
        for key in [k for k in self._until if k[2] == seat]:
            self._until.pop(key, None)

    def observe(self, positions, time_s, *, seats=None):
        """Sample at simulation time in seconds from this game's start, e.g. at 50 Hz.

        Call step at each whole second before supplying samples from the next one.
        Multiple samples of the same instant are harmless.
        """
        if not self._running:
            return
        if not isfinite(time_s) or time_s < 0:
            raise ValueError("Expected finite elapsed simulation seconds")
        points = [(_team(team), float(x), float(y)) for team, x, y in positions]
        if any(not isfinite(x) or not isfinite(y) for _, x, y in points):
            raise ValueError("Expected finite position in metres")
        # Keep the two-second hold per vehicle. Death cancels only that
        # seat's hold, including when a teammate recently left the same pad.
        if seats is None:
            seats = [side for side, _, _ in points]
            eligible = _TEAMS
        else:
            # Reuse one snapshot for every zone and validate before changing holds.
            seats = tuple(seats)
            if len(seats) != len(points):
                raise ValueError("Expected one seat per position")
            eligible = set(seats)
            for key in [k for k in self._until if k[2] not in eligible]:
                self._until.pop(key, None)
        updated = []
        for z in self.zones:
            for seat, (side, x, y) in zip(seats, points, strict=True):
                if _inside(z, x, y):
                    self._until[z["id"], side, seat] = time_s + _HOLD
            active = [side for side in _TEAMS if
                      any(self._until.get((z["id"], side, seat), -1) + 1e-9 >= time_s
                          for seat in eligible)]
            updated.append(z if z["active"] == active else dict(z, active=active))
        self.zones = updated

    def step(self, positions, *, seats=None):
        if not self._running:
            return
        self.observe(positions, self._seconds + 1, seats=seats)
        self._seconds += 1

        # Account for the full second just held. Apply all three zone charges
        # simultaneously, then resolve capture changes for the next interval.
        scores = self.scores.copy()
        held = self.held_seconds.copy()
        updated = []
        for z in self.zones:
            owner = z["owner"]
            if owner is not None:
                if self.free:
                    held[owner] += 1
                else:
                    opposing = _OPPONENT[owner]
                    scores[opposing] = max(0, scores[opposing] - 1)
            updated.append(_advance(z))

        self.scores = scores
        self.held_seconds = held
        self.zones = updated
        self.finished = 0 in scores.values()

    @property
    def winner(self):
        """Control-score decision only. None means undecided or out of scope."""
        if not self.scores or (not self.finished and self._seconds < self._limit):
            return None
        if self.scores["red"] == self.scores["blue"]:
            return None
        return max(self.scores, key=self.scores.get)
