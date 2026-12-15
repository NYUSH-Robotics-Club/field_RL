"""UL3 simulation decisions. Only the observation adapter sees the world."""
from dataclasses import dataclass
from typing import Protocol

from .bt_engine import Action, Condition, ReactiveFallback, ReactiveSequence, Status


@dataclass(frozen=True, slots=True)
class SentryBlackboard:
    hp: float
    max_hp: float
    ammo: int
    heat: float
    in_supply_zone: bool
    healing: bool
    under_fire: bool
    match_active: bool
    now_s: float
    team: str
    center_available: bool
    center_owner: str | None
    center_active: tuple[str, ...]
    nav_state: str
    pose: tuple[float, float, float]
    perception: dict | None = None
    weak: bool = False
    fixed_allowance: bool = False
    limp_home: bool = False

    @classmethod
    def observe(cls, world, seat, now_s, nav_state, pose, perception=None):
        own = world.referee.snapshot(seat)
        center = next((z for z in world.league.zones if z['id'] == 'center'), None)
        return cls(weak=own.get('weak', False), fixed_allowance=own.get('role') == 'sentry',
                   limp_home=own.get('limp_home', False),
                   hp=own['hp'], max_hp=own['max'], ammo=own['ammo'], heat=own['heat'],
                   in_supply_zone=own['in_supply_zone'], healing=own['healing'],
                   under_fire=own['under_fire'], match_active=not world.ended, now_s=now_s,
                   team=('red', 'blue')[world.teams[seat]], center_available=center is not None,
                   center_owner=center['owner'] if center else None,
                   center_active=tuple(center['active']) if center else (),
                   nav_state=nav_state, pose=pose, perception=perception)

    @property
    def hp_ratio(self):
        return self.hp / self.max_hp if self.max_hp > 0 else 0.


class EngagementPolicy(Protocol):
    """Optional, trusted simulator extension. Does not select navigation goals."""

    def evaluate(self, world, seat: int, blackboard: SentryBlackboard, now_s: float) -> dict:
        ...


class NullEngagementPolicy:
    def evaluate(self, world, seat, blackboard, now_s):
        return {'active': False}


@dataclass(frozen=True, slots=True)
class Decision:
    goal: str | None
    hold: bool = False
    spin_evade: bool = False


class SentryBehaviorTree:
    """One retreat latch per navigation lease. Reconsider priority on every tick."""

    def __init__(self, retreat=.40, resume=.90):
        self.retreat = retreat
        self.resume = resume
        self.retreating = False
        self.decision = Decision(None)
        self.root = ReactiveFallback('sentry',
            ReactiveSequence('stop',
                Condition('inactive', lambda b: not b.match_active or (b.hp <= 0 and not b.limp_home)),
                Action('brake', self._stop)),
            ReactiveSequence('retreat_heal',
                Condition('needs_supply', self._needs_supply),
                ReactiveFallback('recover',
                    ReactiveSequence('inside',
                        Condition('at_supply', lambda b: b.in_supply_zone),
                        Action('hold_supply', self._hold)),
                    Action('go_supply', self._retreat))),
            ReactiveSequence('center',
                Condition('needs_center', self._needs_center),
                Action('go_center', self._center)),
            Action('patrol', self._patrol))

    def _needs_supply(self, board):
        if board.weak or board.hp_ratio <= self.retreat or (board.ammo == 0 and not board.fixed_allowance):
            self.retreating = True
        elif board.hp_ratio >= self.resume:
            self.retreating = False
        return self.retreating

    @staticmethod
    def _needs_center(board):
        # Keep the same lease during capture, ownership and contention.
        return board.center_available

    def _stop(self, board):
        self.retreating = False
        self.decision = Decision(None)
        return Status.SUCCESS

    def _hold(self, board):
        self.decision = Decision('supply', hold=True)
        return Status.RUNNING

    def _retreat(self, board):
        self.decision = Decision('supply', spin_evade=board.hp > 0 and board.under_fire)
        return Status.RUNNING

    def _center(self, board):
        self.decision = Decision('center', spin_evade=board.under_fire)
        return Status.RUNNING

    def _patrol(self, board):
        self.decision = Decision('patrol')
        return Status.RUNNING

    def tick(self, board):
        self.status = self.root.tick(board, board.now_s)
        return self.decision
