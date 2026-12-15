"""Simulation-only input contract. All distances in metres, angles in radians."""
from dataclasses import dataclass

import numpy as np


SEAT = 0
STOP = (0., 0., 0., False, True)
MODES = ('auto', 'center', 'patrol', 'supply')


@dataclass(frozen=True, slots=True)
class SensorPacket:
    t: float
    wheel_rates: tuple[float, float, float, float]
    gyro_z: float
    mount: tuple[float, float, float]
    xyz: np.ndarray | None  # fresh local FLU returns, None between exposures
    placement: tuple[float, float, float] | None  # once at t=0
    phase: str
    remaining: float | None
    owner: str | None
    active: tuple[str, ...]
    scores: tuple[int, int] | None
