"""Simulation-only input contract. All distances in metres, angles in radians."""
from dataclasses import dataclass

import numpy as np


SEAT = 0
STOP = (0., 0., 0., False, True)
MODES = ('auto', 'center', 'patrol', 'supply')


@dataclass(frozen=True, slots=True)
class ChassisCalibration:
    """Fixed SI calibration of the sample's four 45-degree rolling axes."""
    body_height_m: float
    footprint_radius_m: float
    wheel_radius_m: float
    forward_gain: float
    left_gain: float
    max_linear_mps: float
    max_angular_radps: float

    def __post_init__(self):
        for value, low, high in (
            (self.body_height_m, .05, .5),
            (self.footprint_radius_m, .15, .8),
            (self.wheel_radius_m, .02, .2),
            (self.forward_gain, .5, 2.),
            (self.left_gain, .5, 2.),
            (self.max_linear_mps, .05, 5.),
            (self.max_angular_radps, .05, 12.),
        ):
            if type(value) not in (int, float) or not low <= value <= high:
                raise ValueError('样车底盘标定超出范围')


@dataclass(frozen=True, slots=True)
class Wheel:
    x: float
    y: float
    ax: float
    ay: float
    radius: float
    pivot: tuple[float, float] | None


@dataclass(frozen=True, slots=True)
class MixedDriveCalibration:
    body_height_m: float
    footprint_radius_m: float
    max_linear_mps: float
    max_angular_radps: float
    sensor_yaw: float
    wheels: tuple[Wheel, ...]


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
    calibration: ChassisCalibration | MixedDriveCalibration
    steer_angles: tuple[float, ...] = ()
    steer_rates: tuple[float, ...] = ()
