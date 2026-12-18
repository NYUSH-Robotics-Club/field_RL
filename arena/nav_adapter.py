"""The sole sensor boundary for UL3 Red-01. Never passed downstream."""
from .cart import Cart
from .sentry import SentryCart
from .lidar import Scanner
from .nav_packet import SEAT, SensorPacket
from .world import PERIOD


def available(world):
    if world is None or world.field != 'ul3':
        return False
    return ((world.profile == 'sample' and str(SEAT) not in world.vehicles and isinstance(world.carts[SEAT], Cart))
            or (world.profile == 'sentry' and isinstance(world.carts[SEAT], SentryCart)))


class NavigationSensors:
    def __init__(self, world):
        if not available(world) or world.tick != 0:
            raise ValueError('仅可从本局起点跟踪标准样车或哨兵红方 01')
        self.scanner = Scanner(world, 'odin1', live=True, native=True, noise=False)
        self.mount = tuple(map(float, self.scanner.offset))
        self.calibration = world.carts[SEAT].calibration
        self.frame = -1

    def read(self, world, *, scan=True) -> SensorPacket:
        t = world.tick * PERIOD
        car = world.carts[SEAT]
        zone = next(z for z in world.league.zones if z['id'] == 'center')
        scores = world.league.scores
        phase = 'ended' if world.ended else 'free' if world.free else 'match'
        placement = world.sample_placement if world.tick == 0 and self.frame < 0 else None
        frame = int(t * self.scanner.profile['hz'] + 1e-9)
        xyz = None
        if scan and frame > self.frame:
            xyz = self.scanner.scan_local(SEAT)
            self.frame = frame
        return SensorPacket(t, tuple(map(float, car.wheel_rates)), car.gyro_z,
                            self.mount, xyz, placement, phase,
                            None if world.free else world.duration - t,
                            zone['owner'], tuple(zone['active']),
                            (scores['red'], scores['blue']) if scores else None, self.calibration,
                            tuple(map(float, car.steer_angles)) if isinstance(car, SentryCart) else (),
                            tuple(map(float, car.steer_rates)) if isinstance(car, SentryCart) else ())
