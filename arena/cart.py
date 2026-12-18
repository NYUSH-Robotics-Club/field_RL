"""A generic four-wheel sample for testing a software-only mobility loop.

The 45-degree drive directions use a spherical rolling contact at each corner.
A torque acts along one rolling axis, leaving the transverse roller free. This
approximates an omni wheel without simulating individual rollers or any device.
Units: m, kg, s, rad. Local +X forward, +Y left, +Z up. Wheel order FL FR RL RR.
"""
from dataclasses import asdict, dataclass, fields, replace
import json
from math import cos, hypot, isfinite, radians, sin, sqrt
from pathlib import Path
import re

import numpy as np

from .fiducials import cart_markers, led_geom_ids, set_fiducial_lit
from .nav_packet import ChassisCalibration


_PROFILE_DIR = Path(__file__).resolve().parents[1] / 'profiles'


def load_calibration() -> ChassisCalibration:
    path = _PROFILE_DIR / 'sample-chassis.json'
    return ChassisCalibration(**json.loads(path.read_text(encoding='utf-8')))


SAMPLE_CHASSIS = load_calibration()
RADIUS = SAMPLE_CHASSIS.wheel_radius_m
DX, DY = .195, .165
SHELL_SIZE = '.27 .155 .055'
CAMERA_POS = (.16, 0., .21)
CAMERA_PITCH = radians(-8)
CAMERA_FOV = 65
# The sample preserves rm-ecat's normalized WASD, Q/E and Shift speed tiers.
MAX_LINEAR, MAX_ANGULAR = SAMPLE_CHASSIS.max_linear_mps, SAMPLE_CHASSIS.max_angular_radps
LINEAR_SLEW, ANGULAR_SLEW = 3., 6.
_CORNERS = ((1, 1), (1, -1), (-1, 1), (-1, -1))
_AXES = np.asarray([(sx * sy, 1., 0.) for sx, sy in _CORNERS]) / sqrt(2)
_MIX = np.asarray([(1., -sx * sy, -sy * (DX + DY)) for sx, sy in _CORNERS]) / (RADIUS * sqrt(2))
PROFILES = ('sample', 'heavy')
_NAME = re.compile(r'[A-Za-z0-9\u3400-\u4dbf\u4e00-\u9fff][A-Za-z0-9\u3400-\u4dbf\u4e00-\u9fff ._·-]{0,23}')


@dataclass(frozen=True, slots=True)
class CartProfile:
    """Simulation-only mass, suspension and motion settings, in SI units."""
    chassis_mass_kg: float
    spring_n_per_m: float
    damping_ns_per_m: float
    name: str = '自定义底盘'
    max_linear_mps: float = MAX_LINEAR
    max_angular_radps: float = MAX_ANGULAR
    linear_accel_mps2: float = LINEAR_SLEW
    angular_accel_radps2: float = ANGULAR_SLEW
    wheel_torque_nm: float = 2.5

    def __post_init__(self):
        if type(self.name) is not str or not _NAME.fullmatch(self.name) or self.name.endswith(' '):
            raise ValueError('name 请用 1 至 24 个字符，须以汉字、字母或数字开头')
        for key, low, high in (
            ('chassis_mass_kg', 6., 30.),
            ('spring_n_per_m', 1500., 8000.),
            ('damping_ns_per_m', 30., 400.),
            ('max_linear_mps', .05, 5.),
            ('max_angular_radps', .05, 12.),
            ('linear_accel_mps2', .1, 20.),
            ('angular_accel_radps2', .1, 40.),
            ('wheel_torque_nm', .1, 6.),
        ):
            value = getattr(self, key)
            # The closed interval also rejects NaN and both infinities.
            if type(value) not in (float, int) or not low <= value <= high:
                raise ValueError(f'{key} 必须是 {low:g} 至 {high:g} 之间的数值')
            object.__setattr__(self, key, float(value))
        # Keep a 10 mm bump margin below the simulated 40 mm compression stop.
        if self.chassis_mass_kg * 9.81 / (4 * self.spring_n_per_m) > .03:
            raise ValueError('车重与弹簧刚度不匹配，静态悬挂压缩量超过 30 mm')

    def as_dict(self) -> dict:
        """Canonical flat JSON form, including defaults for legacy packs."""
        return asdict(self)


_ALLOWED = frozenset(f.name for f in fields(CartProfile))
_REQUIRED = frozenset(('chassis_mass_kg', 'spring_n_per_m', 'damping_ns_per_m'))


def parse_vehicle(raw: dict) -> CartProfile:
    """Decode data only. File paths, expressions and XML are never evaluated."""
    if type(raw) is not dict:
        raise ValueError('车辆配置必须是 JSON 对象')
    missing = _REQUIRED.difference(raw)
    if missing:
        raise ValueError('缺少车辆参数 ' + '、'.join(sorted(missing)))
    if not raw.keys() <= _ALLOWED:
        raise ValueError('车辆配置含不支持的字段，请与示例文件核对')
    return CartProfile(**raw)


def load_profile(name: str = 'sample') -> CartProfile:
    """Read only a packaged vehicle profile, never user-supplied paths."""
    if name not in PROFILES:
        raise ValueError(f'Unknown cart profile {name!r}')
    path = _PROFILE_DIR / f'{name}.json'
    values = json.loads(path.read_text(encoding='utf-8'))
    if type(values) is dict:
        values.setdefault('name', '标准样车' if name == 'sample' else '重载样车')
    return parse_vehicle(values)


def _configured(profile: str | CartProfile) -> CartProfile:
    if type(profile) is str:
        return load_profile(profile)
    if not isinstance(profile, CartProfile):
        raise TypeError('Expected a configured name or CartProfile')
    return profile


def body(i: int, spawn: tuple[float, float, float, float], profile: str | CartProfile = 'sample',
         *, team=None) -> str:
    """Standalone physics fixtures omit team. Team decals require MARKER_ASSET."""
    x, y, floor, yaw = map(float, spawn)
    if not all(isfinite(v) for v in (x, y, floor, yaw)):
        raise ValueError('Expected finite spawn coordinates')
    profile = _configured(profile)
    name = f'cart_{int(i)}'
    parts = [f"""
    <body name="{name}" pos="{x} {y} {floor + .17}" euler="0 0 {yaw}">
      <freejoint name="{name}_root"/>
      <geom name="{name}_shell" type="box" size="{SHELL_SIZE}" mass="{profile.chassis_mass_kg}"
            rgba=".14 .19 .26 1" friction=".55 .005 .001"/>
      <geom type="box" size=".16 .125 .024" pos="0 0 .079" mass="0"
            contype="0" conaffinity="0" rgba=".45 .53 .60 1"/>
      <geom type="box" size=".014 .142 .015" pos=".258 0 .044" mass="0"
            contype="0" conaffinity="0" rgba=".93 .81 .43 1"/>
      <camera name="{name}_camera" pos="{' '.join(map(str, CAMERA_POS))}"
              xyaxes="0 -1 0 {-sin(CAMERA_PITCH)} 0 {cos(CAMERA_PITCH)}" fovy="{CAMERA_FOV}"/>
    """]
    for j, (sx, sy) in enumerate(_CORNERS):
        parts.append(f"""
      <body name="{name}_wheel{j}" pos="{DX*sx} {DY*sy} -.09">
        <joint type="slide" axis="0 0 1" limited="true" range="-.025 .04"
               stiffness="{profile.spring_n_per_m}" damping="{profile.damping_ns_per_m}"/>
        <joint type="ball" damping=".0006"/>
        <geom type="sphere" size="{RADIUS}" mass=".55" priority="1"
              friction="1.15 .002 .0001" solref=".006 1" rgba=".07 .08 .09 1"/>
      </body>""")
    if team is not None:
        parts.append(cart_markers(name, team, np.fromstring(SHELL_SIZE, sep=' ')))
    return ''.join(parts) + '</body>'


def drive_target(forward: float, left: float, turn: float, boost: bool,
                 profile: CartProfile | None = None):
    """Normalized translational and rotational intent before slew limiting."""
    tier = 1. if boost else .5
    speed = (profile.max_linear_mps if profile else MAX_LINEAR) * tier / max(1., hypot(forward, left))
    yaw = (profile.max_angular_radps if profile else MAX_ANGULAR) * tier * max(-1., min(1., turn))
    return speed * forward, speed * left, yaw


def _slew(previous, target, step):
    return max(previous - step, min(previous + step, target))


class Cart:
    """Wheel drive only. One instance per cart per MjData; call before mj_step."""

    def armor_vision(self, team, **options):
        from .armor_vision import ArmorVisionSystem
        return ArmorVisionSystem(self.model, self.index, team, profile=self.profile, **options)

    def __init__(self, model, i: int, profile: str | CartProfile = 'sample', *, team=0):
        self.model = model
        self.team = team
        self.led_geom_ids = led_geom_ids(model, i)
        self.config = self.profile = _configured(profile)
        # The normalized drive may have lower limits than the packaged defaults.
        self.calibration = replace(SAMPLE_CHASSIS, max_linear_mps=self.profile.max_linear_mps,
                                   max_angular_radps=self.profile.max_angular_radps)
        name = f'cart_{i}'
        self.index = i
        self.body_id = model.body(name).id
        shell = model.geom(f'{name}_shell')
        self.shell = shell.id
        self.half_size = shell.size.copy()
        self.armor_radius = float(np.linalg.norm(self.half_size))
        self.disabled = False
        self.limping = False
        self.referee = None
        self.camera_name = f'{name}_camera'
        root = model.joint(f'{name}_root')
        self.qpos_adr = int(root.qposadr[0])
        self.qvel_adr = int(root.dofadr[0])
        # Four sibling wheel bodies, each using [slide, ball_x, ball_y, ball_z].
        start = model.body(f'{name}_wheel0').id
        self._wheel_bodies = slice(start, start + 4)
        self._wheel_vels = slice(self.qvel_adr + 6, self.qvel_adr + 22)
        self.wheel_dofs = [self.qvel_adr + 6 + j for j in range(16) if j % 4]
        self.running_damping = model.dof_damping[self.wheel_dofs]
        self._linear_step = self.profile.linear_accel_mps2 * model.opt.timestep
        self._angular_step = self.profile.angular_accel_radps2 * model.opt.timestep
        # Map the local slope's gravity component to the four motor axes.
        # This reduces roll-away on gently banked driving surfaces.
        mass = model.body_subtreemass[self.body_id]
        self._slope = _MIX[:, :2] * (.5 * RADIUS ** 2 * mass * -model.opt.gravity[2])
        self._target = np.zeros(3)
        self._time = -1.
        self.wheel_rates = np.zeros(4)
        self.gyro_z = 0.
        self.profile = profile if isinstance(profile, str) else 'sample'

    _axes = _AXES
    _mix = _MIX
    projectile_type = None
    ball_stage = ()
    sides = ('front', 'right', 'rear', 'left')

    def armor_world(self, data):
        center = data.xpos[self.body_id]
        axes = data.xmat[self.body_id].reshape(3, 3).T
        size = self.half_size
        faces = []
        for i, sign in enumerate((1, -1, -1, 1)):
            axis = i % 2
            normal = sign * axes[axis]
            faces.append(dict(index=i, geom=self.shell, normal=normal,
                              face=center + size[axis] * normal, tangent=axes[1-axis],
                              up=axes[2], half=(size[1-axis], size[2])))
        return faces

    def reset(self):
        self.enable()
        self._target.fill(0.)
        self._time = -1.

    def disable(self, data, *, limp=False):
        if not self.disabled:
            set_fiducial_lit(self.model, self.led_geom_ids, False, self.team)
        if not self.disabled or limp != self.limping:
            self._target.fill(0.)
            if self.referee and self.referee.match and not self.referee.match.duel:
                damping = self.referee.robot['parking_brake']['wheel_damping_nm_s_rad']
                self.model.dof_damping[self.wheel_dofs] = self.running_damping if limp else damping
            self.disabled, self.limping = True, limp
        data.qfrc_applied[self._wheel_vels] = 0.

    def enable(self):
        if self.disabled:
            set_fiducial_lit(self.model, self.led_geom_ids, True, self.team)
            self.model.dof_damping[self.wheel_dofs] = self.running_damping
            self.disabled = self.limping = False

    def observe_disabled(self, data):
        self.wheel_rates.fill(0.)
        self.gyro_z = float(data.qvel[self.qvel_adr + 5])

    def prepare(self, data):
        pass

    def begin_flight_step(self, data):
        pass

    def flying(self):
        return iter(())

    def projectiles(self, data):
        return []

    def drive(self, data, forward: float, left: float, turn: float, boost: bool, brake: bool,
              feed: bool = False, fire: bool = False):
        """Apply new wheel torques. Brake overrides movement and cancels slew.

        The sample vehicle has no launcher, so the feed and fire flags are
        accepted and ignored.
        """
        now = data.time
        target = self._target
        if now <= self._time:
            target.fill(0.)
        self._time = now
        if brake or not (isfinite(forward) and isfinite(left) and isfinite(turn)):
            target.fill(0.)
        else:
            vx, vy, yaw = drive_target(forward, left, turn, boost, self.config)
            # Bound the norm, including diagonal commands and changes of heading.
            delta = hypot(vx - target[0], vy - target[1])
            if delta > self._linear_step:
                factor = self._linear_step / delta
                target[0] += factor * (vx - target[0])
                target[1] += factor * (vy - target[1])
            else:
                target[0], target[1] = vx, vy
            target[2] = _slew(target[2], yaw, self._angular_step)

        # Ball angular rates are in each wheel's rotating frame. Transform the
        # chassis-fixed motor axes into those frames and leave other axes free.
        base = data.xmat[self.body_id].reshape(3, 3)
        wheels = data.xmat[self._wheel_bodies].reshape(4, 3, 3)
        axes = np.einsum('ij,ijk->ik', self._axes @ base.T, wheels)
        rates = data.qvel[self._wheel_vels].reshape(4, 4)[:, 1:]
        # Encoder readings before torque control, and the same body-local
        # FLU gyro channel as the sample IMU. No chassis linear velocity.
        self.wheel_rates = np.einsum('ij,ij->i', rates, axes)
        self.gyro_z = float(data.qvel[self.qvel_adr + 5])
        error = self._mix @ target - self.wheel_rates
        gravity = self._slope @ base[2, :2]
        limit = self.config.wheel_torque_nm
        torque = np.clip((.38 if brake else .26) * error + gravity, -limit, limit)
        # Overwrite, never accumulate. Do not clear another cart's forces.
        data.qfrc_applied[self._wheel_vels].reshape(4, 4)[:, 1:] = axes * torque[:, None]
