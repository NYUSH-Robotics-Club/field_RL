"""Physics for a shared driving practice session. No device connections."""
from dataclasses import asdict
import math
import mujoco as mj
import numpy as np
from . import cross, heavy, sentry, cad_package, custom_robot, cross_motion
from .cross_referee import Referee
from .league import League, duration
from .rune import PowerRune
from .rmul import HEAVY, BUFFER_J, LIMP_LINEAR, LIMP_YAW
from .fiducials import MARKER_ASSET
from .cart import PARAMETER_BOUNDS, Cart, CartProfile, body, load_profile, parse_vehicle

INSTALLED = cross.ROOM_PROFILES + (('sentry',) if sentry.INSTALLED else ())
PROFILES = INSTALLED + (('mixed',) if len(INSTALLED) >= 2 else ())
PRESET = tuple(p for p in ('sentry', 'cross', 'heavy', 'sample') if p in INSTALLED)[:3]
CAD = {'cross': (cross, cross.CrossCart), 'sentry': (sentry, sentry.SentryCart)}
if heavy.INSTALLED:
    CAD['heavy'] = (heavy, heavy.HeavyCart)
FIELDS = ('ul3', 'ul1', 'uc')
PERIOD = .002
STOP = (0., 0., 0., False, True)
NEUTRAL = (0., 0., 0., False, False)


def profiles():
    return PROFILES + tuple('custom:' + rid for rid in cad_package.ids())


def lineup(profile, count, seat_profiles=None, *, staged=None):
    packages = {} if staged is None else staged

    def installed(p):
        if p in INSTALLED:
            return True
        if not isinstance(p, str) or not p.startswith('custom:'):
            return False
        if p not in packages:
            model, _, controller = cad_package.read_package(p[7:])
            packages[p] = model, controller
        return True

    if profile != 'mixed' and not installed(profile):
        raise ValueError('车型未安装')
    if seat_profiles is None:
        if profile != 'mixed':
            return (profile,) * count
        return tuple(PRESET[(i % (count // 2)) % len(PRESET)] for i in range(count))
    if (not isinstance(seat_profiles, (tuple, list)) or len(seat_profiles) != count
            or any(not installed(p) for p in seat_profiles)):
        raise ValueError('请为每个驾驶席选择已安装的车型')
    return tuple(seat_profiles)


def configuration(profile):
    if profile.startswith('custom:'):
        return cad_package.load(profile[7:]), None, None
    if profile not in CAD:
        return load_profile(profile), None, None
    module, _ = CAD[profile]
    shooter = module.shooter_definition() if module.SHOOTER_INSTALLED else None
    gimbal = module.gimbal_definition() if shooter and (module in (sentry, heavy) or cross.GIMBAL_INSTALLED) else None
    return module.definition(), shooter, gimbal


def assemble(spawns, profiles, configs, teams):
    """Keep seat order for the body trees and append free bodies after all cars."""
    bodies = [''] * len(spawns)
    pools, assets, contacts, motors = [], [], [], []
    for profile, config in configs.items():
        seats = [(i, spawn, teams[i]) for i, spawn in enumerate(spawns)
                 if profiles[i] == profile]
        if profile not in CAD:
            builder = custom_robot.body if profile.startswith('custom:') else body
            for i, spawn, team in seats:
                bodies[i] = builder(i, spawn, config[0], team=team)
            continue
        module, _ = CAD[profile]
        parts, actuators, exclude, asset = module.build_parts(seats, *config)
        for (i, _, _), part in zip(seats, parts):
            bodies[i] = part
        pools.extend(parts[len(seats):])
        assets.append(asset)
        contacts.extend(exclude)
        motors.extend(actuators)
    mechanisms = MARKER_ASSET + ''.join(assets)
    if motors:
        mechanisms += ('<contact>' + ''.join(contacts) + '</contact>'
                       '<actuator>' + ''.join(motors) + '</actuator>')
    for i, profile in enumerate(profiles):
        if profile == 'heavy' and profile in CAD:
            mechanisms += heavy.constraints(i, configs[profile][0], bool(configs[profile][2]))
    return ''.join(bodies + pools), mechanisms


def passive_spec(profile):
    return dict(robot=dict(hp=300 if profile == 'heavy' else 200, ammo_initial=0, ammo_free=0,
                           heat_max=0, heat_cooling_per_s=0, chassis_power_limit_w=80,
                           chassis_power_buffer_j=60),
                armor=dict(plates=[dict(name=name) for name in Cart.sides]))


class World:
    def __init__(self, field, terrain=None, profile='sample', *, relief=False, free=False, ball=False,
                 seat_profiles: list[str] | tuple[str, ...] | None = None, staged=None):
        if terrain is None:
            from . import terrain
        self.field = field
        self.relief = bool(relief and field == 'ul3')
        self.vehicles = {}
        self.free = free
        self.target_mode = 'static'
        self.spawns = terrain.spawns(field, relief=True) if self.relief else terrain.spawns(field)
        self.mixed = profile == 'mixed' or seat_profiles is not None
        # A pending HTTP import can be built and settled before publishing its directory.
        self.packages = dict(staged or {})
        self.seat_profiles = lineup(profile, len(self.spawns), seat_profiles, staged=self.packages)
        self.stages = {}
        if 'heavy' in self.seat_profiles and heavy.INSTALLED:
            from . import terrain as standard
            self.stages = heavy.staging(self.spawns, self.seat_profiles, field if terrain is standard else None)
        self.configs = {}
        for p in dict.fromkeys(self.seat_profiles):
            if p.startswith('custom:'):
                self.configs[p] = (self.packages[p][0], None, None)
            else:
                self.configs[p] = configuration(p)
        self.cad_defaults = {}
        self.cad_baseline = {}
        # The audited Red-01 sensor boundary reads only these primary-seat defaults.
        # Room.profile separately identifies the preset presented to clients.
        self.profile = self.seat_profiles[0]
        self.default, self.shooter, self.gimbal = self.configs[self.profile]
        self.has_cad = any(p in CAD for p in self.configs)
        if field == 'ul3' and self.profile in ('sample', 'sentry'):
            # Known Red-01 placement instruction, independent of physics.
            x, y, _, yaw = self.spawns[0]
            self.sample_placement = (x, y, yaw)
        options = dict(relief=True) if self.relief else {}
        self.teams = [int(i >= len(self.spawns) // 2) for i in range(len(self.spawns))]
        bodies, mechanisms = assemble(self.spawns, self.seat_profiles, self.configs, self.teams)
        options['mechanisms'] = mechanisms
        if ball and not self.free:
            raise ValueError('运动球仅适用于自由训练')
        if ball:
            from . import ball as prop
            bodies += prop.body(self.spawns)
        self.model = terrain.build(field, bodies, **options)
        if not math.isclose(self.model.opt.timestep, PERIOD):
            raise ValueError("expected 2ms timestep")
        self.data = mj.MjData(self.model)
        self.ball = prop.Ball(self.model) if ball else None
        self.carts = []
        self.chassis_by_profile = {}
        for i, p in enumerate(self.seat_profiles):
            cfg, shooter, gimbal = self.configs[p]
            if p in CAD:
                _, cls = CAD[p]
                car = cls(self.model, i, cfg, shooter, gimbal, team=self.teams[i])
                if isinstance(car, heavy.HeavyCart):
                    car.configure_stage(*self.stages[i])
                if p not in self.chassis_by_profile:
                    self.chassis_by_profile[p] = car.info(cfg)
                if isinstance(car, heavy.HeavyCart):
                    self.cad_defaults[i] = car.config.as_dict()
                    del self.cad_defaults[i]['name']
                else:
                    m = self.model
                    joints = [m.joint(f'cart_{i}_slide{j}').id for j in range(4)]
                    self.cad_defaults[i] = dict(
                        chassis_mass_kg=float(m.body_mass[car.body_id]),
                        spring_n_per_m=float(m.jnt_stiffness[joints[0]]),
                        damping_ns_per_m=float(m.dof_damping[m.jnt_dofadr[joints[0]]]),
                        **asdict(car.drive_limits))
                    self.cad_baseline[i] = (joints, m.body_inertia[car.body_id].copy(),
                                            m.qpos_spring[car.slides].copy(), m.actuator_ctrlrange[car.motors].copy())
                    self.chassis_by_profile[p]['frame_mass_kg'] = self.cad_defaults[i]['chassis_mass_kg']
            elif p in self.packages:
                car = custom_robot.CustomCart(self.model, i, cfg, team=self.teams[i])
                self.chassis_by_profile[p] = car.info()
                self.vehicles[str(i)] = car.config.as_dict()
            else:
                car = Cart(self.model, i, cfg, team=self.teams[i])
            car.profile = p
            self.carts.append(car)
        self.heavies = [c for c in self.carts if isinstance(c, heavy.HeavyCart)]
        self.chassis = self.chassis_by_profile.get(self.profile)
        self.referee = None
        self.rune = None
        rules = next((spec for _, spec, _ in self.configs.values() if spec), None)
        heavy_rules = (self.configs['heavy'][1] or heavy.rules(self.configs['heavy'][0])) if self.heavies else None
        rules = rules or heavy_rules
        if rules:
            self.referee = Referee(rules, free=free, relief=self.relief,
                                   on_buy_revive=lambda i: self.carts[i].enable())
            self.referee.bind_field(self.model)
            self.specs = [heavy_rules if p == 'heavy' and heavy_rules else self.configs[p][1] or passive_spec(p)
                          for p in self.seat_profiles]
            self.limits = [float(s['robot']['chassis_power_limit_w']) for s in self.specs]
            if self.field == 'uc' and any(v[1] for v in self.configs.values()):
                self.rune = PowerRune()
            for cart in self.carts:
                cart.referee = self.referee
                if self.rune is not None:
                    cart.rune = self.rune
        self.reset()

    def supports_rune_vision(self, seat):
        """Advertise the UC switch only for seats with a gimbal and a rune tracker."""
        return (self.rune is not None and getattr(self.carts[seat], 'gimbal', None) is not None
                and getattr(self.carts[seat], 'vision', None) is not None)

    def set_vehicle(self, seat, definition):
        """Reconfigure the existing chassis topology without moving any vehicle."""
        if type(seat) is not int or not 0 <= seat < len(self.carts):
            raise ValueError("无效驾驶席")
        profile = self.seat_profiles[seat]
        if definition is not None and not isinstance(definition, CartProfile):
            raise ValueError("底盘定义无效")
        if profile in CAD:
            return self.apply_tuning(seat, definition.as_dict() if definition else None)
        spec = self.configs[profile][0]
        custom = profile in self.packages
        cfg = definition or (parse_vehicle(spec['vehicle']) if custom else spec)
        if custom:
            sus = spec['suspension']
            sag = cfg.chassis_mass_kg * 9.81 / (4 * cfg.spring_n_per_m) - sus['preload_m']
            gap = min(b['center_m'][2] - b['half_m'][2] for b in spec['collision_boxes'])
            if abs(sag) >= sus['travel_m'] or sag >= gap:
                raise ValueError('调参后静态悬挂超出行程或车架触地')
        m, old = self.model, self.carts[seat]
        base = old.body_id
        # Uniformly scale the principal inertias at fixed geometry and centre of mass.
        m.body_inertia[base] *= cfg.chassis_mass_kg / m.body_mass[base]
        m.body_mass[base] = cfg.chassis_mass_kg
        for j in range(4):
            wheel = m.body(f'cart_{seat}_wheel{j}').id
            slide = m.body_jntadr[wheel]
            m.jnt_stiffness[slide] = cfg.spring_n_per_m
            m.dof_damping[m.jnt_dofadr[slide]] = cfg.damping_ns_per_m
        # mj_setConst uses a scratch data object at qpos0. Preserve the
        # authoritative simulation, including other seats' spring states.
        mj.mj_setConst(m, mj.MjData(m))
        a = old.qvel_adr
        self.data.qfrc_applied[a:a+22] = 0.
        self.data.qacc_warmstart[a:a+22] = 0.
        if custom:
            self.carts[seat] = custom_robot.CustomCart(m, seat, spec, cfg, team=self.teams[seat])
            self.carts[seat].restore_wheels(old)
        else:
            self.carts[seat] = Cart(m, seat, cfg, team=self.teams[seat])
        self.carts[seat].profile = profile
        self.carts[seat].referee = self.referee
        if not self.alive(seat):
            self.carts[seat].disable(self.data)
        self.output[seat] = 0.
        mj.mj_forward(m, self.data)
        if definition is None and not custom:
            self.vehicles.pop(str(seat), None)
        else:
            self.vehicles[str(seat)] = cfg.as_dict()

    def tuning(self, seat):
        if seat in self.cad_defaults:
            return self.vehicles.get(str(seat), self.cad_defaults[seat]).copy()
        return self.carts[seat].config.as_dict()

    def apply_tuning(self, seat, values):
        if seat not in self.cad_defaults:
            return self.set_vehicle(seat, None if values is None else parse_vehicle(values))
        car = self.carts[seat]
        base = self.cad_defaults[seat]
        cfg = base if values is None else values
        if cfg.keys() - {'name'} != base.keys():
            raise ValueError('内置 CAD 调参字段无效')
        if isinstance(car, heavy.HeavyCart):
            # Heavy's mass includes the wheels, arm and removable head.
            car.set_vehicle(parse_vehicle(dict(cfg, name='重装')))
            mj.mj_forward(self.model, self.data)
        else:
            self._tune_frame(seat, car, cfg, base)
        if values is None:
            self.vehicles.pop(str(seat), None)
        else:
            self.vehicles[str(seat)] = {k: cfg[k] for k in base}

    def _tune_frame(self, seat, car, cfg, base):
        # A built-in frame excludes the upper assembly and wheel bodies.
        # Cross's stock frame is lighter than the sample profile minimum.
        for key, low, high in PARAMETER_BOUNDS:
            if key == 'chassis_mass_kg':
                low = 3.
            if type(cfg[key]) not in (int, float) or not low <= cfg[key] <= high:
                raise ValueError(f'{key} 必须是 {low:g} 至 {high:g} 之间的数值')
        mass, spring = cfg['chassis_mass_kg'], cfg['spring_n_per_m']
        if mass * 9.81 / (4 * spring) > .03:
            raise ValueError('车重与弹簧刚度不匹配')
        m = self.model
        joints, inertia, refs, ranges = self.cad_baseline[seat]
        current = self.tuning(seat)
        if any(cfg[k] != current[k] for k in ('chassis_mass_kg', 'spring_n_per_m', 'damping_ns_per_m')):
            body = car.body_id
            # Always scale from the original principal inertias, never from
            # the preceding revision. Restore the original references exactly.
            m.body_inertia[body] = inertia * (mass / base['chassis_mass_kg'])
            m.body_mass[body] = mass
            m.jnt_stiffness[joints] = spring
            m.dof_damping[m.jnt_dofadr[joints]] = cfg['damping_ns_per_m']
            if isinstance(car, sentry.SentryCart):
                m.qpos_spring[car.slides] = car.spring_refs(base, refs, mass, spring)
            mj.mj_setConst(m, mj.MjData(m))
        car.drive_limits = cross_motion.DriveLimits(**{k: cfg[k] for k in asdict(car.drive_limits)})
        torque = car.drive_limits.wheel_torque_nm
        m.actuator_ctrlrange[car.motors] = ranges if torque == base['wheel_torque_nm'] else (-torque, torque)

    @property
    def duration(self):
        return None if self.free else duration(self.field)

    @property
    def ended(self):
        return not self.free and (self.tick >= self.duration * 500 or self.league.finished)

    @property
    def winner(self):
        return self.result[0]

    @property
    def result(self):
        if not self.ended:
            return None, None
        if self.match:
            return self.match.result()
        return self.league.winner, 'control' if self.league.winner else None

    @property
    def match(self):
        return self.referee.match if self.referee else None

    @property
    def power_limit_w(self):
        # Preserve the scalar API on homogeneous presets, including after selection.
        if self.mixed:
            return [self.power_limit(i) for i in range(len(self.carts))]
        return self.power_limit(0)

    def power_limit(self, i):
        return self.match.seats[i].stats.watts if self.match else self.limits[i]

    def _reset_round(self):
        self.tick = 0
        self.league = League(self.field, free=self.free)
        self.output = [0.] * len(self.carts)
        for car in self.carts:
            car.reset()
            if isinstance(car, heavy.HeavyCart):
                car.locate(self.data, reset=True)
        if self.referee:
            self.referee.free = self.free
            if not self.free:
                self.referee.set_heat_mode('standard')
            self.referee.reset(self.league, self.teams, self.seat_profiles if self.mixed else self.profile)
            self.buffers = ([BUFFER_J] * len(self.carts) if self.match else
                            [float(s['robot']['chassis_power_buffer_j']) for s in self.specs])
            self.power_buffer_max_j = self.buffers if self.mixed else self.buffers[0]
            self.power_buffer_j = self.match.buffer if self.match else self.buffers.copy()
            self.power_w = [3.] * len(self.carts)
            self.power_limited = [False] * len(self.carts)
            for i, cart in enumerate(self.carts):
                if self.match and not self.match.duel and isinstance(cart, heavy.HeavyCart):
                    seat = self.match.seats[i]
                    seat.stats = HEAVY
                    seat.total_allowance = HEAVY.allowance
                self.referee.register(i, cart.projectile_type, self.specs[i])
            self.output = [3. / self.power_limit(i) for i in range(len(self.carts))]
            if self.field == 'ul3':
                self._update_supply(0)
        if self.rune is not None:
            self.rune.reset()

    def reset(self):
        mj.mj_resetData(self.model, self.data)
        mj.mj_forward(self.model, self.data)
        self._reset_round()
        if not self.free:
            self.target_mode = 'static'
        # Settle first. Match timestamps, encoders and energy start at zero elapsed time.
        for _ in range(400):
            self.step([STOP] * len(self.carts))
        self._reset_round()
        if self.ball:
            self.ball.release(self.data)

    def _occupants(self):
        return [(self.teams[i], *self.data.qpos[c.qpos_adr:c.qpos_adr+2])
                for i, c in enumerate(self.carts) if self.eligible(i)]

    def _update_supply(self, now_ms):
        positions = (self.data.qpos[c.qpos_adr:c.qpos_adr+2] for c in self.carts)
        self.referee.update_zones(positions, self.teams, now_ms)

    def eligible(self, i):
        return self.match.eligible(i) if self.match else self.alive(i)

    def alive(self, i):
        if self.match:
            return self.match.live(i)
        return self.referee is None or self.referee.hp.get(i, 0.) > 0.

    def revive(self):
        if not self.free or not self.referee:
            raise ValueError('仅限带裁判系统的自由训练')
        for i, car in enumerate(self.carts):
            self.referee.revive(i)
            self.league.clear_seat(i)
            car.enable()

    def set_heat_mode(self, mode):
        if not self.free or not self.referee:
            raise ValueError('仅限带裁判系统的自由训练')
        self.referee.set_heat_mode(mode)

    def target_control(self):
        if self.free and self.target_mode == 'spin':
            return (0., 0., 1., True, False)
        if self.free and self.target_mode == 'patrol':
            direction = 1. if self.tick % 1500 < 750 else -1.
            return (direction, 0., 0., False, False)
        return STOP

    def _power(self, i, car):
        """Settle formal power at 10 Hz or taper practice torque continuously."""
        if isinstance(car, Cart):
            wheel = car._wheel_vels
            torque = self.data.qfrc_applied[wheel]
            omega = self.data.qvel[wheel]
        else:
            motors = getattr(car, 'chassis_motors', car.motors) if self.match else car.motors
            torque = self.data.ctrl[motors]
            # Native commands are float32 and can round just past the MJCF limit.
            bounds = self.model.actuator_ctrlrange[motors]
            np.clip(torque, bounds[:, 0], bounds[:, 1], out=torque)
            omega = self.data.actuator_velocity[motors]
        cut = self.match and self.tick * 2 < self.match.seats[i].chassis_until()
        if cut:
            torque[:] = 0.
        mechanical = float(np.abs(torque * omega).sum()) / .85
        copper = .08 * float(torque @ torque)
        watts = 3. + mechanical + copper
        limit, energy = self.power_limit(i), self.power_buffer_j[i]
        if self.match:
            now = (self.tick + 1) * 2
            if cut or (car.disabled and not car.limping):
                watts = 0.
            if now % 100 == 0:
                self.match.power(i, watts, now)
            self.power_limited[i] = now < self.match.seats[i].chassis_until()
            self.power_w[i] = watts
            self.output[i] = min(1., watts/limit)
            return
        self.power_limited[i] = watts > limit and energy < 10.
        if self.power_limited[i]:
            # Taper the excess draw to zero. Solve a*s^2 + b*s = budget
            # for the common torque scale, including quadratic copper loss.
            excess = min(energy / PERIOD, (watts - limit) * energy / 10.)
            budget = limit + excess - 3.
            scale = 2.*budget / (mechanical + math.sqrt(mechanical**2 + 4.*copper*budget))
            torque *= scale
            watts = 3. + mechanical*scale + copper*scale**2
        self.power_w[i] = watts
        self.power_buffer_j[i] = min(self.buffers[i], max(0., energy + (limit-watts)*PERIOD))
        self.output[i] = min(1., watts/limit)

    @staticmethod
    def _fields(car, control):
        """Pass full turret/launcher/velocity fields to CAD carts while preserving legacy 8-tuple Heavy input."""
        if isinstance(car, heavy.HeavyCart):
            if len(control) == 8:  # Legacy pre-ramped Heavy input.
                return (*control[:7], 0., 0., None, 0., 0., 'chassis', False, bool(control[7]), False)
            if len(control) > 14:
                return (*control[:14], False, bool(control[14]))
            return control
        return control if isinstance(car, (cross.CrossCart, sentry.SentryCart)) else control[:7]

    def _limp_drive(self, car, control):
        # Keep the driver frame but discard boost and all upper-body commands.
        f, l, turn = control[:3]
        norm = math.hypot(f, l)
        divisor = max(1., norm)  # Cross already runs at .45 m/s and .6 rad/s without boost.
        if hasattr(car, 'calibration'):
            divisor = max(divisor, norm * car.calibration.max_linear_mps / (2 * LIMP_LINEAR))
            limit = 2 * LIMP_YAW / car.calibration.max_angular_radps
            turn = max(-limit, min(limit, turn))
        frame = control[12] if len(control) > 12 else 'chassis'
        args = (f / divisor, l / divisor, turn, False, False,
                False, False, 0., 0., None, 0., 0., frame)
        car.drive(self.data, *self._fields(car, args))

    def _cap_limp_speed(self, car):
        # Bound residual momentum and contact impulses as well as the drive target.
        v = self.data.qvel[car.qvel_adr:car.qvel_adr+6]
        speed = math.hypot(v[0], v[1])
        if speed > LIMP_LINEAR:
            v[:2] *= LIMP_LINEAR / speed
        v[5] = max(-LIMP_YAW, min(LIMP_YAW, v[5]))

    def step(self, controls):
        if self.ended:
            return
        data = self.data
        armed = self.referee is not None
        limping = []
        if armed:
            for i, car in enumerate(self.carts):
                if self.alive(i):
                    car.enable()
                else:
                    control = controls[i]
                    active = bool(not self.free and control is not None and not control[4] and any(control[:3])
                                  and self.match and self.match.limp_home(i))
                    car.disable(data, limp=active)
                    if active:
                        limping.append(car)
                        self._cap_limp_speed(car)
                car.prepare(data)
                if self.match and not self.match.duel and isinstance(car, heavy.HeavyCart):
                    if car.head_mounted != self.match.seats[i].installed:
                        self.match.workbench(i, car.head_mounted, at_bench=car.at_stage)
        if self.has_cad:
            for car in self.heavies:
                car.apply_transfer_brake()
            mj.mj_step1(self.model, data)
        shots = []
        for i, car in enumerate(self.carts):
            if not armed or not car.disabled:
                control = controls[i]
                if control is None:
                    control = self.target_control()
                if car.drive(data, *self._fields(car, control)):
                    shots.append(i)
            elif self.has_cad:
                car.observe_disabled(data)
                if car.limping:
                    self._limp_drive(car, controls[i])
            if self.referee:
                self._power(i, car)
                car.begin_flight_step(data)
        if self.has_cad:
            if shots:
                # Release changed free-joint positions and velocities after feedback.
                # Rebuild derived state once for all launches, without integrating.
                mj.mj_step1(self.model, data)
            for car in self.heavies:
                data.qfrc_applied[car.arm_v] = data.qfrc_bias[car.arm_v]
                car.dock.drive(car, data)
            mj.mj_step2(self.model, data)
            for car in self.heavies:
                car.release_transfer_brake()
                car.dock.sample(car, data)
                car.constrain(data)
            for car in limping:
                self._cap_limp_speed(car)
            if self.referee is not None:
                # Refresh body/geom world transforms to match post-integration qpos
                # before segment raycast and armor-face hit detection.
                mj.mj_kinematics(self.model, data)
        else:
            mj.mj_step(self.model, data)
        self.tick += 1
        if self.rune is not None:
            self.rune.scan_projectiles(data, self.carts, self.tick * PERIOD)
        if self.referee is not None:
            now_ms = int(round(self.tick * PERIOD * 1000))
            self.referee.tick(now_ms)
            for i in shots:
                car = self.carts[i]
                self.referee.shot(i, car.projectile_type, car.launch_speed, now_ms)
            if self.field == 'ul3' and self.tick % 10 == 0 and self.match:
                self._update_supply(now_ms)
            hits = self.referee.scan(self.model, data, self.carts, self.teams, now_ms)
            if self.match:
                for i in self.match.pending_deaths:
                    self.carts[i].disable(data)
                self.match.settle()
            else:
                if self.field == 'ul3' and self.tick % 10 == 0:
                    self._update_supply(now_ms)
                for hit in hits:
                    if hit['hp'] <= 0.:
                        self.carts[hit['target']].disable(data)
                        self.league.clear_seat(hit['target'])
            # The referee can respawn a vehicle during this very step. Relight
            # it before the next camera sample, even if the room now pauses.
            for i, car in enumerate(self.carts):
                if car.disabled and self.alive(i):
                    car.enable()
        if self.ball:
            self.ball.step(data, self.tick * PERIOD)
        if self.league.zones and self.tick % 10 == 0:
            occupants = self._occupants()
            seats = [i for i in range(len(self.carts)) if self.eligible(i)]
            self.league.observe(occupants, self.tick * PERIOD, seats=seats)
            if self.tick % 500 == 0:
                self.league.step(occupants, seats=seats)
        if self.tick % 25 == 0:
            if not np.isfinite(data.qpos).all() or any(w.number for w in data.warning):
                raise RuntimeError("物理求解异常，请重置本局")
        if not self.referee and self.tick % 10 == 0:
            for i, car in enumerate(self.carts):
                k = car.qvel_adr + 6
                if car.profile in CAD:
                    effort = data.actuator_force[car.motors]
                    rpm = data.actuator_velocity[car.motors]
                else:
                    effort = data.qfrc_applied[k:k+16]
                    rpm = data.qvel[k:k+16]
                # Relative mechanical output, not a battery/power measurement.
                self.output[i] = min(1., .85*self.output[i] + .15*float(np.abs(effort*rpm).sum()) / 80.)

    def frame(self):
        cars = []
        summary = self.referee.frame(self.teams) if self.referee else None
        winner, reason = self.result
        for i, car in enumerate(self.carts):
            a, b = car.qpos_adr, car.qvel_adr
            p = self.data.qpos[a:a+7]
            v = self.data.qvel[b:b+6]
            # Ideal chassis-origin inertial signal, right-handed local FLU.
            # qacc and xmat are from the most recent 2 ms dynamics solve.
            rotation = self.data.xmat[car.body_id].reshape(3,3)
            proper = rotation.T @ (self.data.qacc[b:b+3] - self.model.opt.gravity)
            imu = dict(accel=proper.round(5).tolist(), gyro=v[3:].round(5).tolist())
            cars.append(dict(imu=imu, i=i, profile=car.profile, team=self.teams[i], p=p[:3].round(5).tolist(),
                             q=p[3:].round(6).tolist(), v=round(math.hypot(v[0], v[1]), 4),
                             w=round(float(v[5]), 4), power=round(self.output[i], 4)))
            if car.profile in CAD or car.profile in self.packages:
                cars[-1]['drive'] = car.telemetry(self.data)
            if self.referee:
                cars[-1]['projectiles'] = car.projectiles(self.data)
                if cars[-1]['projectiles']:
                    # Position arrays compact as objects disappear. Keep the
                    # pool identity alongside them for render interpolation.
                    cars[-1]['projectile_ids'] = list(car.flying())
                power = dict(power_w=round(self.power_w[i], 5), power_limit_w=self.power_limit(i),
                             power_buffer_j=round(self.power_buffer_j[i], 6),
                             power_buffer_max_j=self.buffers[i], power_limited=self.power_limited[i])
                cars[-1].update(power)
                if 'drive' in cars[-1]:
                    cars[-1]['drive'].update(power)
                cars[-1]['referee'] = summary['cars'][i]
                if self.match and 'launcher' in cars[-1].get('drive', {}):
                    cars[-1]['drive']['launcher']['ammo_max'] = summary['cars'][i]['ammo_max']
        return dict(t=round(self.tick * PERIOD, 3), cars=cars,
                    referee=summary, resultReason=reason,
                    scores=[self.league.scores.get(k) for k in ('red', 'blue')],
                    heldSeconds=self.league.held_seconds.copy() if self.free and self.league.zones else {},
                    ball=self.ball.frame(self.data) if self.ball else None,
                    ended=self.ended, winner=winner, targetMode=self.target_mode,
                    heatMode=self.referee.heat_mode if self.referee else 'standard',
                    zones=self.league.zones)
