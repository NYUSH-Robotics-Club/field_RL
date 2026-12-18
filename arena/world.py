"""Physics for a shared driving practice session. No device connections."""
from dataclasses import replace
import math
import mujoco as mj
import numpy as np
from . import cross, heavy, sentry, cad_package, custom_robot, cross_motion
from .cross_referee import Referee
from .league import League, duration
from .rune import PowerRune
from .rmul import BUFFER_J, LIMP_LINEAR, LIMP_YAW
from .fiducials import MARKER_ASSET
from .cart import Cart, CartProfile, body, load_profile, parse_vehicle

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
    gimbal = module.gimbal_definition() if shooter and (module is sentry or cross.GIMBAL_INSTALLED) else None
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
        self.configs = {}
        for p in dict.fromkeys(self.seat_profiles):
            if p.startswith('custom:'):
                self.configs[p] = (self.packages[p][0], None, None)
            else:
                self.configs[p] = configuration(p)
        self.cad_defaults = {}
        self.cad_scale = {}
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
                if p not in self.chassis_by_profile:
                    self.chassis_by_profile[p] = car.info(cfg)
                if p != 'heavy':
                    suspension = cfg['suspension']
                    self.cad_defaults[i] = dict(
                        chassis_mass_kg=float(self.model.body_mass[car.body_id]),
                        spring_n_per_m=suspension['stiffness'], damping_ns_per_m=suspension['damping'],
                        max_linear_mps=sentry.MAX_LINEAR if p == 'sentry' else cross_motion.MAX_LINEAR,
                        max_angular_radps=sentry.MAX_ANGULAR if p == 'sentry' else cross_motion.MAX_TURN)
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
        heavy_rules = heavy.rules(self.configs['heavy'][0]) if self.heavies else None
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
        """UC live controls belong to each fitted gimbal, independent of seat zero."""
        return self.rune is not None and getattr(self.carts[seat], 'gimbal', None) is not None

    def set_vehicle(self, seat, definition):
        """Reconfigure the existing chassis topology without moving any vehicle."""
        if type(seat) is not int or not 0 <= seat < len(self.carts):
            raise ValueError("无效驾驶席")
        profile = self.seat_profiles[seat]
        if isinstance(self.carts[seat], heavy.HeavyCart):
            if definition is not None and not isinstance(definition, CartProfile):
                raise ValueError("底盘定义无效")
            self.carts[seat].set_vehicle(definition)
            if definition is None:
                self.vehicles.pop(str(seat), None)
            else:
                self.vehicles[str(seat)] = definition.as_dict()
            mj.mj_forward(self.model, self.data)
            return
        if profile in CAD:
            name = self.chassis_by_profile[profile]['name']
            raise ValueError(f"{name}使用独立的轮组模型。请先切换到标准样车或重载样车，再导入样车参数。")
        if definition is not None and not isinstance(definition, CartProfile):
            raise ValueError("底盘定义无效")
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
        # Keep the built-in linkage and motor models. Only the frame body's
        # mass is tunable. Never scale the upper assembly or wheel motors.
        base = self.cad_defaults[seat]
        cfg = base if values is None else values
        bounds = dict(chassis_mass_kg=(3., 30.), spring_n_per_m=(1500., 8000.),
                      damping_ns_per_m=(30., 400.), max_linear_mps=(.05, base['max_linear_mps']),
                      max_angular_radps=(.05, base['max_angular_radps']))
        if cfg.keys() != base.keys() or any(type(cfg[k]) not in (int, float) or not lo <= cfg[k] <= hi
                                             for k, (lo, hi) in bounds.items()):
            raise ValueError('内置 CAD 调参越界，速度不可超过原生驱动上限')
        m, car = self.model, self.carts[seat]
        m.body_inertia[car.body_id] *= cfg['chassis_mass_kg'] / m.body_mass[car.body_id]
        m.body_mass[car.body_id] = cfg['chassis_mass_kg']
        for j in range(4):
            slide = m.joint(f'cart_{seat}_slide{j}').id
            m.jnt_stiffness[slide] = cfg['spring_n_per_m']
            m.dof_damping[m.jnt_dofadr[slide]] = cfg['damping_ns_per_m']
        if values is None:
            self.vehicles.pop(str(seat), None)
            self.cad_scale.pop(seat, None)
        else:
            self.vehicles[str(seat)] = cfg.copy()
            self.cad_scale[seat] = (cfg['max_linear_mps']/base['max_linear_mps'],
                                    cfg['max_angular_radps']/base['max_angular_radps'])
        mj.mj_setConst(m, mj.MjData(m))
        mj.mj_forward(m, self.data)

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
                if self.match and isinstance(cart, heavy.HeavyCart):
                    seat = self.match.seats[i]
                    seat.stats = replace(seat.stats, role='heavy', number=1, hp=400, watts=100,
                                         allowance=0, heat=0, cooling=0, speed=0)
                    seat.total_allowance = 0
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
        """Keep the turret fields for a vehicle that carries a gimbal.

        The room protocol always sends yaw, pitch and posture after the
        launcher flags, so a vehicle without a turret drops them instead of
        receiving arguments it cannot take.
        """
        if isinstance(car, heavy.HeavyCart) and len(control) == 8 and control[7] is True:
            return control
        return control if getattr(car, 'gimbal', None) is not None else control[:7]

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
        if self.has_cad:
            mj.mj_step1(self.model, data)
        shots = []
        for i, car in enumerate(self.carts):
            if not armed or not car.disabled:
                control = controls[i]
                if control is None:
                    control = self.target_control()
                if i in self.cad_scale:
                    linear, angular = self.cad_scale[i]
                    f, l, r = control[:3]
                    gain = linear / max(1., math.hypot(f, l))
                    control = (f*gain, l*gain, r*angular, *control[3:])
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
            mj.mj_step2(self.model, data)
            for car in self.heavies:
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
