"""Physics for a shared driving practice session. No device connections."""
import math
import mujoco as mj
import numpy as np
from . import cross, sentry
from .cross_referee import Referee
from .league import League, duration
from .rune import PowerRune
from .rmul import BUFFER_J
from .cart import Cart, CartProfile, body, load_profile

PROFILES = cross.ROOM_PROFILES + (('sentry',) if sentry.INSTALLED else ())
FIELDS = ('ul3', 'ul1', 'uc')
PERIOD = .002
STOP = (0., 0., 0., False, True)
NEUTRAL = (0., 0., 0., False, False)

class World:
    def __init__(self, field, terrain=None, profile='sample', *, relief=False, free=False, ball=False):
        if terrain is None:
            from . import terrain
        self.field = field
        self.profile = profile
        self.chassis = None
        is_cross = profile == 'cross'
        is_sentry = profile == 'sentry'
        if is_sentry:
            configuration = sentry.definition()
            self.chassis = sentry.info(configuration)
        else:
            configuration = cross.definition() if is_cross else load_profile(profile)
        self.default = configuration
        if is_cross:
            self.shooter = cross.shooter_definition() if cross.SHOOTER_INSTALLED else None
            self.gimbal = (cross.gimbal_definition()
                           if self.shooter and cross.GIMBAL_INSTALLED else None)
        elif is_sentry:
            self.shooter = sentry.shooter_definition() if sentry.SHOOTER_INSTALLED else None
            self.gimbal = sentry.gimbal_definition() if self.shooter else None
        else:
            self.shooter = None
            self.gimbal = None
        self.relief = bool(relief and field == 'ul3')
        self.vehicles = {}
        self.free = free
        self.target_mode = 'static'
        self.spawns = terrain.spawns(field, relief=True) if self.relief else terrain.spawns(field)
        if field == 'ul3' and profile in ('sample', 'sentry'):
            # Known Red-01 placement instruction, independent of physics.
            x, y, _, yaw = self.spawns[0]
            self.sample_placement = (x, y, yaw)
        options = dict(relief=True) if self.relief else {}
        if is_cross:
            bodies,options['mechanisms'] = cross.build(self.spawns,configuration,self.shooter,self.gimbal)
        elif is_sentry:
            bodies, options['mechanisms'] = sentry.build(self.spawns, configuration, self.shooter, self.gimbal)
        else:
            bodies = ''.join(body(i, xyz, configuration) for i, xyz in enumerate(self.spawns))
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
        if is_cross:
            self.carts = [cross.CrossCart(self.model, i, configuration, self.shooter, self.gimbal)
                          for i in range(len(self.spawns))]
        elif is_sentry:
            self.carts = [sentry.SentryCart(self.model, i, configuration, self.shooter, self.gimbal)
                          for i in range(len(self.spawns))]
        else:
            self.carts = [Cart(self.model, i, configuration) for i in range(len(self.spawns))]
        self.referee = None
        self.rune = None
        if self.shooter:
            self.referee = Referee(self.shooter, free=free, relief=self.relief)
            self.referee.bind_field(self.model)
            if self.field == 'uc':
                self.rune = PowerRune()
            for cart in self.carts:
                cart.referee = self.referee
                if self.rune is not None:
                    cart.rune = self.rune
        if is_cross or is_sentry:
            self.chassis = self.carts[0].info(configuration)
        self.teams = [int(i >= len(self.carts) // 2) for i in range(len(self.carts))]
        self.reset()

    def set_vehicle(self, seat, definition):
        """Reconfigure the existing chassis topology without moving any vehicle."""
        if self.chassis:
            raise ValueError(f"{self.chassis['name']}使用独立的轮组模型。请先切换到标准样车或重载样车，再导入样车参数。")
        if type(seat) is not int or not 0 <= seat < len(self.carts):
            raise ValueError("无效驾驶席")
        if definition is not None and not isinstance(definition, CartProfile):
            raise ValueError("底盘定义无效")
        cfg = definition or self.default
        m, old = self.model, self.carts[seat]
        base = old.body_id
        # Only the rectangular shell contributes mass on this body. Its
        # principal inertias scale linearly for the supported fixed geometry.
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
        self.carts[seat] = Cart(m, seat, cfg)
        self.output[seat] = 0.
        mj.mj_forward(m, self.data)
        if definition is None:
            self.vehicles.pop(str(seat), None)
        else:
            self.vehicles[str(seat)] = cfg.as_dict()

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

    def power_limit(self, i):
        return self.match.seats[i].stats.watts if self.match else self.power_limit_w

    def _reset_round(self):
        self.tick = 0
        self.league = League(self.field, free=self.free)
        self.output = [0.] * len(self.carts)
        if self.chassis:
            for car in self.carts:
                car.reset()
        if self.referee:
            self.referee.free = self.free
            if not self.free:
                self.referee.set_heat_mode('standard')
            self.referee.reset(self.league, self.teams, self.profile)
            robot = self.shooter['robot']
            self.power_limit_w = (self.match.seats[0].stats.watts if self.match
                                  else float(robot['chassis_power_limit_w']))
            self.power_buffer_max_j = BUFFER_J if self.match else float(robot['chassis_power_buffer_j'])
            self.power_buffer_j = self.match.buffer if self.match else [self.power_buffer_max_j] * len(self.carts)
            self.power_w = [3.] * len(self.carts)
            self.power_limited = [False] * len(self.carts)
            self.output = [3. / self.power_limit(i) for i in range(len(self.carts))]
            for i, cart in enumerate(self.carts):
                self.referee.register(i, cart.projectile_type)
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
        """The referee samples the estimated electrical draw at 10 Hz in RMUL."""
        motors = getattr(car, 'chassis_motors', car.motors) if self.match else car.motors
        torque = self.data.ctrl[motors]
        cut = self.match and self.tick * 2 < self.match.seats[i].chassis_until()
        if cut:
            torque[:] = 0.
        # Native commands are float32 and can round just past the MJCF limit.
        bounds = self.model.actuator_ctrlrange[motors]
        np.clip(torque, bounds[:, 0], bounds[:, 1], out=torque)
        omega = self.data.actuator_velocity[motors]
        mechanical = float(np.abs(torque * omega).sum()) / .85
        copper = .08 * float(torque @ torque)
        watts = 3. + mechanical + copper
        limit, energy = self.power_limit(i), self.power_buffer_j[i]
        if self.match:
            now = (self.tick + 1) * 2
            if cut or car.disabled:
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
        self.power_buffer_j[i] = min(self.power_buffer_max_j, max(0., energy + (limit-watts)*PERIOD))
        self.output[i] = min(1., watts/limit)

    @staticmethod
    def _fields(car, control):
        """Keep the turret fields for a vehicle that carries a gimbal.

        The room protocol always sends yaw, pitch and posture after the
        launcher flags, so a vehicle without a turret drops them instead of
        receiving arguments it cannot take.
        """
        return control if getattr(car, 'gimbal', None) is not None else control[:7]

    def step(self, controls):
        if self.ended:
            return
        data = self.data
        armed = self.shooter is not None
        if armed:
            for i, car in enumerate(self.carts):
                if self.alive(i):
                    car.enable()
                else:
                    car.disable(data)
                car.prepare(data)
        if self.chassis:
            mj.mj_step1(self.model, data)
        shots = []
        for i, car in enumerate(self.carts):
            if not armed or not car.disabled:
                control = controls[i]
                if control is None:
                    control = self.target_control()
                if car.drive(data, *self._fields(car, control)):
                    shots.append(i)
            elif self.chassis:
                car.observe_disabled(data)
            if self.shooter:
                self._power(i, car)
                car.begin_flight_step(data)
        if self.chassis:
            if shots:
                # Release changed free-joint positions and velocities after feedback.
                # Rebuild derived state once for all launches, without integrating.
                mj.mj_step1(self.model, data)
            mj.mj_step2(self.model, data)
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
        if not self.shooter and self.tick % 10 == 0:
            for i, car in enumerate(self.carts):
                k = car.qvel_adr + 6
                if self.chassis:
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
            cars.append(dict(imu=imu, i=i, team=self.teams[i], p=p[:3].round(5).tolist(),
                             q=p[3:].round(6).tolist(), v=round(math.hypot(v[0], v[1]), 4),
                             w=round(float(v[5]), 4), power=round(self.output[i], 4)))
            if self.chassis:
                cars[-1]['drive'] = car.telemetry(self.data)
            if self.shooter:
                cars[-1]['projectiles'] = car.projectiles(self.data)
                if cars[-1]['projectiles']:
                    # Position arrays compact as objects disappear. Keep the
                    # pool identity alongside them for render interpolation.
                    cars[-1]['projectile_ids'] = list(car.flying())
            if self.shooter:
                power = dict(power_w=round(self.power_w[i], 5), power_limit_w=self.power_limit(i),
                             power_buffer_j=round(self.power_buffer_j[i], 6),
                             power_buffer_max_j=self.power_buffer_max_j, power_limited=self.power_limited[i])
                cars[-1].update(power)
                cars[-1]['drive'].update(power)
            if self.referee is not None:
                cars[-1]['referee'] = summary['cars'][i]
                if self.match and 'launcher' in cars[-1]['drive']:
                    cars[-1]['drive']['launcher']['ammo_max'] = summary['cars'][i]['ammo_max']
        return dict(t=round(self.tick * PERIOD, 3), cars=cars,
                    referee=summary, resultReason=reason,
                    scores=[self.league.scores.get(k) for k in ('red', 'blue')],
                    heldSeconds=self.league.held_seconds.copy() if self.free and self.league.zones else {},
                    ball=self.ball.frame(self.data) if self.ball else None,
                    ended=self.ended, winner=winner, targetMode=self.target_mode,
                    heatMode=self.referee.heat_mode if self.referee else 'standard',
                    zones=self.league.zones)
