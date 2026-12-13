"""Physics for a shared driving practice session. No device connections."""
import math
import mujoco as mj
import numpy as np
from . import cross
from .cross_referee import Referee
from .league import League, duration
from .cart import Cart, CartProfile, body, load_profile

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
        custom = profile=='cross'
        configuration = self.default = cross.definition() if custom else load_profile(profile)
        self.shooter = cross.shooter_definition() if custom and cross.SHOOTER_INSTALLED else None
        self.gimbal = (cross.gimbal_definition()
                       if custom and self.shooter and cross.GIMBAL_INSTALLED else None)
        self.relief = bool(relief and field == 'ul3')
        self.vehicles = {}
        self.free = free
        self.spawns = terrain.spawns(field, relief=True) if self.relief else terrain.spawns(field)
        options = dict(relief=True) if self.relief else {}
        if custom:
            bodies,options['mechanisms'] = cross.build(self.spawns,configuration,self.shooter,self.gimbal)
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
        if custom:
            self.carts = [cross.CrossCart(self.model, i, configuration, self.shooter, self.gimbal)
                          for i in range(len(self.spawns))]
        else:
            self.carts = [Cart(self.model, i, configuration) for i in range(len(self.spawns))]
        self.referee = None
        if self.shooter:
            self.referee = Referee(self.shooter)
            for i, cart in enumerate(self.carts):
                cart.referee = self.referee
                self._bind_armor(i, cart)
        if custom:
            self.chassis = self.carts[0].info(configuration)
        self.teams = [int(i >= len(self.carts) // 2) for i in range(len(self.carts))]
        self.reset()

    def _bind_armor(self, index, cart):
        """Publish the armor modules of one vehicle."""
        self.referee.register(index, cart.geometry['type'])

    def set_vehicle(self, seat, definition):
        """Reconfigure the existing chassis topology without moving any vehicle."""
        if self.chassis:
            raise ValueError('过洞步兵使用独立的轮组模型。请先切换到标准样车或重载样车，再导入样车参数。')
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

    def reset(self):
        mj.mj_resetData(self.model, self.data)
        mj.mj_forward(self.model, self.data)
        self.tick = 0
        self.league = League(self.field, free=self.free)
        self.output = [0.] * len(self.carts)
        # Start after settling, with no residual drive from the previous round.
        for _ in range(400):
            self.step([STOP] * len(self.carts))
        self.tick = 0
        self.output = [0.] * len(self.carts)
        self.league = League(self.field, free=self.free)

        if self.chassis:
            # Zero the displayed encoders once the initial drop has settled.
            for car in self.carts:
                car.angles.fill(0.)
                car.reset()
        if self.referee is not None:
            self.referee.reset()
            for i, cart in enumerate(self.carts):
                cart.pending_shot = False
                self._bind_armor(i, cart)
        if self.ball:
            self.ball.release(self.data)

    def _occupants(self):
        return [(self.teams[i], *self.data.qpos[c.qpos_adr:c.qpos_adr+2])
                for i, c in enumerate(self.carts)]

    @staticmethod
    def _fields(car, control):
        """Keep the turret fields for a vehicle that carries a gimbal.

        The room protocol always sends yaw, pitch and posture after the
        launcher flags, so a vehicle without a turret drops them instead of
        receiving arguments it cannot take.
        """
        return control if getattr(car, 'gimbal', None) is not None else control[:7]

    def step(self, controls):
        data = self.data
        if self.chassis:
            # The launcher updates its magazine constraint before the solver
            # builds the constraint rows for this step.
            for i, car in enumerate(self.carts):
                car.prepare(data, *self._fields(car, controls[i]))
            # Evaluate the current contact and velocity state before the controller.
            mj.mj_step1(self.model,data)
        for i, car in enumerate(self.carts):
            car.drive(data, *self._fields(car, controls[i]))
        if self.chassis:
            mj.mj_step2(self.model,data)
        if self.referee is not None:
            now_ms = int(round(data.time*1000))
            for i, car in enumerate(self.carts):
                if car.pending_shot:
                    car.pending_shot = False
                    self.referee.shot(i, car.projectile_type, car.launch_speed, now_ms)
            self.referee.tick(now_ms)
            self.referee.scan(data, self.carts, now_ms)
        else:
            mj.mj_step(self.model, data)
        self.tick += 1
        if self.ball:
            self.ball.step(data, self.tick * PERIOD)
        if self.league.zones and self.tick % 10 == 0:
            occupants = self._occupants()
            self.league.observe(occupants, self.tick * PERIOD)
            if self.tick % 500 == 0:
                self.league.step(occupants)
        if self.tick % 25 == 0:
            if not np.isfinite(data.qpos).all() or any(w.number for w in data.warning):
                raise RuntimeError("物理求解异常，请重置本局")
        if self.tick % 10 == 0:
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
                cars[-1]['projectiles'] = car.projectiles(self.data)
            if self.referee is not None:
                cars[-1]['referee'] = self.referee.snapshot(i)
        return dict(t=round(self.tick * PERIOD, 3), cars=cars,
                    referee=self.referee.frame(self.teams) if self.referee is not None else None,
                    scores=[self.league.scores.get(k) for k in ('red', 'blue')],
                    heldSeconds=self.league.held_seconds.copy() if self.free and self.league.zones else {},
                    ball=self.ball.frame(self.data) if self.ball else None,
                    ended=self.ended, winner=self.league.winner, zones=self.league.zones)
