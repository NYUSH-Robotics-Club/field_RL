"""Heavy coupling reactions. All measurements are taken on the payload side."""
from math import atan2, degrees, hypot, radians, remainder, sin, pi

import mujoco as mj
import numpy as np

# p25 is keyed by the opposed p280/p333 guide faces, 100 mm apart.
INDEX_RAD = 0.
SPAN_M = .100
RIM_M = .085
ARM_SERVO = 'solref=".004 1" solimp=".9999 .9999 .001"'


def servo_constraints(name, arm, gimbal):
    # Seven motors, index table and the two passive linkage reactions are solved WITH the grasp
    # weld. Otherwise the arm can fall under the load during mj_step2 even
    # though the controller restores its joint trajectory after integration.
    joints = [j['name'] for j in arm['joints']]
    joints.extend(['arm_base_yaw', 'arm_coupler', 'arm_rocker'])
    if gimbal:
        joints.extend(['gimbal_yaw', 'gimbal_pitch'])
    return ''.join(f'<joint name="{name}_hold{i}" joint1="{name}_{joint}" '
                   f'active="false" {ARM_SERVO}/>' for i, joint in enumerate(joints))


def components(wrench):
    x, y, z, mx, my, mz = wrench
    return np.array([z, hypot(x, y), hypot(mx, my), mz])


class Dock:
    def __init__(self, car, name, gimbal):
        self.model = m = car.model
        self.v = int(m.jnt_dofadr[car.payload])
        self.q = int(m.jnt_qposadr[car.payload])
        self.grip = np.array(car.arm['grip_offset_m'])
        self.pitch = np.array([-.025, 0., .23813981443])
        self.origin = np.array(car.arm['dock_m'])
        start = m.equality(name+'_hold0').id
        self.servos = slice(start, start+(12 if gimbal else 10))
        self.generalized = np.zeros(m.nv)
        self.reset()

    def reset(self):
        self.index = INDEX_RAD
        self.wrench = np.zeros(6)
        self.wrist = np.zeros(6)
        self.peak = np.zeros(4)
        self.wrist_peak = np.zeros(2)
        self.misalignment = self.gap = self.tilt = 0.
        self.blocked = False
        self.engaged = False
        self.recoil = self.applied = None

    def pose(self, car, data):
        """p25 lower datum in the rotating pitch frame and its relative twist."""
        yaw, pitch = data.qpos[car.brake_angles] if car.gimbal else (0., 0.)
        dy, dp = data.qvel[car.gimbal_dofs] if car.gimbal else (0., 0.)
        q = np.empty(4)
        mj.mju_mulQuat(q, np.array([np.cos(yaw/2), 0., 0., sin(yaw/2)]),
                       np.array([np.cos(pitch/2), 0., -sin(pitch/2), 0.]))
        R = np.empty(9)
        mj.mju_quat2Mat(R, q)
        R = R.reshape(3, 3)
        lever = R @ (self.origin-self.pitch)
        x = self.pitch[0]
        pivot = np.array([x*np.cos(yaw), x*sin(yaw), self.pitch[2]])
        omega = np.array([dp*sin(yaw), -dp*np.cos(yaw), dy])
        vel = np.cross(omega, lever) + dy*np.array([-pivot[1], pivot[0], 0.])
        return (pivot+lever, q, R), (vel, omega)

    def alignment(self, car, data):
        """Check the actual free joints before changing load path, in dock FLU."""
        q = data.qpos[car.qpos_adr:car.qpos_adr+7]
        head = data.qpos[self.q:self.q+7]
        r = np.empty(9)
        mj.mju_quat2Mat(r, q[3:])
        r = r.reshape(3, 3)
        relative = r.T @ (head[:3]-q[:3])
        (pos, _, matrix), (linear, angular) = self.pose(car, data)
        error = matrix.T @ (relative-pos)
        h = np.empty(9)
        mj.mju_quat2Mat(h, head[3:])
        rotation = matrix.T @ r.T @ h.reshape(3, 3)
        self.tilt = atan2(hypot(*rotation[:2, 2]), rotation[2, 2])
        yaw = atan2(rotation[1, 0], rotation[0, 0])
        clock = remainder(yaw-self.index, 2*pi)
        self.misalignment = 1000*(hypot(*error[:2])+SPAN_M*abs(sin(clock/2)))
        self.gap = 1000*error[2]
        v = data.qvel[car.qvel_adr:car.qvel_adr+6]
        vel = data.qvel[self.v:self.v+6]
        relative_v = r.T @ (vel[:3]-v[:3])-np.cross(v[3:], relative)
        relative_v -= linear
        omega = matrix @ rotation @ vel[3:]-v[3:]-angular
        return (self.misalignment <= .20 and abs(error[2])+RIM_M*sin(self.tilt) <= .0001
                and self.tilt <= radians(.1) and abs(yaw) <= radians(.20)
                and np.linalg.norm(relative_v) <= .010
                and np.linalg.norm(omega) <= .05)

    def drive(self, car, data):
        if not car.head_mounted:
            # Step1 builds the rows. Set the driven joint accelerations at
            # the same reference as the arm trajectory, before the force solve.
            ids = data.efc_id[:data.ne]
            mask = (ids >= self.servos.start) & (ids < self.servos.stop)
            targets = car.joint_accel.copy()
            targets[10:] = 0.
            data.efc_aref[:data.ne][mask] = targets[ids[mask]-self.servos.start]
            if car.carrying:
                # Relative rotation about the handle is commanded. Do not
                # damp it as an angular tracking error in the moving weld.
                rows = np.flatnonzero(ids == car.grasp)[3:]
                data.efc_aref[rows] += data.efc_vel[rows]*data.efc_KBIP[rows, 1]
        if self.recoil is not None:
            force, point, remaining = self.recoil
            share = min(remaining, car.dt)
            # The base launcher assigns exit velocity directly. Balance that
            # impulse exactly once over the equivalent nip-to-exit interval.
            self.applied = np.zeros(self.model.nv)
            mj.mj_applyFT(self.model, data, force*(share/car.dt), np.zeros(3),
                          point, car.launcher_body_id, self.applied)
            data.qfrc_applied[:] += self.applied
            self.recoil = (force, point, remaining-share) if remaining > share else None

    def launch(self, car, data):
        geo = car.geometry
        axis = data.xmat[car.launcher_body_id].reshape(3, 3)[:, 0].copy()
        duration = 2*(geo['muzzle_x']-geo['nip_x'])/car.launch_speed
        force = -axis*(geo['mass']*car.launch_speed/duration)
        self.recoil = force, car._station(data, geo['nip_x']), duration

    def sample(self, car, data):
        """Use J_weld.T @ lambda ONLY. Contacts and the other seats are excluded."""
        if self.applied is not None:
            data.qfrc_applied[:] -= self.applied
            self.applied = None
        if not (car.carrying or car.head_mounted):
            self.wrench.fill(0.)
            self.wrist.fill(0.)
            self.engaged = False
            self.misalignment = self.gap = self.tilt = 0.
            self.blocked = False
            return
        latch = car.head_mounted
        if latch and not self.engaged:
            self.peak.fill(0.)
        self.engaged = latch
        # Equality rows come first, but IDs are model-wide and rows move.
        eq = car.latch if latch else car.grasp
        rows = np.flatnonzero(data.efc_id[:data.ne] == eq)
        if len(rows) != 6:
            raise RuntimeError('Heavy coupling weld missing from constraint solve')
        forces = np.zeros(data.nefc)
        forces[rows] = data.efc_force[rows]
        mj.mj_mulJacTVec(self.model, data, self.generalized, forces)
        g = self.generalized[self.v:self.v+6]
        # Free translations are global. Rotational DOFs are body-local about
        # the free-joint origin, the CAD mating plane, not the subtree COM.
        force = data.xmat[car.head_id].reshape(3, 3).T @ g[:3]
        if latch:
            self.wrist.fill(0.)
            self.wrench[:3], self.wrench[3:] = force, g[3:]
            np.maximum(self.peak, abs(components(self.wrench)), out=self.peak)
        else:
            self.wrench.fill(0.)
            self.wrist[:3] = force
            self.wrist[3:] = g[3:]-np.cross(self.grip, force)
            np.maximum(self.wrist_peak, [np.linalg.norm(force), np.linalg.norm(self.wrist[3:])],
                       out=self.wrist_peak)
        if not self.blocked:
            self.alignment(car, data)

    def telemetry(self, car):
        axial, shear, bending, torsion = components(self.wrench)
        # Advisory screening ratios, not verified fastener strength.
        weight = self.model.body_subtreemass[car.head_id]*np.linalg.norm(self.model.opt.gravity)
        high = (abs(axial) > 2*weight or shear > weight or
                bending > 2*weight*.064 or abs(torsion) > weight*.040)
        # Conservative screening estimate on total pad friction to resist the load
        # and its pitching moment at the two ends of a 48.8 mm contact.
        fx, fy, fz, _, my, _ = self.wrist
        demand = hypot(fx, fz)+abs(my)/.0244
        state = ('MISALIGNED' if self.blocked else 'CARRYING' if car.carrying else
                 'UNMOUNTED' if not car.head_mounted else 'HIGH_LOAD' if high else 'OK')
        return dict(status=state, axial_n=axial, shear_n=shear, bending_nm=bending, torsion_nm=torsion,
                    peak_axial_n=self.peak[0], peak_shear_n=self.peak[1],
                    peak_bending_nm=self.peak[2], peak_torsion_nm=self.peak[3],
                    misalignment_mm=self.misalignment, gap_mm=self.gap, tilt_deg=degrees(self.tilt),
                    wrench=self.wrench.tolist(), grip_wrench=self.wrist.tolist(),
                    grip_n=np.linalg.norm(self.wrist[:3]), grip_nm=np.linalg.norm(self.wrist[3:]),
                    grip_friction_demand_n=demand,
                    peak_grip_n=self.wrist_peak[0], peak_grip_nm=self.wrist_peak[1])
