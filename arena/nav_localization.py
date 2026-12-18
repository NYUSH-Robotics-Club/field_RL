"""Planar encoder/gyro prediction and robust scan-to-map alignment."""
import math

import numpy as np

from .nav_packet import MixedDriveCalibration, SensorPacket


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def rotate(points, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return points @ np.array(((c, s), (-s, c)))


def level(packet: SensorPacket):
    """Estimate the local floor plane from nearby low returns, rejecting steps."""
    nominal = packet.calibration.body_height_m
    xyz = packet.xyz.copy()
    for axis, translation in enumerate(packet.mount):
        xyz[:, axis] += translation
    x, y, z = xyz.T
    floor = (np.abs(z + nominal) < .042) & (x*x + y*y < 2.25)
    samples = xyz[np.flatnonzero(floor)[::6]]
    slope = np.zeros(2)
    height = nominal
    if len(samples) >= 50:
        a = np.column_stack((samples[:, :2], np.ones(len(samples))))
        fit = np.linalg.lstsq(a, samples[:, 2], rcond=None)[0]
        if abs(fit[2] + nominal) < .026 and np.linalg.norm(fit[:2]) < .06:
            slope, height = fit[:2], -float(fit[2])
    xyz[:, 2] += height - xyz[:, :2] @ slope
    # Small-angle horizontal correction for body pitch/roll.
    delta = xyz[:, 2] - height
    xyz[:, 0] += delta*slope[0]
    xyz[:, 1] += delta*slope[1]
    return xyz, height


def mixed_velocity(packet):
    """Fit body translation from rolling speeds after removing yaw and pivot motion."""
    xx = xy = yy = bx = by = 0.
    for w, omega, theta, rate in zip(packet.calibration.wheels, packet.wheel_rates,
                                     packet.steer_angles, packet.steer_rates, strict=True):
        ax, ay, x, y = w.ax, w.ay, w.x, w.y
        ux = uy = 0.
        if w.pivot is not None:
            px, py = w.pivot
            c, s = math.cos(theta), math.sin(theta)
            ax, ay = c*ax - s*ay, s*ax + c*ay
            dx, dy = x - px, y - py
            rx, ry = c*dx - s*dy, s*dx + c*dy
            x, y = px + rx, py + ry
            ux, uy = -rate*ry, rate*rx
        ux -= packet.gyro_z*y
        uy += packet.gyro_z*x
        speed = w.radius*omega
        if w.pivot is not None:
            # A tire also constrains lateral slip. This keeps the solve
            # observable when both tires line up with the two omni axes.
            xx += 1.
            yy += 1.
            bx += ax*speed - ux
            by += ay*speed - uy
        else:
            speed -= ax*ux + ay*uy
            xx += ax*ax
            xy += ax*ay
            yy += ay*ay
            bx += ax*speed
            by += ay*speed
    det = xx*yy - xy*xy
    return (yy*bx - xy*by)/det, (xx*by - xy*bx)/det


class Localizer:
    def __init__(self):
        self.t = None
        self.x = self.y = self.yaw = self.speed = 0.
        self.matches = 0
        self.correction = 0.

    @property
    def xy(self):
        return self.x, self.y

    def predict(self, packet: SensorPacket):
        if self.t is None:
            if packet.t != 0 or packet.placement is None:
                raise ValueError('缺少开局放置指令')
            self.x, self.y, self.yaw = packet.placement
            self.t = packet.t
            return
        if packet.placement is not None or packet.t < self.t:
            raise ValueError('本局不可重设定位')
        dt = packet.t - self.t
        self.t = packet.t
        calibration = packet.calibration
        if isinstance(calibration, MixedDriveCalibration):
            forward, left = mixed_velocity(packet)
        else:
            # Inverse of the four 45-degree rolling directions, FL FR RL RR.
            a, b, c, d = packet.wheel_rates
            k = calibration.wheel_radius_m * math.sqrt(2) / 4
            forward = k*(a+b+c+d)*calibration.forward_gain
            left = k*(-a+b+c-d)*calibration.left_gain
        self.speed = math.hypot(forward, left)
        turn = dt * packet.gyro_z
        mid = self.yaw + .5*turn
        self.x += dt * (forward*math.cos(mid) - left*math.sin(mid))
        self.y += dt * (forward*math.sin(mid) + left*math.cos(mid))
        self.yaw = wrap(self.yaw + turn)

    def project(self, local):
        return rotate(local, self.yaw) + self.xy

    def align(self, points, grid):
        """Point-to-line ICP against previously mapped vertical faces.

        Fit a line to nearby occupied column centroids. Reject corners,
        isolated returns and large residuals. The gyro constrains rotation
        and the encoder prior keeps an unobservable direction stable.
        """
        if len(points) < 8:
            return
        centers = grid.faces
        cells = grid.cells(self.project(points))
        valid = (cells >= 2).all(axis=1) & (cells < grid.size-2).all(axis=1)
        cells, points = cells[valid], points[valid]
        if not len(points):
            return
        ij = cells[:, None, :] + _NEIGHBORS
        cloud = centers[ij[:, :, 0], ij[:, :, 1]]
        mask = np.isfinite(cloud[:, :, 0])
        n = mask.sum(axis=1)
        mean = np.nansum(cloud, axis=1) / np.maximum(1, n[:, None])
        offsets = np.where(mask[:, :, None], cloud - mean[:, None, :], 0.)
        cov = offsets.transpose(0, 2, 1) @ offsets
        values, vectors = np.linalg.eigh(cov)
        good = (n >= 4) & (values[:, 1] > .025) & (values[:, 0] < .003*values[:, 1])
        if good.sum() < 8:
            return
        normals = vectors[good, :, 0]
        delta = rotate(points[good], self.yaw)
        residual = ((delta + self.xy - mean[good]) * normals).sum(axis=1)
        angular = delta[:, 0]*normals[:, 1] - delta[:, 1]*normals[:, 0]
        jac = np.column_stack((normals, angular))
        weights = np.maximum(0., 1 - (residual/.065)**2)**2
        if weights.sum() < 6:
            return
        h = jac.T * weights
        step = np.linalg.solve(h @ jac + np.diag([4., 4., 500.]), -h @ residual)
        if math.hypot(*step[:2]) > .04 or abs(step[2]) > .01:
            return
        dx, dy, da = map(float, step * .65)
        self.x += dx
        self.y += dy
        self.yaw = wrap(self.yaw + da)
        self.correction += math.hypot(dx, dy)
        self.matches += 1


_NEIGHBORS = np.array([(i, j) for i in range(-2, 3) for j in range(-2, 3)])
