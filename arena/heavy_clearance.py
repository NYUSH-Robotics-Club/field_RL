"""Heavy commanded-pose guard. Coordinates in metres, evaluated before mj_step1."""
from math import dist
import mujoco as mj
import numpy as np

from . import heavy_arm as kin


class Clearance:
    """Use the same joint tree and hulls as the contact solver, on scratch data."""

    def __init__(self, model, prefix):
        self.model = model
        self.probe = None
        self.benches = []
        links, fixed = {}, {}
        for i in range(model.ngeom):
            name = model.geom(i).name
            if name in ('red_corner', 'blue_corner'):
                self.benches.append(i)
            for tag, ids in (('_hull_', links), ('_guard_', fixed)):
                if name.startswith(prefix+tag):
                    ids[name[len(prefix+tag):]] = i
        self.head = links.pop('DetachHead')
        self.links = tuple(links.values())
        self.vertices = {}
        for i in (*self.links, self.head):
            mesh = model.geom_dataid[i]
            start = model.mesh_vertadr[mesh]
            self.vertices[i] = model.mesh_vert[start:start+model.mesh_vertnum[mesh]]
        # The turntable is bolted through the deck. Only this pair shares
        # the p87 bearing plane. Do not exclude the rest of the Frame.
        pairs = [(i, j) for i in (*self.links, self.head) for j in fixed.values()
                 if (i, j) != (links['ArmBase'], fixed['Frame_deck'])]
        self.a, self.b = np.asarray(pairs).T
        self.allowance = np.where((self.b == fixed['Carrier3']) &
                                  np.isin(self.a, [links['ArmBase'], links['ArmLower']]), .001, .005)
        self.radius2 = (model.geom_rbound[self.a]+model.geom_rbound[self.b]+self.allowance)**2
        self.receiver = {j for name, j in fixed.items() if name.startswith(('PitchCradle', 'YawCradle'))}

    def request(self, point):
        """Classify the unprojected operator request in world coordinates."""
        x, y, z = self.origin + self.rotation @ point
        if z < 0:
            return 'floor'
        if self.benches and z <= .403+.005:
            # Eight half-planes of the two mirrored UL3 workbenches.
            for s in (1, -1):
                u, v = abs(s*x+5.625), abs(s*y-3.775)
                if u <= .380 and v <= .230 and u+v <= .550+.005*2**.5:
                    return 'workbench'

    def check(self, car, data, pose, *, preview=False):
        m = self.model
        if self.probe is None:
            self.probe = mj.MjData(m)
        d = self.probe
        d.qpos[:] = data.qpos
        d.qpos[car.arm_q] = pose
        carrying = car.carrying
        if carrying:
            base = d.qpos[car.qpos_adr:car.qpos_adr+7]
            root = d.joint(car.payload).qpos
            rot = np.empty(9)
            mj.mju_quat2Mat(rot, base[3:])
            root[:3] = base[:3]+rot.reshape(3, 3) @ car.head
            mj.mju_mulQuat(root[3:], base[3:], kin.SERVICE_QUAT)
        mj.mj_fwdKinematics(m, d)
        xyz = d.geom_xpos
        margin = .018 if preview else .005
        # Allow only the near-vertical takeoff/landing stroke to enter
        # the 5 mm buffer. Require positive sole clearance even there.
        landing = (carrying and dist(car.head[:2], car.local_stage[:2]) < .008
                   and abs(car.head[2]-car.local_stage[2]) < .05)
        moving = (*self.links, self.head) if carrying else self.links
        for i in moving:
            limit = .00001 if i == self.head and landing else margin
            for j in self.benches:
                if mj.mj_geomDistance(m, d, i, j, limit+.0001, None) < limit:
                    return 'workbench'
            # UC's sloped support is below the world origin.
            normal = car.support_normal if car.banked else kin.Z
            height = (xyz[i]-car.stage_xyz) @ normal if car.banked else xyz[i, 2]
            if height < m.geom_rbound[i]+limit:
                local = normal @ d.geom_xmat[i].reshape(3, 3)
                if height+(self.vertices[i] @ local).min() < limit:
                    return 'floor'
        # Reject distant CAD regions by bounding spheres, then use GJK.
        delta = xyz[self.a]-xyz[self.b]
        near = np.einsum('ij,ij->i', delta, delta) < self.radius2
        if not carrying:
            near &= self.a != self.head
        for idx in np.flatnonzero(near):
            i, j = self.a[idx], self.b[idx]
            if i == self.head and j in self.receiver:
                # Concave guide slots are filled by convexification. The
                # keyed slide is audited separately on the STEP triangles.
                x, y, z = kin.KEY.T @ car.head-car.arm['dock_m']
                if -.0001 <= x <= .1481 and abs(y) < .0001 and abs(z) < .0001:
                    continue
            limit = self.allowance[idx]
            if mj.mj_geomDistance(m, d, i, j, limit+.0001, None) < limit:
                return 'chassis'
        if preview:
            # The unloaded free wrist must also clear the parked launcher.
            for i in self.links:
                if mj.mj_geomDistance(m, d, i, self.head, .006, None) < .005:
                    return 'chassis'
