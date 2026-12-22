"""Offline STEP triangle clearance audit. Install python-fcl in the CAD environment."""
import argparse
from collections import defaultdict
from math import cos, sin
from pathlib import Path

import fcl
import numpy as np

from arena.heavy_arm import ABOVE, DURATION, LATCH, PICK, OVER, SERVICE, forward, guide, transfer
from tools.build_heavy import DOCK, PIVOT, FLU, arm_geometry, extent, extract, partition, placement, poses, rz


def mesh(parts):
    vertices, faces, n = [], [], 0
    for points, indices in parts:
        vertices.append(points)
        faces.append(indices+n)
        n += len(points)
    tree = fcl.BVHModel()
    tree.beginModel(sum(map(len, faces)), n)
    tree.addSubModel(np.vstack(vertices), np.vstack(faces))
    tree.endModel()
    return fcl.CollisionObject(tree)


def bodies(occurrences, parts, arm):
    origin = FLU @ next(o.p for o in occurrences if o.pid == 205)
    origin[2] = 0.
    moving, fixed = defaultdict(list), defaultdict(list)
    rest = poses(arm)
    for o in occurrences:
        if o.pid not in parts or o.pid == 80:
            continue
        part = parts[o.pid]
        points = part.v @ (FLU @ o.R).T + FLU @ o.p - origin
        group = partition(o.path, extent(points).mean(0))
        if group == 'Frame' or group.startswith(('Carrier', 'Wheel')):
            fixed[group].append((points, part.f))
            continue
        if group not in rest:
            continue
        R, t = placement(group, o.path[1], arm, None)
        local = points @ R.T + t
        if group in ('PitchCradle', 'YawCradle'):
            key = ('YawCradle' if group == 'YawCradle' else 'guides' if o.pid in (280, 333, 174) else
                   'tower' if 211 in o.path else 'hopper' if 72 in o.path else
                   'latch' if 201 in o.path or 236 in o.path else 'base')
            fixed[key].append(((local+rest[group][0]) @ rz(SERVICE).T, part.f))
        else:
            if group == 'DetachHead' and o.pid in (22, 126):
                local[:, 1] += .000150632
            moving[group].append((local, part.f))
    return [{k: mesh(items) for k, items in groups.items()} for groups in (moving, fixed)]


def folded_arm():
    """Cover the static yaw/pitch target sector, including the sloped stop."""
    import mujoco as mj
    from arena.heavy import LOCAL
    from arena.world import World

    world = World('ul3', profile='mixed', free=True)
    car = world.heavies[0]
    model, data = world.model, world.data
    car.phase = DURATION
    car._pose()
    car.prepare(data)
    guard = car.clearance
    obstacles = (*guard.receiver, guard.head)
    yaw, pitch = [car.gimbal_actuators[n][2] for n in ('yaw', 'pitch')]
    best = (float('inf'),)
    count = 0
    step = .005
    for p in np.linspace(-.28, .52, 161):
        data.qpos[pitch] = p
        limit = min(.045, .010-.27*p)
        for y in np.linspace(-.91, limit, 1+int(np.ceil((limit+.91)/step))):
            data.qpos[yaw] = y
            car.locate(data)
            mj.mj_fwdKinematics(model, data)
            best = min(best, min((mj.mj_geomDistance(model, data, i, j, .04, None), i, j)
                                 for i in guard.links for j in obstacles))
            count += 1

    # For either rotation a point moves at most radius * angular displacement.
    # Moving to the nearest pitch row shifts the yaw boundary by at most
    # .27*step/2. The remaining nearest-column error is at most step/2.
    radius = 0.
    with np.load(LOCAL/'heavy-hulls.npz') as hulls:
        for name, vertices in hulls.items():
            if name.startswith('guard_PitchCradle') or name == 'DetachHead':
                if name == 'DetachHead':
                    vertices = vertices+DOCK-PIVOT
                radius = max(radius, np.linalg.norm(vertices, axis=1).max()+np.linalg.norm(PIVOT[:2]))
            elif name.startswith('guard_YawCradle'):
                radius = max(radius, np.linalg.norm(vertices[:, :2], axis=1).max())
    gap, arm, receiver = best
    bound = gap-radius*step*2.27/2
    print('Folded arm', count, model.geom(arm).name, model.geom(receiver).name,
          f'{gap*1000:.4f} mm, static sector lower bound {bound*1000:.4f} mm')
    if bound <= .005:
        raise ValueError('Insufficient folded-arm clearance')


def workbench(perturbed):
    """Replay real 500 Hz suspension, gimbal and welds, in both directions."""
    import mujoco as mj
    from arena.world import World, STOP
    world = World('ul3', profile='mixed', free=True)
    model, data = world.model, world.data
    pairs = []
    for car, sign, side in zip(world.heavies, (1, -1), ('red', 'blue')):
        if perturbed:
            base = data.qpos[car.qpos_adr:car.qpos_adr+7]
            base[:2] += [.008, -.010*sign]
            mj.mju_quatIntegrate(base[3:], np.array([0., 0., .006*sign]), 1.)
            car.locate(data)
        pairs.append((car, side, model.geom(side+'_corner').id))
    gaps = defaultdict(lambda: (float('inf'), 0))
    cuts = (1420, 5000, PICK, ABOVE, 8100, OVER, LATCH, 11240)
    labels = ('rise', 'approach', 'close', 'lift', 'cross', 'align', 'insert', 'release', 'return')
    for tick in range(2*DURATION+1):
        if tick in (0, DURATION):
            for car in world.heavies:
                if not car.heavy_head():
                    raise ValueError(f'Cannot start stroke at {tick}')
        # Use the committed joint positions, including post-step suspension.
        mj.mj_fwdKinematics(model, data)
        for car, side, bench in pairs:
            if car.phase != min(tick, 2*DURATION-tick):
                raise ValueError((side, tick, car.phase, car.vr.reason))
            stage = labels[sum(car.phase >= t for t in cuts)]
            guard = car.clearance
            for link in (*guard.links, guard.head):
                gap = 1000*mj.mj_geomDistance(model, data, link, bench, 2., None)
                if link == guard.head and not car.carrying and not car.head_mounted:
                    if abs(gap) > .0001:
                        raise ValueError(('resting sole', gap))
                    continue
                name = model.geom(link).name.split('_hull_')[1]
                if gap <= 0:
                    raise ValueError((side, tick, name, gap))
                key = side, stage, name
                gaps[key] = min(gaps[key], (gap, tick))
        if tick < 2*DURATION:
            world.step([STOP]*len(world.carts))
    for key, (gap, tick) in sorted(gaps.items()):
        print('offset' if perturbed else 'nominal', *key, f'{gap:.6f} mm at tick {tick}')


def sweep(occurrences, parts, stride=25):
    arm = arm_geometry()
    moving, fixed = bodies(occurrences, parts, arm)
    gaps = defaultdict(lambda: (float('inf'), 0))
    joints = []
    for tick in range(DURATION+1):
        q, head, clamp = transfer(arm, tick/500)
        joints.append(q)
        if tick % stride and tick != DURATION:
            continue
        frames = poses(dict(arm, standby_rad=q[:7], turntable=dict(standby_rad=q[7])))
        frames['DetachHead'] = (np.asarray(head), rz(SERVICE))
        roll = guide(arm, forward(arm, q))[2]
        for k, body in moving.items():
            pos, rot = frames[k]
            if k in ('JawA', 'JawB'):
                a = arm['finger_angle_rad']*clamp*(1-.19*abs(roll))*(1 if k == 'JawA' else -1)
                rot = rot @ [[1, 0, 0], [0, cos(a), -sin(a)], [0, sin(a), cos(a)]]
            body.setTransform(fcl.Transform(rot, pos))
        for k, body in moving.items():
            # The bearings, hinged links and jaw pins share contact surfaces.
            adjacent = {(j['parent'], j['node']) for j in arm['joints']}
            adjacent.update({('WristCrank','WristCoupler'), ('WristCoupler','ArmWrist'),
                             ('ForearmRoll','ArmWrist'), ('Gripper','JawA'), ('Gripper','JawB')})
            for other, obstacle in moving.items():
                pair = {k, other}
                if k >= other or any(pair == set(p) for p in adjacent):
                    continue
                if 'DetachHead' in pair and pair.intersection(('JawA','JawB')):
                    continue  # pad contacts are audited against p42 separately
                if fcl.collide(body, obstacle, fcl.CollisionRequest(), fcl.CollisionResult()):
                    raise ValueError(f'{k} intersects {other} at {tick}')
            for name, obstacle in fixed.items():
                # The intentional slide and seat are checked separately in heavy_dock_cad.
                if k == 'ArmBase' and name == 'Frame':
                    continue  # p87 bearing
                if k == 'DetachHead' and name == 'guides' and tick >= OVER:
                    continue
                d = fcl.distance(body, obstacle, fcl.DistanceRequest(), fcl.DistanceResult())
                gaps[k, name] = min(gaps[k, name], (d*1000, tick))
    for (body, obstacle), (gap, tick) in sorted(gaps.items(), key=lambda r: r[1]):
        print(f'{body:12} {obstacle:8} {gap:8.3f} mm at {tick/500:6.3f} s')
    rates = np.diff(joints, axis=0)*500
    print('Joint maxima (rad/s, rad/s²)', abs(rates).max(), abs(np.diff(rates, axis=0)).max()*500)
    if min(gaps.values())[0] <= 0:
        raise ValueError('Unexpected contact with the permanent receiver')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('step', type=Path)
    parser.add_argument('--workbench', action='store_true', help='Also replay both UL3 workbenches')
    args = parser.parse_args()
    instances, _, geometry = extract(args.step)
    sweep(instances, geometry)
    if args.workbench:
        folded_arm()
        for perturbed in (False, True):
            workbench(perturbed)
