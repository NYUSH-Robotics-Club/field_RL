"""Offline STEP triangle clearance audit. Install python-fcl in the CAD environment."""
import argparse
from collections import defaultdict
from math import cos, sin
from pathlib import Path

import fcl
import numpy as np

from arena.heavy_arm import DURATION, OVER, SERVICE, forward, guide, transfer
from tools.build_heavy import FLU, arm_geometry, extent, extract, partition, placement, poses, rz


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
            fixed['chassis'].append((points, part.f))
            continue
        if group not in rest:
            continue
        R, t = placement(group, o.path[1], arm, None)
        local = points @ R.T + t
        if group in ('PitchCradle', 'YawCradle'):
            key = ('guides' if o.pid in (280, 333, 174) else
                   'tower' if 211 in o.path else 'hopper' if 72 in o.path else
                   'latch' if 201 in o.path or 236 in o.path else 'base')
            fixed[key].append(((local+rest[group][0]) @ rz(SERVICE).T, part.f))
        else:
            if group == 'DetachHead' and o.pid in (22, 126):
                local[:, 1] += .000150632
            moving[group].append((local, part.f))
    return [{k: mesh(items) for k, items in groups.items()} for groups in (moving, fixed)]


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
                if k == 'ArmBase' and name == 'chassis':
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
    args = parser.parse_args()
    instances, _, geometry = extract(args.step)
    sweep(instances, geometry)
