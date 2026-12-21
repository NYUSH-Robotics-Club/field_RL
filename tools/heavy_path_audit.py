"""Offline STEP triangle clearance audit. Install python-fcl in the CAD environment."""
import argparse
from collections import defaultdict
from itertools import combinations
from pathlib import Path

import fcl
import numpy as np

from arena import heavy_arm as kin
from arena.heavy_arm import DURATION, OVER, SERVICE, PICK, LATCH
from tools.turret_assembly import load_glb, ROOT
from tools.build_heavy import FLU, arm_geometry, extent, extract, partition, excluded, placement, poses, rz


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


def bodies(occurrences, catalog, parts, arm):
    origin = FLU @ next(o.p for o in occurrences if catalog[o.pid] == 'yaw轴承内上板')
    origin[2] = 0.
    groups = defaultdict(list)
    rest = poses(arm)
    for o in occurrences:
        if o.pid not in parts or excluded(o, catalog):
            continue
        part = parts[o.pid]
        points = part.v @ (FLU @ o.R).T + FLU @ o.p - origin
        group = partition(o, catalog, extent(points).mean(0))
        name = catalog[o.pid]
        R, t = placement(group, name, arm)
        local = points @ R.T + t
        if group in ('PitchCradle', 'YawCradle'):
            if name in ('云台左侧板', '云台右侧板', '云台中心后打印垫块'):
                key = 'guides'
            else:
                key = group
            groups[key].append(((local+rest[group][0]) @ rz(SERVICE).T, part.f))
        else:
            if group == 'DetachHead' and name == '握把':
                group = 'Handle'
            groups[group].append((local, part.f))
    return {k:mesh(items) for k,items in groups.items()}


def bench(sign, stage):
    # Chamfered perimeter of the actual red/blue corner in fields/ul3.glb.
    doc, read = load_glb(ROOT/'fields/ul3.glb')
    for m in doc['meshes']:
        primitive, = m['primitives']
        v = read(primitive['attributes']['POSITION']).astype(float)
        if len(v) == 8 and np.allclose(v[:,2], .403) and np.allclose(
                (sign*v[:,:2]).min(0), [-6.,3.55]):
            break
    else:
        raise ValueError('missing field workbench')
    p = (v-[-5.412*sign,3.74*sign,.403])@rz(-sign*np.pi/2)+stage
    p = p[np.argsort(np.arctan2(*(p-p.mean(0))[:,1::-1].T))]
    p[:,2] = stage[2]
    faces = [(0,i,i+1) for i in range(1,7)]
    for i in range(8):
        j = (i+1)%8
        faces.extend([(i,i+8,j),(j,i+8,j+8)])
    return mesh([(np.vstack([p,p-[0,0,.4]]),np.array(faces))])


def hit(a, b):
    return fcl.collide(a,b,fcl.CollisionRequest(),fcl.CollisionResult())


def position(objects, arm, row):
    frames = kin.poses(arm, row, row[-1])
    frames['Handle'] = frames['DetachHead'] = (row[8:11], rz(SERVICE))
    for key,(p,R) in frames.items():
        objects[key].setTransform(fcl.Transform(R,p))
    return frames


def pickup_cone(objects, arm):
    """Necessary reach test independent of the first six joint angles.

    In hand coordinates the J4-to-J7 unit vector is row zero of
    Rz(rocker) Ry(J7). The TCP offset rotates with the hand, whereas
    the p72 offset stays in the level head. Use precisely the same raw
    ForearmRoll and Gripper meshes as the path sweep, including J6B/D.
    """
    radius = np.linalg.norm(kin.PIVOTS[2])+np.linalg.norm(kin.PIVOTS[3]+kin.PIVOTS[4])
    reach = kin.PIVOTS[5,0]+kin.PIVOTS[6,0]+kin.GROUND
    tips = np.array([kin.routes(arm)[mode][-1] for mode in ('stow', 'dock')])
    pitches = sorted({kin.GRASP_PITCH, 0., *np.radians([-20., -25., -28.])})
    goals = np.array([rz(SERVICE) @ kin.ry(pitch) for pitch in pitches])
    v = (tips-kin.SHOULDER) @ goals-kin.TCP
    angles = np.linspace(*kin.LIMITS[7], 621)
    tested = np.zeros(v.shape[:2], dtype=int)
    clear = np.zeros_like(tested)
    best = np.full(tested.shape, np.inf)
    # Use the actual chain for J4 and J7. Express the displacement in
    # gripper coordinates before subtracting it from the target vector.
    rotations = np.array([kin.ry(h) for h in angles])
    for a in np.linspace(*kin.LIMITS[6], 246):
        frames = kin.chain((*kin.EXPORTED[:6], a, 0.))[0]
        p, R = frames['ForearmRoll']
        objects['ForearmRoll'].setTransform(fcl.Transform(R, p))
        wrist, rocker = frames['ArmWrist']
        link = wrist-frames['Forearm'][0]
        assert abs(np.linalg.norm(link)-reach) < 1e-10
        turns = rocker @ rotations
        distances = np.linalg.norm(v[:,:,None,:]-link @ turns, axis=-1)
        possible = distances <= radius
        tested += possible.sum(axis=-1)
        free = np.empty(len(angles), dtype=bool)
        for i, hand in enumerate(turns):
            objects['Gripper'].setTransform(fcl.Transform(hand, wrist))
            free[i] = not hit(objects['Gripper'], objects['ForearmRoll'])
        best = np.minimum(best, distances[...,free].min(axis=-1, initial=np.inf))
        clear += possible[...,free].sum(axis=-1)
    for k, pitch in enumerate(pitches):
        for i, mode in enumerate(('pickup', 'dock')):
            print(f'{mode} {np.degrees(pitch):.2f} deg, 0.01 rad grid, '
                  f'{clear[k,i]}/{tested[k,i]} within reach clear of ForearmRoll/Gripper, '
                  f'min J4 distance {best[k,i]*1000:.3f} mm, bound {radius*1000:.3f} mm, '
                  f'margin {(radius-best[k,i])*1000:.3f} mm', flush=True)
    return bool(clear[pitches.index(kin.GRASP_PITCH)].all())


# Exclude only links sharing a physical pin or a fixed attachment.
ADJACENT = {frozenset(pair.split()) for pair in (
    'Frame ArmBase', 'ArmBase ArmLower', 'ArmLower ArmUpper', 'ArmUpper UpperRoll',
    'UpperRoll Forearm', 'Forearm ForearmRoll', 'ForearmRoll WristCrank',
    'ForearmRoll ArmWrist', 'WristCrank WristCoupler', 'WristCoupler ArmWrist',
    'ArmWrist Gripper', 'Gripper JawA', 'Gripper JawB', 'DetachHead Handle')}


def sweep(occurrences, catalog, parts, stride=25):
    arm = arm_geometry()
    objects = bodies(occurrences,catalog,parts,arm)
    cone_ok = pickup_cone(objects, arm)
    failures = {}
    rate, accel, speed, motor_accel = 0., 0., 0., 0.
    for sign in (1,-1):
        for shift in (0., -.005, .005):
            stage = arm['stow_m']+np.array([shift,shift,0.])
            objects['Workbench'] = bench(sign, stage)
            trial = dict(arm, stow_m=stage)
            table = kin.plan(trial)
            q = table[:,:8]
            closure = np.array([kin.linkage(a) for a in q[:,6]])
            passive = closure[:,:2]
            # Compare analytical transmission to a centred finite difference.
            for a, ratio in zip(q[::stride,6], closure[::stride,2]):
                numerical = (kin.linkage(a+1e-6)[1]-kin.linkage(a-1e-6)[1])/2e-6
                assert abs(numerical-ratio) < 1e-7
            angles = np.column_stack((q,passive,table[:,11]*arm['finger_angle_rad']))
            assert np.all((q >= kin.LIMITS[:,0]) & (q <= kin.LIMITS[:,1]))
            # Dismount uses the identical rows in reverse, including both dwells.
            for path in (angles,angles[::-1]):
                velocity = np.diff(path,axis=0)*500
                rate = max(rate,abs(velocity).max())
                acceleration = abs(np.diff(velocity,axis=0))*500
                accel = max(accel,acceleration.max())
                motor_accel = max(motor_accel,acceleration[:,:8].max())
            tips = np.array([kin.forward(trial,row) for row in q])
            speed = max(speed,np.linalg.norm(np.diff(tips,axis=0),axis=1).max()*500)
            np.testing.assert_allclose(tips[PICK:LATCH+1], table[PICK:LATCH+1,8:11]+kin.offset(arm),
                                       atol=2e-6, rtol=0)
            seen = {}
            moving = position(objects,trial,table[0])
            pairs = [(i,j) for i,j in combinations(objects,2) if (i in moving or j in moving)
                     and frozenset((i,j)) not in ADJACENT]
            assert len(pairs) == 259
            for tick in sorted(set(range(0,DURATION+1,stride)) | {t for t,_,_ in kin.schedule(trial)}):
                frames = position(objects,trial,table[tick])
                np.testing.assert_allclose(frames['Gripper'][1], kin.GRASP, atol=2e-6, rtol=0)
                for i,j in pairs:
                    if (i,j) in seen:
                        continue
                    pair = {i,j}
                    if pair == {'DetachHead','guides'} and tick >= OVER:
                        continue  # Sliding faces checked by OCP in heavy_dock_cad.
                    if pair == {'DetachHead','Workbench'} and tick <= PICK:
                        continue  # Resting on the existing tabletop.
                    if hit(objects[i], objects[j]):
                        seen[i,j] = tick
                        failures.setdefault((i,j),tick)
            print('red' if sign==1 else 'blue', 'xy perturbation', shift,
                  'pairs', len(pairs), 'collisions', seen, flush=True)
    print(f'Motor acceleration {motor_accel:.8f} rad/s²')
    print(f'500 Hz peaks {rate:.8f} rad/s {accel:.8f} rad/s² {speed:.8f} m/s')
    if rate>3 or accel>90 or speed>arm['workspace']['tcp_speed_m_s']:
        raise ValueError('Motion limit exceeded')
    if not cone_ok:
        failures['reach'] = 'no clear sampled wrist orientation'
    if failures:
        raise ValueError(f'Minimum separation 0 mm, unintended STEP intersections {failures}')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('step', type=Path)
    sweep(*extract(parser.parse_args().step))
