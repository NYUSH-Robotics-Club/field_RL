"""Convert the pinned SolidWorks export with the tools.build_sentry environment plus scipy for the collision hulls.

    python -m tools.build_heavy /path/to/heavy.STEP
All intermediate B-reps are temporary. See docs/HEAVY_REPORT.md for assumptions.
"""
import argparse
import json
import re
from collections import Counter, defaultdict
from contextlib import chdir
from math import cos, sin, pi
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from arena import heavy_arm as kin
from arena.heavy_arm import JOINTS, SERVICE, STAGE_XY, transfer, workspace
from tools.build_cross import ROOT, combine, shift
from tools.build_sentry import (ZERO, box_inertia, clean, corner, extent, glb,
                                read_part, simplify, split_step)

HASH = "f113d804a85603ed840d5b8810a852b2f3777479722aaac246d575d9d414951b"
FLU = np.array([[0, 1, 0], [-1, 0, 0], [0, 0, 1]])
X, Y, Z = np.eye(3)


def extract(step):
    raw = step.read_bytes()
    catalog = {}
    with TemporaryDirectory(prefix="heavy-") as tmp, chdir(tmp):
        occurrences, names = split_step(raw, digest=HASH, root=290, entities=2740374,
                                        topology=(338, 285, 680), catalog=catalog)
        colors = Counter(re.findall(rb"COLOUR_RGB \( '',([^)]*)", raw))
        if len(colors) != 1 or sum(colors.values()) != 1083:
            raise ValueError("Expected one uniform CAD finish")
        del raw
        parts = {i: read_part(i, name, analytic=False) for i, name in names.items()}
    return occurrences, catalog, parts


def rz(a):
    return np.array([[cos(a), -sin(a), 0], [sin(a), cos(a), 0], [0, 0, 1]])


def pitch(a):
    return np.array([[cos(a), 0, -sin(a)], [0, 1, 0], [sin(a), 0, cos(a)]])


# p44 upper face against p287. The J1 shaft intersects the p87 yaw axis.
DOCK_Z = .05813981443
SHOULDER = np.array([-.190, -.137, DOCK_Z+.042])


YAW = .0641702082
ELEVATION = .1470942236
PIVOT = np.array([-.025, 0., DOCK_Z+.180])
DOCK = np.array([0., -.001, DOCK_Z+.160])
# p27 inner cylindrical axes define the pad frame. p89 horn centres
# are measured in this frame. All dimensions from the pinned AP214 file.
CLAW_R = np.array([[.364217943063, -.930158724843, .046368486589],
                   [-.931312915285, -.363832357319, .016800880698],
                   [.001242870015, -.049302752632, -.998783106514]])
CLAW_P = np.array([.166291910835, .093839102547, .167701115723])


def arm_geometry():
    arm = dict(shoulder_m=SHOULDER.tolist(), lengths_m=[.190, .18575+.225],
               tool_drop_m=-kin.TCP[2], tcp_m=kin.TCP, tool_reach_m=0.,
               service_yaw_rad=SERVICE, grip_offset_m=[.014, 0., .127], dock_m=DOCK.tolist(),
               stow_m=[*STAGE_XY, .27033651513], lift_z_m=kin.LIFT,
               park_grip_m=kin.PARK, finger_angle_rad=.4198018,
               jaw_pivots_m={k: [-.0004, sign*.037175, .048288283-.094788283]
                             for k, sign in [('JawA', -1), ('JawB', 1)]},
               turntable=dict(name='arm_base_yaw', node='ArmBase', pivot_m=SHOULDER-.086*Z,
                              axis=Z, range_rad=kin.LIMITS[-1], motor_path=[39]),
               four_bar=dict(ground_m=kin.GROUND, crank_m=kin.CRANK, link_m=kin.LINK,
                             pin_m=[kin.PIN.real, kin.PIN.imag]),
               limit_source='simulation planning limits, no encoder stops in AP214',
               exported_rad=kin.EXPORTED)
    arm["joints"] = [
        dict(name=name, node=node, pivot_m=pivot, axis=axis, range_rad=limits,
             parent=parent, motor_path=path)
        for name, node, pivot, axis, limits, parent, path in zip(
            JOINTS, kin.NODES, kin.PIVOTS, kin.AXES, kin.LIMITS,
            ('ArmBase', *kin.NODES[:5], 'ArmWrist'),
            ([316], [160], [131,247], [315,257], [195,0], [282,0], [253,0]))
    ]
    q = transfer(arm, 0)[0]
    arm["standby_rad"] = q[:7]
    arm["turntable"]["standby_rad"] = q[7]
    rocker, coupler = kin.linkage(q[5])
    arm["four_bar"].update(standby_rocker_rad=rocker, standby_coupler_rad=coupler)
    arm["workspace"] = workspace(arm)
    return arm


# Product numbers are in AP214 file order, not entity numbers. All 1083 RGB
# records are the same pale alloy. Preserve that finish on machined surfaces.
ALLOY, CARBON, RUBBER, GOLD, TEAL, SLATE = "cad1ee", "2c394c", "222935", "f7a52b", "14988f", "546a83"
PLATES = {51, 97, 143, 196, 245, 295, 79, 225, 15, 178, 307, 215, 110, 302,
          138, 309, 180, 70, 276, 118, 55, 219, 326, 254, 144, 229, 152, 240, 209, 244}
STEEL = {3, 285, 193, 150, 227, 104, 165, 252, 156, 28, 256, 258, 75, 179}
# Purchased units are counted once per occurrence, including surface-only cases.
LUMPS = {243: .365, 234: .73, 316: .82, 160: .44, 39: .28, 206: .21, 0: .18,
         257: .27, 247: .27, 335: .103, 202: .19, 47: .095, 331: .038,
         5: .17, 102: .18, 32: .054, 129: .054, 261: .39, 189: .09,
         134: .160, 222: .160}
DENSITIES = {"steel": 7850, "carbon": 1550, "aluminum": 2700, "polymer": 1120,
             "composite": 1350}


def material(k, path):
    if k in STEEL:
        return "steel"
    if k in PLATES:
        return "carbon"
    if k in {22, 126, 91, 162}:
        return "aluminum"
    if k in {84, 67, 10, 103, 149, 24, 174, 27, 199}:
        return "polymer"
    return "composite" if 272 in path else "aluminum"


def finish(k, path):
    if path[1] == 272:
        if path[2] == 65 or k in (25, 22, 126):
            return RUBBER if k in (84, 25, 189) else CARBON
        if path[2] in (72, 211, 280, 333):
            return ALLOY
    if k in (261, 27, 335, 84, 102):
        return RUBBER
    if k in (307, 215):
        return TEAL
    if k in PLATES or k in (25, 320, 187, 311, 147):
        return CARBON
    if k in (208, 56, 42, 259, 232, 293, 330, 20, 68, 92, 145, 331):
        return GOLD
    if k in (11, 77, 149, 24, 306, 269, 85, 7, 47):
        return TEAL
    if k in LUMPS or 243 in path or k in (155, 174, 103, 10):
        return SLATE
    return ALLOY


def partition(path, center):
    root, k = path[1], path[-1]
    if root in {48, 283} and path[2] in {14, 21, 124}:
        return ("Wheel" if k in {261, 64, 208, 179} else "Carrier") + str(corner(center))
    if root == 42 or (root == 272 and (path[2] == 65 or k in (22, 25, 126))):
        return "DetachHead"
    if root == 272 and path[2] in (72, 211, 280, 333, 201, 236):
        return "PitchCradle"
    if root in (272, 24, 149, 102):
        return "YawCradle"
    if root in {226, 87, 264, 33, 316, 151, 288, 227, 158, 94, 336}:
        return "ArmBase"
    if root in (11, 293, 139, 54, 131) or root == 259 and center[0] > -.03:
        return "ArmUpper"
    if root in {307, 160, 215, 269, 77, 266, 259, 104, 78}:
        return "ArmLower"
    if root == 315:
        return "Forearm" if k == 232 else "UpperRoll"
    if root == 195:
        return "ForearmRoll" if k == 100 else "Forearm"
    if root == 282:
        return "WristCrank" if k in (23, 228) else "ForearmRoll"
    if root == 50:
        return "WristCoupler"
    if root == 253:
        return "Gripper" if k in (20, 306) else "ArmWrist"
    if root == 58:
        side = (CLAW_R @ (center-CLAW_P))[1]
        if k in (7, 27, 85, 89, 263) or (k == 231 and abs(side) > .03):
            return "JawA" if side < 0 else "JawB"
        return "Gripper"
    return "Frame"


def placement(group, root, arm, wheel):
    """Map exported positions into each rigid link's joint frame."""
    if group == "Frame":
        return np.eye(3), ZERO
    if group == "YawCradle":
        return rz(-YAW), -DOCK_Z*Z
    if group in ("DetachHead", "PitchCradle"):
        R = pitch(-ELEVATION)
        return R @ rz(-YAW), PIVOT-R@PIVOT-(DOCK if group == "DetachHead" else PIVOT)
    if group.startswith(("Wheel", "Carrier")):
        return np.eye(3), -wheel["cad_hub_m"]
    if root == 58:
        pivot = arm['jaw_pivots_m'].get(group, ZERO)
        return CLAW_R, -CLAW_R@CLAW_P + kin.TCP + .0105*Z - pivot
    pos, R = kin.frames(kin.EXPORTED)[group]
    return R.T, -R.T@pos


def poses(arm):
    out = kin.frames((*arm['standby_rad'], arm['turntable']['standby_rad']))
    pos, R = out['Gripper']
    for jaw, pivot in arm['jaw_pivots_m'].items():
        out[jaw] = pos+R@pivot, R
    return dict(out, DetachHead=(DOCK, np.eye(3)), PitchCradle=(PIVOT, np.eye(3)),
                YawCradle=(DOCK_Z*Z, np.eye(3)))


def quaternion(R):
    # Largest diagonal of the quaternion outer product avoids the half-turn pole.
    a,b,c = R
    A = np.array([[1+a[0]-b[1]-c[2], a[1]+b[0], a[2]+c[0], c[1]-b[2]],
                  [0,1-a[0]+b[1]-c[2],b[2]+c[1],a[2]-c[0]],
                  [0,0,1-a[0]-b[1]+c[2], b[0]-a[1]], [0,0,0,1+R.trace()]])
    q = (A+np.triu(A,1).T)[A.diagonal().argmax()]
    return (q/np.linalg.norm(q)).tolist()


def contact_boxes():
    """Fitted extents in mm, local to the frame and payload.

    A single bounding box closes the gaps above the wheel beams, between
    the side panels and under the projecting head. Keep those areas open
    for both external contact and the shared room's range sensors.
    """
    frame = {
        "base": (-251, 260, -250, 250, -25, 21),
        "leftCase": (-250, 255, 90, 182, 21, 121),
        "rightCase": (-230, 255, -182, -59, 21, 88),
        "battery": (-215, -123, -33, 162, 18, 69),
        "light": (-147, 138, 167, 254, 67, 176),
        "deck": (-105, 105, 60, 210, 21, 121),
        "yawBearing": (-60, 60, -60, 60, 21, 58),
    }
    head = {
        "headBase": (-68, 65, -50, 50, 0, 92),
        "muzzle": (65, 268, -37, 37, 26, 99),
        "headHandle": (-55, 55, -5, 5, 122, 132),
        "headWheel": (80, 140, -79, -37, 47, 101),
    }
    yaw = {"case": (-80, 60, -70, 70, 0, 145)}
    pitch_boxes = {"magazine": (-258, -90, -101, 99, 12, 196),
                   "mast": (-245, 22, -45, 53, 269, 376),
                   "truss": (-89, -32, -27, 27, 105, 270)}
    for group, sections in (("Frame", frame), ("DetachHead", head),
                            ("YawCradle", yaw), ("PitchCradle", pitch_boxes)):
        for name, bounds in sections.items():
            lo, hi = np.array(bounds).reshape(3, 2).T
            yield dict(group=group, name=name, pos=(lo+hi)/2000, size=(hi-lo)/2000)


def audit_arm(occurrences, arm):
    """Compare each joint line to the raw AP214 shaft, in exported FLU."""
    frames = kin.frames(kin.EXPORTED)
    for joint, sign in zip(arm['joints'], (1, -1, 1, -1, -1, 1, 1), strict=True):
        path = tuple(joint['motor_path'])
        motor, = (o for o in occurrences if o.path[1:] == path)
        pivot, rotation = frames[joint['node']]
        axis = rotation @ joint['axis']
        # The belt on the 8009 takes the parallel drive to the p293 spindle.
        output = motor
        if path == (160,):
            output, = (o for o in occurrences if o.pid == 293)
            np.testing.assert_allclose(axis, -output.R[:, 2], atol=1e-7)
        np.testing.assert_allclose(axis, sign*motor.R[:, 1], atol=1e-7)
        np.testing.assert_allclose(np.cross(output.p-pivot, axis), 0., atol=1e-7)
        joint.update(exported_pivot_m=pivot, exported_axis=axis, motor_origin_m=motor.p)


def build(occurrences, catalog, parts, dest):
    origin = FLU @ next(o.p for o in occurrences if o.pid == 205)
    origin[2] = 0
    arm = arm_geometry()
    wheels, plates = [None]*4, [None]*4
    for o in occurrences:
        o.p, o.R = FLU @ o.p-origin, FLU @ o.R
        if o.pid == 261:
            hub = o.p + o.R @ parts[261].bounds.mean(0)
            i = corner(hub)
            axis = o.R[:, 2] * np.sign(o.R[1, 2])
            radius = round(float(np.linalg.norm(parts[261].v[:, :2], axis=1).max()), 5)
            wheels[i] = dict(index=i, corner=["FR", "FL", "RL", "RR"][i], type="mecanum",
                             cad_hub_m=hub, spin_axis=axis, radius_m=radius, width_m=.041,
                             roller_angle_deg=[-45, 45, -45, 45][i],
                             roll_direction=np.cross(axis, Z))
        if o.pid == 335:
            b = parts[335].bounds
            n = o.R[:, 1]
            i = int(np.argmax([n[0], -n[1], -n[0], n[1]]))
            plates[i] = dict(name=["front", "right", "rear", "left"][i], box_name=f"panel{i}",
                             center=o.p+o.R@b.mean(0), normal=n, up=-o.R[:, 2], size=b[1]-b[0])
    audit_arm(occurrences, arm)
    z = np.mean([w["cad_hub_m"][2] for w in wheels])
    for w in wheels:
        dz = z-w["cad_hub_m"][2]
        w.update(level_delta_m=dz, hub_m=w["cad_hub_m"]+dz*Z)
    floor = z-wheels[0]["radius_m"]
    buckets, scene, records, regions = (defaultdict(list) for _ in range(4))
    raw, accounting, source, inventory = [], [], [], {}
    geometry = {}
    collision = defaultdict(list)
    guards = defaultdict(list)
    links = poses(arm).keys() - {'PitchCradle', 'YawCradle'}
    counts = Counter(o.pid for o in occurrences)
    for k, name in catalog.items():
        inventory[k] = dict(name=name, count=counts[k], assembly=k not in parts)
        if k in parts:
            inventory[k].update(volume_m3=parts[k].vol, triangles=len(parts[k].f))
        else:
            inventory[k]['children'] = sorted({o.pid for o in occurrences if len(o.path)>1 and o.path[-2]==k})
    # The sole outboard track sprocket has an air gap to the rear-left
    # hub. Retain the original STEP inventory, but exclude this occurrence
    # before generating any mesh, collision bounds or mass properties.
    excluded = []
    for o in occurrences:
        if o.path == (290, 48, 21, 80):
            excluded.append(dict(part=o.pid, path=list(o.path), kg=.190, reason="floating rear-left sprocket"))
            continue
        k, root = o.pid, o.path[1] if len(o.path)>1 else None
        if k not in parts:
            continue
        part = parts[k]
        xyz = part.v @ o.R.T + o.p
        bounds = extent(xyz)
        raw.append(bounds)
        group = partition(o.path, bounds.mean(0))
        wheel = wheels[int(group[-1])] if group[-1].isdigit() else None
        R, p = placement(group, root, arm, wheel)
        if group == 'DetachHead' and k in (22, 126):
            # Centre the two 100 mm CNC blocks in the 100 mm p280/p333
            # channel. Their exported positions penetrate p280 by 0.151 mm.
            p = p + .000150632*Y
        if group in links:
            collision[group].append(xyz @ R.T + p)
        else:
            # Preserve the open magazine and split the chassis around the
            # turntable. A single hull would fill both of those cavities.
            region = group
            if group == 'PitchCradle':
                region += '_' + str(o.path[2])
                if k == 5:
                    region += '_camera'
            elif group == 'YawCradle':
                if root == 272 and k != 287:
                    region += '_left' if (bounds.mean(0) @ R[1]) > 0 else '_right'
                else:
                    region += '_base'
            elif group == 'Frame':
                x, y, _ = bounds.mean(0)
                region += ('_deck' if bounds[1,2] <= .026 else
                           '_left' if y > .06 else '_right' if y < -.20 else
                           '_front' if x > .09 else '_centre')
            guards[region].append(xyz @ R.T + p)
        unit = next((j for j in o.path if j in LUMPS), k)
        key = o.usage[:o.path.index(unit)]
        buckets[group, unit, key].append((part.vol, o.R@part.center+o.p,
                                          o.R@part.tensor@o.R.T, bounds, R, p, o.path))
        if group.startswith("Carrier"):
            regions[group].append(bounds@R.T+p)
        elif group == "Frame" and root in (202, 71):
            regions["belly"].append(bounds)
        elif group == "Frame" and root in (48, 283):
            regions[f"rail{int(o.p[1]>0)}"].append(bounds)
        if k not in geometry:
            span = np.linalg.norm(np.ptp(part.bounds, axis=0))
            cap = int(min(1600, 6200*span))
            if unit in (243, 316, 39, 206, 234, 47, 5):
                cap = min(cap, 410)
            if span < .016:
                cap = 0
            cap = {261: 4600, 335: 1150, 331: 470, 47: 1400, 7: 680, 27: 1600, 42: 2000, 25: 4500, 22: 1500, 126: 1200,
                   235: 980, 9: 790}.get(k, cap)
            geometry[k] = simplify(part.v, part.f, int(cap * .61)) if cap else None
        if geometry[k] is not None:
            v, f = geometry[k]
            if len(f):
                scene[group].append(((v @ o.R.T + o.p) @ R.T + p, f, finish(k, o.path)))

    for (group, unit, key), items in buckets.items():
        vol = sum(i[0] for i in items)
        _, _, _, _, R, p, path = items[0]
        kind = "unit" if unit in LUMPS else material(unit, path)
        mass = LUMPS[unit] if kind == "unit" else vol*DENSITIES[kind]
        if not mass:
            continue
        if vol > 0 and unit not in (316, 160, 234, 47, 5):
            c = sum(v*x for v, x, *_ in items)/vol
            tensor = sum(I+v*shift(x-c) for v, x, I, *_ in items)*(mass/vol)
        else:
            box = extent(np.vstack([item[3] for item in items]))
            c, tensor = box.mean(0), box_inertia(mass, box)
        source.append((mass, c, tensor))
        records[group].append((mass, R@c+p, R@tensor@R.T))
        accounting.append(dict(part=unit, usage=key, group=group, kg=mass, kind=kind))

    transforms = poses(arm)
    groups, rest, nodes = {}, [], {}
    for group, items in records.items():
        groups[group] = combine(items, ZERO)
        if group in transforms:
            pos, R = transforms[group]
            nodes[group] = dict(translation=pos.tolist(), rotation=quaternion(R))
        else:
            R = np.eye(3)
            pos = ZERO if group == 'Frame' else wheels[int(group[-1])]['hub_m']
        if group.startswith("Wheel"):
            groups[group]["spin_inertia"] = sum((I+m*shift(x))[1, 1] for m, x, I in items)
        rest.extend((m, pos+R@x, R@I@R.T) for m, x, I in items)
    total = combine(rest, ZERO)
    boxes = []
    for name, points in regions.items():
        b = extent(np.vstack(points))
        boxes.append(dict(name=name, group=name if name in groups else "Frame",
                          pos=b.mean(0), size=(b[1]-b[0])/2+.0005))
    boxes.extend(contact_boxes())
    clearance = min(b["pos"][2]-b["size"][2] for b in boxes if b["group"]=="Frame")-floor
    chassis = dict(total, name="重装", hubs=[w["hub_m"] for w in wheels], motor_count=4,
                   ground_z_m=floor, nominal_origin_height_m=-floor, ground_clearance_m=clearance,
                   radii_m=[w["radius_m"] for w in wheels], widths_m=[w["width_m"] for w in wheels])
    data, stats = glb(scene, wheels, poses=nodes, generator="Heavy CAD", limit=175000)
    spec = dict(hash=HASH, units="m, kg, s", chassis=chassis, groups=groups, boxes=boxes,
                wheels=wheels, armor=dict(plates=plates), arm=arm,
                suspension=dict(stiffness=5600, damping=175, travel=[-.018, .022], axis=Z),
                basis=dict(step_to_vehicle="(-z,-x,y)*0.001 - origin_m", origin_m=origin,
                           inertia="about COM, local axes xx yy zz xy xz yz"))
    ledger = dict(hash=HASH, glb=stats, total=total, source=combine(source, ZERO),
                  source_bounds_m=extent(np.vstack(raw)), catalog=inventory, instances=accounting,
                  density_kg_m3=DENSITIES, occurrences=len(occurrences), leaves=len(raw),
                  source_triangles=sum(counts[k]*len(part.f) for k, part in parts.items()),
                  excluded=excluded, added_kg=0.0)
    assert len(excluded) == 1
    assert abs(total['mass_kg']-ledger['source']['mass_kg']) < 1e-10
    head = np.vstack([v for v, _, _ in scene['DetachHead']]).astype('<f4') + arm['dock_m']
    geometry = dict(frame='vehicle_FLU', units='m', asset='heavy.glb', node='DetachHead',
                    mounted=dict(translation_m=arm['dock_m'], quaternion_xyzw=[0, 0, 0, 1],
                                 grip_m=np.add(arm['dock_m'], arm['grip_offset_m']),
                                 bounds_m=extent(head)),
                    pivot_candidates=dict(
                        yaw=dict(node='YawCradle', pivot_m=DOCK_Z*Z, axis=Z, basis='p44 / p287'),
                        pitch=dict(node='PitchCradle', pivot_m=PIVOT,
                                   axis=-Y, basis='p19 / p173 shaft in yaw-neutral FLU')))
    dest.mkdir(parents=True, exist_ok=True)
    # Include both source and rendered vertices. Decimation can move an
    # extremum slightly. The hulls are collision-only, never mass or visuals.
    from scipy.spatial import ConvexHull
    hulls = {}
    for name, raw_vertices in collision.items():
        points = np.vstack(raw_vertices + [v.astype('<f4') for v, _, _ in scene[name]])
        hulls[name] = points[ConvexHull(points).vertices]
    for region, vertices in guards.items():
        points = np.vstack(vertices)
        hulls['guard_'+region] = points[ConvexHull(points).vertices]
    np.savez(dest/"heavy-hulls.npz", **hulls)
    (dest/"heavy.glb").write_bytes(data)
    for key, obj in (("model", spec), ("budget", ledger), ("head-geometry", geometry)):
        (dest/f"heavy-{key}.json").write_text(json.dumps(clean(obj), ensure_ascii=False, indent=2,
                                                         allow_nan=False)+"\n", encoding="utf8")
    print(stats, total)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("step", type=Path)
    parser.add_argument("--dest", type=Path, default=ROOT/"local-models")
    args = parser.parse_args()
    build(*extract(args.step), args.dest)
