"""Convert the pinned SolidWorks export with the tools.build_sentry environment.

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

from arena.heavy_arm import JOINTS, transfer, workspace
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


def arm_geometry():
    arm = dict(shoulder_m=[-.190, -.210, .20214], lengths_m=[.190, .410],
               tool_drop_m=.096, grip_offset_m=[.105, -.207, .165],
               stow_m=[0, .170, .190], dock_m=[0, 0, .128], lift_z_m=.282,
               park_grip_m=[.082, -.319, .158], finger_travel_m=.013)
    a, b = arm["lengths_m"]
    arm["joints"] = [
        dict(name=name, node=node, pivot_m=pivot, axis=axis, range_rad=limits)
        for name, node, pivot, axis, limits in zip(
            JOINTS, ["ArmBase", "ArmLower", "ArmUpper", "ArmWrist", "Gripper"],
            [arm["shoulder_m"], ZERO, X*a, X*b, ZERO], [Z, -Y, -Y, -Y, Z],
            [(-1, 1), (.1, 2.8), (-2.7, -.1), (-1.8, 1.8), (-1, 1)])
    ]
    q = transfer(arm, 0)[0]
    arm["standby_rad"] = q
    arm["workspace"] = workspace(arm)
    return arm


# Product numbers are in AP214 file order, not entity numbers. All 1083 RGB
# records are the same pale alloy. Preserve that finish on machined surfaces.
ALLOY, CARBON, RUBBER, GOLD, TEAL, SLATE = "cad1ee", "2c394c", "222935", "f7a52b", "14988f", "546a83"
PLATES = {51, 97, 143, 196, 245, 295, 79, 225, 15, 178, 307, 215, 110, 302,
          138, 309, 180, 70, 276, 118, 55, 219, 326, 254, 144, 229, 152, 240, 209}
STEEL = {3, 285, 193, 150, 227, 104, 165, 252, 156, 28, 256, 258, 75, 179}
# Purchased units are counted once per occurrence, including surface-only cases.
LUMPS = {243: .365, 234: .73, 316: .82, 160: .44, 39: .28, 206: .21, 0: .18,
         257: .27, 247: .27, 335: .103, 202: .19, 47: .095, 331: .038,
         5: .17, 102: .18, 32: .054, 129: .054, 261: .39, 80: .19, 189: .09}
DENSITIES = {"steel": 7850, "carbon": 1550, "aluminum": 2700, "polymer": 1120,
             "composite": 1350}


def material(k, path):
    if k in STEEL:
        return "steel"
    if k in PLATES:
        return "carbon"
    if k in {10, 103, 149, 24, 174, 27, 199}:
        return "polymer"
    return "composite" if 272 in path else "aluminum"


def finish(k, path):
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
        return ("Wheel" if k in {261, 64, 208, 179, 80} else "Carrier") + str(corner(center))
    if root in {272, 42, 24, 149, 102}:
        return "DetachHead"
    if root in {226, 87, 264, 33, 316, 151, 288, 227, 158, 94, 336}:
        return "ArmBase"
    if root in {307, 160, 215, 269, 77, 266, 293, 139, 259, 104, 78, 54}:
        return "ArmLower"
    if root in {11, 131, 315, 195, 282, 50}:
        return "ArmUpper"
    if root == 253:
        return "ArmWrist"
    if root == 58:
        if k in (7, 27, 85):
            return "JawA" if center[0] > .166 else "JawB"
        return "Gripper"
    return "Frame"


def placement(group, root, arm, wheel):
    """Map exported positions into each rigid link's joint frame."""
    base = np.array([-.190, -.137, .10014])
    if group == "Frame":
        return np.eye(3), ZERO
    if group == "DetachHead":
        return np.eye(3), -.05813981443*Z
    if group.startswith(("Wheel", "Carrier")):
        return np.eye(3), -wheel["cad_hub_m"]
    if group in ("ArmBase", "ArmLower"):
        R = rz(.056834)
        if group == "ArmLower":
            R = pitch(.247) @ R
        return R, -R @ base
    if group == "ArmUpper":
        # Straighten the folded J4 traverse at its bearing, preserving both
        # paired plates and the two in-line motors as one compound forearm.
        if root in (195, 282, 50):
            R = pitch(.014) @ rz(-pi/2-.0568)
            return R, .185*X - R @ [.180, -.135, .075]
        R = pitch(-.118) @ rz(.056834)
        return R, -R @ [-.005, -.1265, .05368]
    R = np.diag([1, -1, -1]) @ rz(-.374 if root == 58 else -.0568)
    return R, -R @ [.1665, .0896, .073]


def poses(arm):
    """GLB rest transforms (xyzw), independent of parent order in the reader."""
    p = np.array(arm['shoulder_m'])
    yaw, lower, elbow, _, _ = arm['standby_rad']
    out = dict(HeadDock=(ZERO, 0, 0), DetachHead=(np.array(arm['stow_m']), 0, 0))
    for group, y, a, length in [('ArmBase', yaw, 0, 0), ('ArmLower', yaw, lower, .19),
                                ('ArmUpper', yaw, lower+elbow, .41), ('ArmWrist', yaw, 0, 0),
                                ('Gripper', 0, 0, 0), ('JawA', 0, 0, 0), ('JawB', 0, 0, 0)]:
        out[group] = (p, y, a)
        p = p + length * (rz(y) @ pitch(a) @ X)
    return out


def hardware(scene, records):
    """Keyed docking rings, bridge posts, cradle and outboard pickup lug."""
    def prism(group, center, radius, height, color, sides=32, scale=1.):
        a = np.arange(sides) * (2*pi/sides) + pi/sides
        xy = radius*np.array([np.cos(a), scale*np.sin(a)]).T
        v = np.array([(*point, z) for z in (-height/2, height/2) for point in xy]) + center
        f = []
        for i in range(sides):
            j = (i+1) % sides
            f.extend([(i, j, i+sides), (i+sides, j, j+sides)])
        for i in range(1, sides-1):
            f.extend([(0, i+1, i), (sides, sides+i, sides+i+1)])
        scene[group].append((v, np.array(f), color))
        mass = radius**2 * scale * sides/2 * sin(2*pi/sides) * height * 620
        records[group].append((mass, np.array(center), box_inertia(mass, extent(v))))

    # Bridge from the exported J0 seat, above the rear shock and wheel sweep.
    prism("HeadDock", [-.190, -.137, .062], .028, .088, SLATE, 12)
    prism("HeadDock", [-.190, -.137, .032], .033, .008, GOLD)
    prism("HeadDock", [-.190, -.1735, .113], .045, .014, CARBON, 4, 2.)
    prism("HeadDock", [-.190, -.210, .118], .033, .004, GOLD)
    for y, z, start in [(0, .128, .058), (.17, .190, .059)]:
        for dx in (-.049, .049):
            for dy in (-.032, .032):
                prism("HeadDock", [dx, y+dy, (start+z-.026)/2], .010, z-start-.026, ALLOY, 8)
        for r, dz, h, c in [(.079, -.021, .010, SLATE), (.074, -.012, .008, GOLD),
                            (.078, -.004, .008, CARBON)]:
            prism("HeadDock", [0, y, z+dz], r, h, c)
        for i in range(8):
            a = i*pi/4
            prism("HeadDock", [.073*cos(a), y+.073*sin(a), z-.004], .0035, .007, TEAL, 6)
    prism("DetachHead", [.061, -.136, .094], .078, .018, SLATE, 4, 1.65)
    prism("DetachHead", [.104, -.206, .127], .014, .060, ALLOY)
    prism("DetachHead", [.105, -.207, .165], .023, .026, GOLD, 12)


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
        "collar": (-75, 75, -75, 75, 21, 128),
    }
    head = {
        "headBase": (-80, 82, -74, 75, 0, 151),
        "headBody": (-309, 258, -126, 93, 151, 324),
        "headBack": (-315, -140, -119, 88, 324, 359),
        "headTop": (-338, -72, -54, 40, 359, 568),
        "pickup": (6, 128, -229, -45, 85, 178),
    }
    for group, sections in (("Frame", frame), ("DetachHead", head)):
        for name, bounds in sections.items():
            lo, hi = np.array(bounds).reshape(3, 2).T
            yield dict(group=group, name=name, pos=(lo+hi)/2000, size=(hi-lo)/2000)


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
    z = np.mean([w["cad_hub_m"][2] for w in wheels])
    for w in wheels:
        dz = z-w["cad_hub_m"][2]
        w.update(level_delta_m=dz, hub_m=w["cad_hub_m"]+dz*Z)
    floor = z-wheels[0]["radius_m"]
    buckets, scene, records, regions = (defaultdict(list) for _ in range(4))
    raw, accounting, source, inventory = [], [], [], {}
    geometry = {}
    counts = Counter(o.pid for o in occurrences)
    for k, name in catalog.items():
        inventory[k] = dict(name=name, count=counts[k], assembly=k not in parts)
        if k in parts:
            inventory[k].update(volume_m3=parts[k].vol, triangles=len(parts[k].f))
        else:
            inventory[k]['children'] = sorted({o.pid for o in occurrences if len(o.path)>1 and o.path[-2]==k})
    for o in occurrences:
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
            cap = {261: 4600, 335: 1150, 331: 470, 47: 1400, 7: 360, 27: 220,
                   235: 980, 9: 790, 80: 920}.get(k, cap)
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
    hardware(scene, records)
    transforms = poses(arm)
    groups, rest, nodes = {}, [], {}
    for group, items in records.items():
        groups[group] = combine(items, ZERO)
        if group in transforms:
            pos, yaw, angle = transforms[group]
            s, c, t, d = sin(yaw/2), cos(yaw/2), sin(angle/2), cos(angle/2)
            nodes[group] = dict(translation=pos.tolist(), rotation=[s*t, -c*t, s*d, c*d])
            R = rz(yaw) @ pitch(angle)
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
                  added_kg=total['mass_kg']-combine(source, ZERO)['mass_kg'])
    dest.mkdir(parents=True, exist_ok=True)
    (dest/"heavy.glb").write_bytes(data)
    for key, obj in (("model", spec), ("budget", ledger)):
        (dest/f"heavy-{key}.json").write_text(json.dumps(clean(obj), ensure_ascii=False, indent=2,
                                                         allow_nan=False)+"\n", encoding="utf8")
    print(stats, total)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("step", type=Path)
    parser.add_argument("--dest", type=Path, default=ROOT/"local-models")
    args = parser.parse_args()
    build(*extract(args.step), args.dest)
