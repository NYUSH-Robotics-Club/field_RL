"""Convert the pinned SolidWorks export with the tools.build_sentry environment.

    python -m tools.build_heavy /path/to/heavy.STEP
All intermediate B-reps are temporary. See docs/HEAVY_REPORT.md for assumptions.
"""
import argparse
import json
import re
from collections import Counter, defaultdict
from contextlib import chdir
from math import cos, sin
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from arena import heavy_arm as kin
from arena.heavy_arm import JOINTS, SERVICE, STAGE_XY, workspace
from tools.build_cross import ROOT, combine, shift
from tools.build_sentry import (ZERO, box_inertia, clean, corner, extent, glb,
                                read_part, simplify, split_step)

HASH = "15bcecadf4f1da72b109514947a921fb3796ec3a5051980f4261f3d525336487"
FLU = np.array([[0, 1, 0], [-1, 0, 0], [0, 0, 1]])
X, Y, Z = np.eye(3)


def extract(step):
    raw = step.read_bytes()
    catalog = {}
    with TemporaryDirectory(prefix="heavy-") as tmp, chdir(tmp):
        occurrences, names = split_step(raw, digest=HASH, root=174, entities=2734534,
                                        topology=(335, 284, 681), catalog=catalog)
        colors = Counter(re.findall(rb"COLOUR_RGB \( '',([^)]*)", raw))
        if len(colors) != 1 or sum(colors.values()) != 1078:
            raise ValueError("Expected one uniform CAD finish")
        del raw
        parts = {i: read_part(i, name, analytic=False) for i, name in names.items()}
    return occurrences, catalog, parts


def rz(a):
    return np.array([[cos(a), -sin(a), 0], [sin(a), cos(a), 0], [0, 0, 1]])


def pitch(a):
    return np.array([[cos(a), 0, -sin(a)], [0, 1, 0], [sin(a), 0, cos(a)]])


# p103 upper face against p212. p95 bore defines neutral turret angles.
DOCK_Z = .05813981443
YAW = .0644198693925683
ELEVATION = .14709422391
PIVOT = np.array([-.025, 0., DOCK_Z+.180])
DOCK = np.array([0., -.001, DOCK_Z+.160])
CLAW_R = np.array([[-.820432902666465, -.041180931551154, .570257821602526],
                   [.033131567300424, .992302263905371, .119325254227646],
                   [-.570782052512605, .116791900082419, -.812753037893207]])
CLAW_P = np.array([.342766092098053, -.157252421139968, .246408290248213])
ALIGN = .000150633
# p228 连接处底垫 travels with p286. Assuming turret composite (1350 kg/m³)
# gives 214.77 g. Polymer (1120) gives 178.18 g and Al (2700) 429.54 g.
ASSUMPTIONS = dict(p228=dict(group='DetachHead', material='composite', density_kg_m3=1350,
                            sensitivity_g=dict(polymer_1120=178.18, composite_1350=214.77,
                                               aluminum_2700=429.54),
                            reason='Fixed pad obstructs p286 extraction'),
                   cnc_y_correction_mm=dict(p166=.150633, p69=.150633),
                   travel='Planning limits only. STEP supplies no encoder stops.',
                   servo='54 g per assembled servo including both horns, split by solid volume')


def arm_geometry():
    arm = dict(shoulder_m=kin.SHOULDER.tolist(), tcp_m=kin.TCP.tolist(), service_yaw_rad=SERVICE,
               grasp_pitch_rad=kin.GRASP_PITCH,
               grip_offset_m=[.014, 0., .127], dock_m=DOCK.tolist(),
               stow_m=[*STAGE_XY, .27033651513], park_grip_m=kin.PARK, finger_angle_rad=.4198018,
               four_bar=dict(ground_m=kin.GROUND, crank_m=kin.CRANK, coupler_m=kin.LINK,
                             rocker_m=kin.ROCKER, branch=-1),
               exported_rad=kin.EXPORTED,
               jaw_pivots_m={k: [-.0004, -.004+sign*.037175, -.0585]
                             for k, sign in [('JawA', -1), ('JawB', 1)]})
    arm['joints'] = [dict(name=name, node=node, pivot_m=pivot, axis=axis, range_rad=limits,
                          min_rad=limits[0], max_rad=limits[1], max_velocity_rad_s=3.,
                          max_acceleration_rad_s2=90.)
                     for name,node,pivot,axis,limits in zip(JOINTS, kin.NODES, kin.PIVOTS,
                                                            kin.AXES, kin.LIMITS)]
    arm['standby_rad'] = kin.inverse(kin.PARK, kin.PARK_SEED)
    arm['workspace'] = workspace(arm)
    return arm


ALLOY, CARBON, RUBBER, GOLD, TEAL, SLATE = "cad1ee", "2c394c", "222935", "f7a52b", "14988f", "546a83"
PLATES = ['J2-J3电机侧板', 'J2-J3电机内侧板', 'J4A', 'J5A', 'J5B', 'J6B', 'J6D', '上底版碳纤角板-机械臂', '下底版碳纤角板', '下底版碳纤角板-机械臂',
 '侧上盖板', '侧轮组底版', '侧钣金', '侧钣金内侧板', '侧钣金外侧板', '前部底版', '右前侧钣金外侧板', '后侧钣金内侧板', '后侧钣金后侧板', '后侧钣金外侧板',
 '后右侧钣金内侧板', '后部底版', '左前上底版碳纤角板', '左前下底版碳纤角板', '左后下底版碳纤角板', '碳云台发射轮垫板', '碳云台摩擦轮固定板',
 '碳云台摩擦轮电机上固定板.step', '麦轮内板', '麦轮外板']
STEEL = ['20-32-10深沟球轴承', '40-62-12法兰轴承', '9008轴承', 'FL6700ZZ', 'FL6803ZZ', 'J1交叉滚子轴承5008', 'J2 细交叉滚子轴承6008',
 '内嵌胀紧套ZZ21—10x20x13', '内嵌轴承6809zz', '推力球轴承10-26-11', '推理滚针轴承40-60-5', '法兰轴承35-47-7', '深沟球轴承10-16-5',
 '滚针推力轴承30474', '6-10-3轴承']
LUMPS = {'25.英雄.底盘.v2.3.1RoboMaster 场地交互模块 FI02 2020 .step.v2.3': 0.19,
 '25.英雄.底盘.v2.3.1RoboMaster 灯条.v2.3': 0.095,
 '3508电机': 0.16,
 '8009-RAU_5005_外形尺寸-20240809': 0.44,
 'DM-J4310P-2EC-V1.1_3d_20260228_1.stp': 0.21,
 'DM-J4340P-2EC-V1.1_3d_20260228_1.STEP': 0.28,
 'DM4310': 0.18,
 'DM4340': 0.27,
 'DM4340P': 0.27,
 'RM2019裁判系统装甲模块AM02': 0.103,
 'RoboMaster裁判系统相机图传模块': 0.17,
 'assembled servo': 0.054,
 'battery_asm': 0.73,
 'dm-j10010l-0730_1': 0.82,
 'hexroll麦轮': 0.39,
 '【官方物资】M3508电机': 0.365,
 '官方-3508无减速箱': 0.16,
 '官方-42mm测速模块': 0.09,
 '小电脑示意图': 0.18,
 '成品件-避震器3-85mm加粗中轴': 0.038}
BASE = ['J1-J2下连接', 'J1-J2侧板', 'J1-J2侧板-2', 'J2 细交叉滚子轴承6008', 'J2-J1轴承连接', 'J2-J1轴承连接底座', 'J2电机-下板垫片',
 'J2电机轴承连接底座', 'J2电机轴承连接盖', 'dm-j10010l-0730_1', '新J0被动轴承内上盖']
LOWER = ['20-32-10深沟球轴承', '8009-RAU_5005_外形尺寸-20240809', 'J2-J3电机侧板', 'J2-J3电机内侧板', 'J3轴承盖齿侧', 'J3轴承盖齿侧内垫板',
 'J3轴承盖齿侧垫片', 'j3轴承外圈盖齿内侧']
WHEEL = ['6061铝合金 3508内嵌加工件', '6061铝合金 麦轮外侧机加工', 'hexroll麦轮', '内嵌胀紧套ZZ21—10x20x13']
CNC = ['云台中心-发射器连接上cnc', '云台中心-发射器连接下cnc']
POLYMER = ['J0填充', 'claw rubber', '云台中心后打印垫块', '云台前壳', '云台后壳', '侧内垫打印件', '成品件摩擦轮胶圈', '轴承内壁打印件']
CAP = {'25.英雄.底盘.v2.3.1RoboMaster 灯条.v2.3': 1400,
 'RM2019裁判系统装甲模块AM02': 1150,
 'claw plate': 680,
 'claw rubber': 1600,
 'hexroll麦轮': 4600,
 '云台中心-发射器连接上cnc': 1200,
 '云台中心-发射器连接下cnc': 1500,
 '云台中心链接管原件': 4500,
 '底盘大梁': 980,
 '成品件-避震器3-85mm加粗中轴': 470,
 '握把': 2000,
 '轮组大梁': 790}
BOX_UNITS = ['25.英雄.底盘.v2.3.1RoboMaster 灯条.v2.3', '8009-RAU_5005_外形尺寸-20240809', 'RoboMaster裁判系统相机图传模块',
 'battery_asm', 'dm-j10010l-0730_1']
SMALL = ['25.英雄.底盘.v2.3.1RoboMaster 灯条.v2.3', 'DM-J4310P-2EC-V1.1_3d_20260228_1.stp',
 'DM-J4340P-2EC-V1.1_3d_20260228_1.STEP', 'RoboMaster裁判系统相机图传模块', 'battery_asm', 'dm-j10010l-0730_1',
 '【官方物资】M3508电机']
DENSITIES = {"steel": 7850, "carbon": 1550, "aluminum": 2700, "polymer": 1120,
             "composite": 1350}


def material(name, root):
    if name in STEEL:
        return "steel"
    if name in PLATES:
        return "carbon"
    if name in CNC or name in ('成品件摩擦轮轮毂', 'cnc云台摩擦管'):
        return "aluminum"
    if name in POLYMER:
        return "polymer"
    return "composite" if root == '云台改' else "aluminum"


def finish(name, group):
    if name in ('hexroll麦轮', 'claw rubber', '成品件摩擦轮胶圈', 'RM2019裁判系统装甲模块AM02'):
        return RUBBER
    if name in ('握把', '29齿机械臂', 'J6F', 'J6G', '58齿', 'J4D', '6061铝合金 麦轮外侧机加工'):
        return GOLD
    if name in ('claw plate', 'J2-J3电机侧板', 'J2-J3电机内侧板', 'J3C', 'J7G'):
        return TEAL
    if group == 'DetachHead' or name in PLATES:
        return CARBON
    return SLATE if name in LUMPS or name in POLYMER else ALLOY


def partition(o, catalog, center):
    """Resolve reused parts by assembly path, occurrence and joint coordinates."""
    root, *tail = [catalog[k] for k in o.path[1:]]
    name = catalog[o.pid]
    if root == '轮组整体' and tail[0].startswith('单轮组组合体'):
        return ('Wheel' if name in WHEEL else 'Carrier') + str(corner(center))
    if root == '握把':
        return 'DetachHead'
    if root == '云台改':
        if tail[0] == '英雄发射器' or name in (*CNC, '云台中心链接管原件', '连接处底垫'):
            return 'DetachHead'
        if tail[0] in ('云台整体','图传上部青春版','云台左侧板','云台右侧板','云带锁止舵机部'):
            return 'PitchCradle'
        return 'YawCradle'
    if root in ('云台前壳','云台后壳','小电脑示意图'):
        return 'YawCradle'
    if root in BASE or root in ('58齿','J0从动轮垫块'):
        return 'ArmBase'
    if root == '29齿机械臂':
        return 'ArmUpper' if o.usage[-1] == 2734088 else 'ArmLower'
    if root in LOWER:
        return 'ArmLower'
    if root in ('J3被动轮主轴','j3中轴齿','J3齿侧垫片','J3-J4连接底座','J3B'):
        return 'ArmUpper'
    if root == 'openarm':
        if name in ('J6E','J6F'):
            return 'WristCrank'
        if name in ('J6G','6-10-3轴承'):
            return 'WristCoupler'
        if name in ('最后连接','最后-最后连接','J7H'):
            return 'Gripper'
        if name == 'J4D':
            return 'Forearm'
        if name == 'J5D':
            return 'ForearmRoll'
        return dict(J3='ArmUpper', J4='UpperRoll', J5='Forearm', J6='ForearmRoll',
                    J7='ArmWrist')[tail[0]]
    if root == '夹爪-J':
        side = (CLAW_R@(center-CLAW_P))[1]
        if (name in ('claw plate','claw rubber','spacer') or 'horn-' in name
                or name == 'HexStandoffM3x40.step' and abs(side) > .03):
            return 'JawA' if side < 0 else 'JawB'
        return 'Gripper'
    return 'Frame'


def excluded(o, catalog):
    return catalog[o.pid] == 'J1-J2侧板-2' and o.usage == (2734015,)


def placement(group, name, arm, wheel=None):
    if group == "Frame":
        return np.eye(3), ZERO
    if group == "YawCradle":
        return rz(-YAW), -DOCK_Z*Z
    if group in ("DetachHead", "PitchCradle"):
        R = pitch(-ELEVATION)
        delta = ALIGN*Y if name in CNC else ZERO
        return R@rz(-YAW), PIVOT-R@PIVOT-(DOCK if group == "DetachHead" else PIVOT)+delta
    if group.startswith(("Wheel", "Carrier")):
        return np.eye(3), -wheel["cad_hub_m"] if wheel else ZERO
    if group in ('Gripper', 'JawA', 'JawB'):
        # The rounded four-bar dimensions recover the flange within 0.74 µrad.
        # Use the measured basis for the hand to preserve symmetric pad contact.
        pivot = arm['jaw_pivots_m'].get(group, ZERO)
        return CLAW_R, [-.0004, -.004, -.012]-CLAW_R@CLAW_P-pivot
    pos, R = kin.poses(arm, kin.EXPORTED)[group]
    return R.T, -R.T@pos


def poses(arm):
    return dict(kin.poses(arm, arm['standby_rad']), DetachHead=(DOCK, np.eye(3)),
                PitchCradle=(PIVOT, np.eye(3)), YawCradle=(DOCK_Z*Z, np.eye(3)))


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
        "headBase": (-68, 65, -50, 50, 0, 68),  # p228 + p286
        "headTube": (-68, 65, -45, 45, 68, 92),
        "muzzle": (65, 268, -37, 37, 26, 99),
        "headHandle": (-55, 55, -5, 5, 122, 132),
        "headWheel": (80, 140, -79, -37, 47, 101),
    }
    yaw = {"case": (-80, 60, -70, 70, 0, 145)}
    pitch_boxes = {"magazine": (-258, -90, -101, 99, 12, 196),
                   "mast": (-245, 22, -45, 53, 269, 376),
                   "truss": (-89, -32, -27, 27, 105, 270)}
    for group, sections in (("Frame", frame), ("DetachHead", head),
                            ("ArmLower", {"lowerBeam": (15, 175, -27, 25, -16, 16)}),
                            ("UpperRoll", {"j4Beam": (5, 95, -22, 19, -30, 27)}),
                            ("Forearm", {"j5Beam": (20, 98, -19, 19, -35, 35)}),
                            ("ForearmRoll", {"wristBeam": (18, 113, -18, 18, -32, 32)}),
                            ("YawCradle", yaw), ("PitchCradle", pitch_boxes)):
        for name, bounds in sections.items():
            lo, hi = np.array(bounds).reshape(3, 2).T
            yield dict(group=group, name=name, pos=(lo+hi)/2000, size=(hi-lo)/2000)


def build(occurrences, catalog, parts, dest):
    origin = FLU @ next(o.p for o in occurrences if catalog[o.pid] == "yaw轴承内上板")
    origin[2] = 0
    arm = arm_geometry()
    wheels, plates = [None]*4, [None]*4
    for o in occurrences:
        o.p, o.R = FLU @ o.p-origin, FLU @ o.R
        if catalog[o.pid] == "hexroll麦轮":
            hub = o.p + o.R @ parts[o.pid].bounds.mean(0)
            i = corner(hub)
            axis = o.R[:, 2] * np.sign(o.R[1, 2])
            radius = round(float(np.linalg.norm(parts[o.pid].v[:, :2], axis=1).max()), 5)
            wheels[i] = dict(index=i, corner=["FR", "FL", "RL", "RR"][i], type="mecanum",
                             cad_hub_m=hub, spin_axis=axis, radius_m=radius, width_m=.041,
                             roller_angle_deg=[-45, 45, -45, 45][i],
                             roll_direction=np.cross(axis, Z))
        if catalog[o.pid] == "RM2019裁判系统装甲模块AM02":
            b = parts[o.pid].bounds
            n = o.R[:, 1]
            i = int(np.argmax([n[0], -n[1], -n[0], n[1]]))
            plates[i] = dict(name=["front", "right", "rear", "left"][i], box_name=f"panel{i}",
                             center=o.p+o.R@b.mean(0), normal=n, up=-o.R[:, 2], size=b[1]-b[0])
    wrist, = (o for o in occurrences if catalog[o.pid] == "DM4310" and catalog[o.path[-2]] == "J7")
    pos, R = kin.chain(kin.EXPORTED)[0]['Gripper']
    np.testing.assert_allclose(pos, wrist.p+.016*wrist.R[:,1], atol=1e-9)
    np.testing.assert_allclose(R.T, CLAW_R, atol=1e-6)
    np.testing.assert_allclose(CLAW_R@(CLAW_P-pos), [-.0004,-.004,-.012], atol=1e-9)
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
    duplicates = [o for o in occurrences if catalog[o.pid] == 'J1-J2侧板-2']
    first, second = duplicates
    np.testing.assert_allclose(first.p, second.p, atol=1e-10)
    np.testing.assert_allclose(first.R, second.R, atol=1e-10)
    omissions, leaves = [], []
    volumes = Counter()
    # Reconstruct the unlevelled source first moment through inverse link maps.
    restored = np.zeros(3)
    for o in occurrences:
        if excluded(o, catalog):
            omissions.append(dict(part=o.pid, path=list(o.path), usage=o.usage,
                                  kg=parts[o.pid].vol*2700, reason='coincident J1-J2侧板-2'))
            continue
        k, root = o.pid, o.path[1] if len(o.path)>1 else None
        if k not in parts:
            continue
        part = parts[k]
        xyz = part.v @ o.R.T + o.p
        bounds = extent(xyz)
        raw.append(bounds)
        group = partition(o, catalog, bounds.mean(0))
        leaves.append(dict(path=o.path, usage=o.usage, group=group))
        name = catalog[k]
        wheel = wheels[int(group[-1])] if group[-1].isdigit() else None
        R, p = placement(group, name, arm, wheel)
        unit = next((j for j in o.path if catalog[j] in LUMPS), k)
        key = o.usage[:o.path.index(unit)]
        volumes[unit,key] += part.vol
        buckets[group, unit, key].append((part.vol, o.R@part.center+o.p,
                                          o.R@part.tensor@o.R.T, bounds, R, p, o.path))
        if group.startswith("Carrier"):
            regions[group].append(bounds@R.T+p)
        elif group == "Frame" and root in (55, 157):
            regions["belly"].append(bounds)
        elif group == "Frame" and catalog[root] == "轮组整体":
            regions[f"rail{int(o.p[1]>0)}"].append(bounds)
        if k not in geometry:
            span = np.linalg.norm(np.ptp(part.bounds, axis=0))
            cap = int(min(1600, 6200*span))
            if catalog[unit] in SMALL:
                cap = min(cap, 410)
            if span < .016:
                cap = 0
            cap = CAP.get(name, cap)
            geometry[k] = simplify(part.v, part.f, int(cap * .61)) if cap else None
        if geometry[k] is not None:
            v, f = geometry[k]
            if len(f):
                scene[group].append(((v @ o.R.T + o.p) @ R.T + p, f, finish(name, group)))

    for (group, unit, key), items in buckets.items():
        vol = sum(i[0] for i in items)
        _, _, _, _, R, p, path = items[0]
        name = catalog[unit]
        kind = "unit" if name in LUMPS else material(name, catalog[path[1]])
        mass = LUMPS[name] if kind == "unit" else vol*DENSITIES[kind]
        if name == "assembled servo":
            mass *= vol/volumes[unit,key]
        if mass <= 0:
            raise ValueError((path, mass))
        if vol > 0 and name not in BOX_UNITS:
            c = sum(v*x for v, x, *_ in items)/vol
            tensor = sum(I+v*shift(x-c) for v, x, I, *_ in items)*(mass/vol)
        else:
            box = extent(np.vstack([item[3] for item in items]))
            c, tensor = box.mean(0), box_inertia(mass, box)
        source.append((mass, c, tensor))
        local = R@c+p
        restored += mass*(R.T@(local-p))
        records[group].append((mass, local, R@tensor@R.T))
        accounting.append(dict(part=unit, usage=key, group=group, kg=mass, kind=kind))

    np.testing.assert_allclose(restored, sum(m*x for m,x,_ in source), atol=1e-12, rtol=0)
    transforms = poses(arm)
    groups, rest, nodes = {}, [], {}
    moment = np.zeros(3)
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
        moment += groups[group]['mass_kg']*(pos+R@np.array(groups[group]['com_m']))
    total = combine(rest, ZERO)
    np.testing.assert_allclose(moment, np.array(total['com_m'])*total['mass_kg'], atol=1e-12, rtol=0)
    for i in range(4):
        wheel = groups[f'Wheel{i}']
        np.testing.assert_allclose([wheel['mass_kg'], wheel['spin_inertia']],
                                   [.50407020537, .00143124466], atol=1e-10, rtol=0)
    for servo in (204,266):
        assert abs(sum(r['kg'] for r in accounting if r['part']==servo)-.054) < 1e-12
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
    # Preserve the v2 static sag and damping ratio at the new nominal mass.
    spec = dict(hash=HASH, units="m, kg, s", chassis=chassis, groups=groups, boxes=boxes,
                wheels=wheels, armor=dict(plates=plates), arm=arm,
                suspension=dict(stiffness=5569, damping=174, travel=[-.018, .022], axis=Z),
                basis=dict(step_to_vehicle="(-z,-x,y)*0.001 - origin_m", origin_m=origin,
                           inertia="about COM, local axes xx yy zz xy xz yz"))
    ledger = dict(hash=HASH, glb=stats, total=total, source=combine(source, ZERO),
                  source_bounds_m=extent(np.vstack(raw)), catalog=inventory, instances=accounting,
                  density_kg_m3=DENSITIES, occurrences=len(occurrences), leaves=len(raw),
                  source_triangles=sum(counts[k]*len(part.f) for k, part in parts.items()),
                  excluded=omissions, added_kg=0.0, source_leaves=sum(counts[k] for k in parts),
                  assignments=leaves, assumptions=ASSUMPTIONS, first_moment_kg_m=moment)
    assert len(omissions) == 1 and len(raw) == 606 and ledger["source_leaves"] == 607
    assert abs(total['mass_kg']-ledger['source']['mass_kg']) < 1e-10
    head = np.vstack([v for v, _, _ in scene['DetachHead']]).astype('<f4') + arm['dock_m']
    geometry = dict(frame='vehicle_FLU', units='m', asset='heavy.glb', node='DetachHead',
                    mounted=dict(translation_m=arm['dock_m'], quaternion_xyzw=[0, 0, 0, 1],
                                 grip_m=np.add(arm['dock_m'], arm['grip_offset_m']),
                                 bounds_m=extent(head)),
                    pivot_candidates=dict(
                        yaw=dict(node='YawCradle', pivot_m=DOCK_Z*Z, axis=Z, basis='p103 / p212'),
                        pitch=dict(node='PitchCradle', pivot_m=PIVOT,
                                   axis=-Y, basis='p312 / p219 shaft in yaw-neutral FLU')))
    dest.mkdir(parents=True, exist_ok=True)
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
