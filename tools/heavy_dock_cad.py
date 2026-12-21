"""Audit the p72 grasp, p286 channel and fixed p103/p212 bearing in the pinned Heavy STEP, in mm (CAD venv)."""
from argparse import ArgumentParser
from contextlib import chdir
import json
from math import atan2, degrees, hypot, pi, remainder, sin
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCP.BRepBndLib import BRepBndLib
from OCP.Bnd import Bnd_Box
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.BRepGProp import BRepGProp
from OCP.GeomAbs import GeomAbs_Plane, GeomAbs_Cylinder
from OCP.GProp import GProp_GProps
from OCP.gp import gp_Trsf
from OCP.TopAbs import TopAbs_FACE
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS

from arena import heavy_arm as kin
from tools.build_heavy import (DOCK_Z, FLU, HASH, rz, split_step, DOCK, CLAW_P, CLAW_R,
                               ALIGN, CNC, PIVOT, arm_geometry, placement, partition)
from tools.build_sentry import cad


def transform(shape, matrix, translation):
    move = gp_Trsf()
    move.SetValues(*np.column_stack((matrix, translation)).flatten())
    return BRepBuilderAPI_Transform(shape, move, True).Shape()


def mating_surface(shape):
    faces = []
    holes = set()
    cylinders = set()
    it = TopExp_Explorer(shape, TopAbs_FACE)
    while it.More():
        face = TopoDS.Face_s(it.Current())
        it.Next()
        surface = BRepAdaptor_Surface(face)
        if surface.GetType() == GeomAbs_Plane:
            plane = surface.Plane()
            if abs(plane.Axis().Direction().Z()) > .999999 and abs(plane.Location().Z()) < 1e-5:
                faces.append(face)
        elif surface.GetType() == GeomAbs_Cylinder:
            cyl = surface.Cylinder()
            if abs(cyl.Axis().Direction().Z()) < .999999:
                continue
            x, y, _ = cyl.Location().Coord()
            r = hypot(x, y)
            if abs(r-40.) < .001 and abs(cyl.Radius()-2.) < .001:
                holes.add((round(x, 7), round(y, 7)))
            ends = sorted(round(surface.Value(surface.FirstUParameter(), v).Z(), 5)
                          for v in (surface.FirstVParameter(), surface.LastVParameter()))
            cylinders.add((round(r, 5), round(2*cyl.Radius(), 5), *ends))
    if len(faces) != 1 or len(holes) != 8:
        raise ValueError('Unexpected seating face or pitch circle')
    return faces[0], sorted(holes), sorted(cylinders)


def properties(shape):
    result = GProp_GProps()
    BRepGProp.SurfaceProperties_s(shape, result)
    inertia = result.MatrixOfInertia()
    return dict(area_mm2=result.Mass(), centroid_mm=result.CentreOfMass().Coord(),
                Ixx_mm4=inertia.Value(1, 1), Iyy_mm4=inertia.Value(2, 2))


def bounds(shape):
    box = Bnd_Box()
    BRepBndLib.AddOptimal_s(shape, box, False, False)
    return np.array(box.Get()).reshape(2, 3)


def solid(shape):
    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape, props)
    return props.Mass(), props.CentreOfMass().Coord()


def module(occurrences, origin, catalog):
    """All B-rep dimensions in millimetres, with yaw and pitch neutral."""
    arm = arm_geometry()
    pin = DOCK*1000
    tcp = pin+np.array(arm['grip_offset_m'])*1000

    def vehicle(pid):
        for o in occurrences:
            if o.pid == pid:
                yield transform(cad.load(f'p{pid}'), FLU @ o.R, 1000*(FLU @ o.p-origin))

    def level(pid):
        R, t = placement('DetachHead', '', arm)
        return [transform(v, R, t*1000+pin) for v in vehicle(pid)]

    guide, = level(9)
    volumes = {}
    for pid in (166, 69):
        part, = level(pid)
        volumes[pid] = solid(BRepAlgoAPI_Common(part, guide).Shape())[0]
    handle, = level(72)
    result = dict(datum_mm=pin.tolist(), tcp_mm=tcp.tolist(),
                  as_exported_interference_p9_mm3=volumes,
                  handle_centroid_mm=solid(handle)[1], handle_bounds_mm=bounds(handle).tolist())
    # Test the full stroke by sweeping parallel to the planar guide faces.
    fixed = [part for k in (9, 267, 106) for part in level(k)]
    result['slide_mm3'] = {}
    for pid in (166, 69, 228, 286):
        o, = [o for o in occurrences if o.pid == pid]
        assert partition(o, catalog, None) == 'DetachHead'
        part, = level(pid)
        shift = ALIGN*1000 if catalog[pid] in CNC else 0.
        result['slide_mm3'][pid] = max(abs(solid(BRepAlgoAPI_Common(
            transform(part, np.eye(3), [x, shift, 0.]), rail).Shape())[0])
            for x in [*range(0, 149, 10), 148] for rail in fixed)
    if max(result['slide_mm3'].values()) > .001:
        raise ValueError(result['slide_mm3'])
    pad, = level(228)
    tube, = level(286)
    result['fixed_p228_extraction_mm3'] = {
        x: abs(solid(BRepAlgoAPI_Common(pad, transform(tube, np.eye(3), [x, 0., 0.])).Shape())[0])
        for x in range(0, 149, 10)}
    assert max(result['fixed_p228_extraction_mm3'].values()) > .001
    bore, = level(95)
    muzzle, = level(221)
    result['bore_muzzle_mm'] = [bounds(muzzle)[1,0], *bounds(bore).mean(0)[1:]]
    np.testing.assert_allclose(result['bore_muzzle_mm'], [268.72451,-1.230633,275.63981443], atol=.0001)
    # Measure the upper and lower flats separately. The four R10 corners
    # shorten the lower straight to 70 mm while the upper flat spans 90.
    it = TopExp_Explorer(handle, TopAbs_FACE)
    flats = []
    while it.More():
        face = TopoDS.Face_s(it.Current())
        it.Next()
        surface = BRepAdaptor_Surface(face)
        if surface.GetType() == GeomAbs_Plane and abs(surface.Plane().Axis().Direction().Z()) > .9999:
            box = bounds(face)
            if box[0, 2] > tcp[2]-6:
                flats.append(box)
    bottom, top = sorted(flats, key=lambda a: a[0, 2])
    result.update(bar_flats_mm=[bottom.tolist(), top.tolist()],
                  bar_axis=np.eye(3)[np.argmax(top[1]-top[0])].tolist(),
                  section_mm=[top[1, 1]-top[0, 1], top[0, 2]-bottom[0, 2]])
    # Test both rubber pads and all four structural plates. Also check
    # clearance to p286, the servo locks, and the two p300 mast members.
    obstacles = [(k, part) for k in (286, 151, 300, 228) for part in level(k)]
    result['grasp_pitch_deg'] = degrees(kin.GRASP_PITCH)
    tilt = kin.ry(kin.GRASP_PITCH)
    minimum = {}
    for pid in (327, 304):
        for shape in vehicle(pid):
            pad = transform(shape, CLAW_R, -CLAW_R @ CLAW_P*1000)
            sign = int(-np.sign(bounds(pad).mean(0)[1]))
            jaw = 'JawA' if sign == 1 else 'JawB'
            tcp_local = np.array(arm['tcp_m'])*1000
            pivot = np.array(arm['jaw_pivots_m'][jaw])*1000-tcp_local
            for step in range(11):
                angle = sign*arm['finger_angle_rad']*step/10
                c, s = np.cos(angle), np.sin(angle)
                R = np.array([[1,0,0], [0,c,-s], [0,s,c]])
                moved = transform(pad, tilt@R, tcp+tilt@(pivot-R@(pivot+[0,0,-105.288283])))
                for k, target in [(72, handle), *obstacles]:
                    key = f'{jaw}_p{pid}_p{k}'
                    if k == 72:
                        key += '_open' if step == 0 else '_closed' if step == 10 else '_moving'
                    distance = BRepExtrema_DistShapeShape(moved, target).Value()
                    minimum[key] = min(distance, minimum.get(key, float('inf')))
    for key, value in minimum.items():
        if key.endswith('p327_p72_closed'):
            assert value < .001, (key, value)
        else:
            assert value > 0, (key, value)
    result['minimum_distance_mm'] = minimum
    # Include every hand solid and every receiver/head solid. Reject disjoint
    # bounding boxes before invoking the much costlier exact boolean.
    hand, targets = [], []
    for o in occurrences:
        if catalog[o.path[1]] not in ('云台改', '握把', 'openarm', '夹爪-J'):
            continue
        shape = transform(cad.load(f'p{o.pid}'), FLU@o.R, 1000*(FLU@o.p-origin))
        group = partition(o, catalog, bounds(shape).mean(0)*.001)
        if group not in ('JawA', 'JawB', 'Gripper', 'PitchCradle', 'DetachHead'):
            continue
        R, t = placement(group, catalog[o.pid], arm)
        if group in ('PitchCradle', 'DetachHead'):
            shape = transform(shape, R, 1000*(t+(PIVOT if group == 'PitchCradle' else DOCK)))
            label = {72:'handle', 228:'pad', 151:'lock', 9:'guides', 267:'guides', 106:'guides'}
            targets.append((label.get(o.pid, group), shape, bounds(shape)))
        else:
            hand.append((group, transform(shape, R, 1000*t)))
    volumes = {key: 0. for key, *_ in targets}
    for group, shape in hand:
        for step in (range(11) if group != 'Gripper' else [0]):
            sign = 1 if group == 'JawA' else -1
            pivot = np.array(arm['jaw_pivots_m'].get(group, [0., 0., 0.]))
            moved = transform(shape, tilt@kin.rx(sign*arm['finger_angle_rad']*step/10),
                              tcp+1000*tilt@(pivot-kin.TCP))
            lo, hi = bounds(moved)
            for key, target, (a, b) in targets:
                if (lo > b).any() or (hi < a).any():
                    continue
                op = BRepAlgoAPI_Common(moved, target)
                assert op.IsDone()
                volumes[key] = max(volumes[key], abs(solid(op.Shape())[0]))
    result['hand_common_mm3'] = volumes
    if max(volumes.values()) > 1e-9:
        raise ValueError(volumes)
    return result


def inspect(path):
    raw = path.read_bytes()
    with TemporaryDirectory() as folder, chdir(folder):
        catalog = {}
        occurrences, names = split_step(raw, digest=HASH, root=174, entities=2734534,
                                    topology=(335, 284, 681), catalog=catalog)
        origin = FLU @ next(o.p for o in occurrences if catalog[o.pid] == "yaw轴承内上板")
        origin[2] = 0.
        report = dict(sha256=HASH, module=module([o for o in occurrences if o.pid in names], origin, catalog), fixed_yaw_z_mm=DOCK_Z*1000)
        origin[2] = DOCK_Z
        faces, patterns = [], []
        for pid in (103, 212):
            occurrence, = [o for o in occurrences if o.pid == pid]
            shape = transform(cad.load(f'p{pid}'), FLU @ occurrence.R, 1000*(FLU @ occurrence.p-origin))
            face, holes, cylinders = mating_surface(shape)
            report[f'p{pid}'] = dict(**properties(face), holes_xy_mm=holes,
                                     cylinders_radius_diameter_zmin_zmax_mm=cylinders)
            faces.append(face)
            patterns.append(np.array(holes))
        # Find the minimum rotation of the lower yaw ring, modulo one hole.
        phase = [atan2(y, x) for (x, y) in (p[0] for p in patterns)]
        angle = remainder(phase[1]-phase[0], pi/4)
        moved = patterns[0] @ rz(angle)[:2, :2].T
        residual = np.linalg.norm(moved[:, None]-patterns[1], axis=2).min(axis=1).max()
        if residual > 1e-5:
            raise ValueError('The two bolt circles cannot be indexed by a common rotation')
        report.update(index_deg=degrees(angle), nearest_hole_mm=80*abs(sin(angle/2)),
                      indexed_error_mm=float(residual))
        for key, turn in [('as_exported', 0.), ('indexed', angle)]:
            ring = transform(faces[0], rz(turn), np.zeros(3))
            report[key] = properties(BRepAlgoAPI_Common(ring, faces[1]).Shape())
        return report


if __name__ == '__main__':
    parser = ArgumentParser(description=__doc__)
    parser.add_argument('step', type=Path)
    print(json.dumps(inspect(parser.parse_args().step), indent=2))
