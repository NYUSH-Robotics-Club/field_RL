"""Audit the p42 grasp, p25 channel and fixed p44/p287 bearing in the pinned Heavy STEP, in mm (CAD venv)."""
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

from tools.build_heavy import (DOCK_Z, FLU, HASH, rz, split_step, DOCK, CLAW_P, CLAW_R,
                               arm_geometry, placement)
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


def module(occurrences, origin):
    """All B-rep dimensions in millimetres, with yaw and pitch neutral."""
    arm = arm_geometry()
    pin = DOCK*1000
    tcp = pin+np.array(arm['grip_offset_m'])*1000

    def vehicle(pid):
        for o in occurrences:
            if o.pid == pid:
                yield transform(cad.load(f'p{pid}'), FLU @ o.R, 1000*(FLU @ o.p-origin))

    def level(pid):
        R, t = placement('DetachHead', 272, arm, None)
        return [transform(v, R, t*1000+pin) for v in vehicle(pid)]

    guide, = level(280)
    volumes = {}
    for pid in (22, 126):
        part, = level(pid)
        volumes[pid] = solid(BRepAlgoAPI_Common(part, guide).Shape())[0]
    handle, = level(42)
    result = dict(datum_mm=pin.tolist(), tcp_mm=tcp.tolist(),
                  as_exported_interference_p280_mm3=volumes,
                  handle_centroid_mm=solid(handle)[1], handle_bounds_mm=bounds(handle).tolist())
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
    # clearance to p25, the servo locks, and the two p292 mast members.
    obstacles = [(k, part) for k in (25, 81, 292) for part in level(k)]
    minimum = {}
    for pid in (27, 7):
        for shape in vehicle(pid):
            pad = transform(shape, CLAW_R, -CLAW_R @ CLAW_P*1000)
            sign = int(-np.sign(bounds(pad).mean(0)[1]))
            jaw = 'JawA' if sign == 1 else 'JawB'
            pivot = np.array(arm['jaw_pivots_m'][jaw])*1000
            pivot -= (arm['tcp_m']+[0, 0, .0105])*1000
            for step in range(11):
                angle = sign*arm['finger_angle_rad']*step/10
                c, s = np.cos(angle), np.sin(angle)
                R = np.array([[1,0,0], [0,c,-s], [0,s,c]])
                moved = transform(pad, R, tcp+[0,0,10.5]+pivot-R@pivot)
                for k, target in [(42, handle), *obstacles]:
                    key = f'{jaw}_p{pid}_p{k}'
                    if k == 42:
                        key += '_open' if step == 0 else '_closed' if step == 10 else '_moving'
                    distance = BRepExtrema_DistShapeShape(moved, target).Value()
                    minimum[key] = min(distance, minimum.get(key, float('inf')))
    result['minimum_distance_mm'] = minimum
    return result


def inspect(path):
    raw = path.read_bytes()
    with TemporaryDirectory() as folder, chdir(folder):
        occurrences, _ = split_step(raw, digest=HASH, root=290, entities=2740374, topology=(338, 285, 680))
        origin = FLU @ next(o.p for o in occurrences if o.pid == 205)
        origin[2] = 0.
        report = dict(sha256=HASH, module=module(occurrences, origin), fixed_yaw_z_mm=DOCK_Z*1000)
        origin[2] = DOCK_Z
        faces, patterns = [], []
        for pid in (44, 287):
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
