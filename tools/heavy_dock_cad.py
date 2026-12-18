"""Read the p44/p287 mating faces in the pinned Heavy STEP, in mm (CAD venv)."""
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
from OCP.BRepGProp import BRepGProp
from OCP.GeomAbs import GeomAbs_Plane, GeomAbs_Cylinder
from OCP.GProp import GProp_GProps
from OCP.gp import gp_Trsf
from OCP.TopAbs import TopAbs_FACE
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS

from tools.build_heavy import DOCK_Z, FLU, HASH, rz, split_step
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


def inspect(path):
    raw = path.read_bytes()
    with TemporaryDirectory() as folder, chdir(folder):
        occurrences, _ = split_step(raw, digest=HASH, root=290, entities=2740374, topology=(338, 285, 680))
        origin = FLU @ next(o.p for o in occurrences if o.pid == 205)
        origin[2] = DOCK_Z
        report = dict(sha256=HASH, dock_z_mm=DOCK_Z*1000)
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
