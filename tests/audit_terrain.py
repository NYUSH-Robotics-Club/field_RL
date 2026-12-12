"""Offline UL sample audit from the exact exported CAD faces. No OCP required.

Run as "python tests/audit_terrain.py". Production browser graphics prefixed
TrainingPaint_ are intentionally excluded. No source model is downloaded.
"""
import hashlib
import json
from pathlib import Path
import struct
import sys

import mujoco as mj
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from arena.terrain import FIELDS, build


def cad_surfaces(field):
    data = (FIELDS / f"{field}.glb").read_bytes()
    manifest = json.loads((FIELDS / "manifest.json").read_text())[field]
    if hashlib.sha256(data).hexdigest() != manifest["file_sha256"]:
        raise ValueError(f"GLB hash mismatch for {field}")
    size = struct.unpack_from("<I", data, 12)[0]
    glb = json.loads(data[20:20+size])

    def array(index, dtype):
        acc = glb["accessors"][index]
        view = glb["bufferViews"][acc["bufferView"]]
        start = 28 + size + view.get("byteOffset", 0)
        return np.frombuffer(data, dtype, view["byteLength"]//4, offset=start).reshape(-1,3)

    triangles = []
    for obj in glb["meshes"]:
        if not obj["name"].startswith("CAD_"):
            continue
        for primitive in obj["primitives"]:
            points = array(primitive["attributes"]["POSITION"], "<f4")
            faces = array(primitive["indices"], "<u4")
            triangles.append(points[faces])
    result = np.concatenate(triangles).astype(float) * 1000
    if len(result) != manifest["cad_triangles"]:
        raise ValueError("Incorrect CAD triangle count")
    return result


def height_samples(triangles, half_x, half_y, spacing):
    # Avoid rays exactly on a vertical wall by offsetting the grid slightly.
    x, y = np.meshgrid(np.arange(-half_x+spacing*.493, half_x, spacing),
                       np.arange(-half_y+spacing*.511, half_y, spacing))
    heights = np.full_like(x, -np.inf)
    for a,b,c in triangles:
        det = (b[1]-c[1])*(a[0]-c[0]) + (c[0]-b[0])*(a[1]-c[1])
        if abs(det) < 1e-7:
            continue
        xy = np.array((a,b,c))[:, :2] + (half_x, half_y)
        lo = np.maximum(0, (xy.min(axis=0)//spacing).astype(int))
        hi = np.maximum(0, (xy.max(axis=0)//spacing).astype(int)+1)
        r = (slice(lo[1],hi[1]), slice(lo[0],hi[0]))
        u = ((b[1]-c[1])*(x[r]-c[0]) + (c[0]-b[0])*(y[r]-c[1])) / det
        v = ((c[1]-a[1])*(x[r]-c[0]) + (a[0]-c[0])*(y[r]-c[1])) / det
        depth = u*a[2]+v*b[2]+(1-u-v)*c[2]
        inside = (u>=-1e-8) & (v>=-1e-8) & (u+v<=1+1e-8)
        heights[r] = np.where(inside,np.maximum(heights[r],depth),heights[r])
    return x, y, heights


LATERAL_MM = (13, 32, 72, 111, 166, 195, 205, 213, 229, 249, 252, 261, 269, 273, 310, 355, 390, 406)


def beams(field):
    """Bidirectional rays from strips of known free space at 18 elevations."""
    ul1 = field == "ul1"
    starts = ((-1.8, 0., 1.8), (-1., 1.)) if ul1 else ((-4., 0., 4.), (-3.5, 3.5))
    for axis, cross_sections in enumerate(starts):
        half = 2.5 if ul1 else (4., 6.)[axis]
        along, z = np.meshgrid(np.arange(-half+.00441, half, .010), np.array(LATERAL_MM)*.001)
        for constant in cross_sections:
            pos = np.empty((z.size, 3))
            pos[:, axis] = constant
            pos[:, 1-axis] = along.ravel()
            pos[:, 2] = z.ravel()
            if not ul1 and axis == 1:
                # Where this cut intersects the crossbar, a horizontal ray would
                # start in solid material. Test clearance from below separately.
                in_bar = ((np.abs(pos[:, 0]+2.5*np.sign(constant)) < .175)
                          & (pos[:, 2] > .25) & (pos[:, 2] < .27))
                pos = pos[~in_bar]
            directions = np.zeros_like(pos)
            directions[:, axis] = 1.
            yield np.tile(pos, (2, 1)), np.vstack((directions, -directions))


def underpass():
    """Sweep the entire crossbar footprint from inside both passageways."""
    x, y = np.meshgrid(np.arange(-2.675+.00241, -2.325, .005),
                       np.arange(3.06+.00263, 3.86, .005))
    points = np.column_stack((x.ravel(), y.ravel()))
    pos = np.column_stack((np.vstack((points, -points)), np.full(2*x.size, .125)))
    up = np.zeros_like(pos)
    up[:, 2] = 1.
    return pos, up


def summarize(error, spacing):
    return dict(sample_count=int(error.size), grid_mm=spacing,
                p99_abs_mm=round(float(np.percentile(error, 99)), 6),
                max_abs_mm=round(float(error.max()), 6),
                over_2mm=int(np.count_nonzero(error > 2.0)))


def audit(field, *, relief=False):
    from embreex.mesh_construction import TriangleMesh
    from embreex.rtcore_scene import EmbreeScene

    hx, hy = (2500, 2500) if field == "ul1" else (6000, 4000)
    triangles = cad_surfaces(field)
    x, y, cad = height_samples(triangles, hx, hy, 10)
    if not np.isfinite(cad).all():
        raise ValueError("Uncovered sample point in CAD")
    model = build(field, "", relief=relief)
    data = mj.MjData(model)
    mj.mj_forward(model, data)
    hit = np.empty(1, dtype=np.int32)
    def physics(p, v):
        return mj.mj_ray(model, data, p, v, None, True, -1, hit)

    result = np.empty_like(cad)
    direction = np.array([0., 0., -1.])
    for i, (east, north) in enumerate(zip(x.flat, y.flat)):
        origin = np.array([east/1000, north/1000, 1.])
        result.flat[i] = (1.-physics(origin, direction))*1000
    error = np.abs(result-cad)
    report = summarize(error, 10)
    report["top_over_0.01mm"] = int(np.count_nonzero(error > .01))
    report["top_over_0.01mm_by_cad_height"] = {
        f"{z:.1f}": int(n) for z, n in np.stack(
            np.unique(cad[error > .01].round(1), return_counts=True), axis=1)
    }

    # Embree reads only the unmodified CAD_ triangles, independently from
    # MuJoCo's contact primitives and the vertical rasterization above.
    scene = EmbreeScene()
    mesh = TriangleMesh(scene, (triangles/1000).astype(np.float32).reshape(-1, 3),
                        np.arange(triangles.size//3, dtype=np.int32).reshape(-1, 3))

    def paired(pos, directions):
        reference = scene.run(pos.astype(np.float32), directions.astype(np.float32),
                              query="DISTANCE").astype(float)
        simulated = np.fromiter((physics(p, v) for p,v in zip(pos, directions)), float, len(pos))
        if (not np.isfinite(reference).all() or np.any(reference > 25.) or np.any(simulated < 0)):
            raise ValueError("Missing CAD or collision surface on audit ray")
        return reference, simulated

    lateral = []
    for pos, directions in beams(field):
        reference, simulated = paired(pos, directions)
        lateral.append(np.abs(reference-simulated)*1000)
    report["horizontal"] = summarize(np.concatenate(lateral), 10)
    report["horizontal"]["z_mm"] = LATERAL_MM
    if field == "ul3":
        pos, up = underpass()
        floor, sim_floor = paired(pos, -up)
        ceiling, sim_ceiling = paired(pos, up)
        clearance = (sim_floor+sim_ceiling)*1000
        report["passage"] = dict(floor=summarize(np.abs(floor-sim_floor)*1000, 5),
                                 underside=summarize(np.abs(ceiling-sim_ceiling)*1000, 5),
                                 min_clearance_mm=round(float(clearance.min()), 6),
                                 max_clearance_mm=round(float(clearance.max()), 6))
    return report


if __name__ == "__main__":
    report = {"ul1": audit("ul1"), "ul3": audit("ul3"),
              "ul3_relief": audit("ul3", relief=True)}
    print(json.dumps(report, indent=2))
    for key, row in report.items():
        if row["over_2mm"] or row["horizontal"]["max_abs_mm"] > .01:
            sys.exit(1)
        if key != "ul3" and row["top_over_0.01mm"]:
            sys.exit(1)
        for boundary in ("floor", "underside"):
            if "passage" in row and row["passage"][boundary]["max_abs_mm"] > .01:
                sys.exit(1)
