"""Offline extraction of a verified SolidWorks AP214 mobile-chassis subset.

Keep the original assembly and intermediate STEP files out of the distribution.
"""

import re
import json
import hashlib
from pathlib import Path
from collections import defaultdict
from functools import lru_cache
import numpy as np

HASH = "8c7432ac210e50e00bfeefc2dbcafa69a7deffe05484d3007b35277103e0dc21"
# Whitelist root children by stable product index of this exact document.
FRAME = {91, 81, 116, 46, 23, 48, 66, 123, 65, 24, 30, 53, 29, 20, 1, 101, 115, 87, 85}
SUB = {81: {14, 45, 75, 11, 31, 83, 105}, 45: {8, 42, 62, 71}, 23: {96, 97}, 22: FRAME}


def names(s):
    return re.sub(
        r"\\X2\\([\da-fA-F]+)\\X0\\",
        lambda m: bytes.fromhex(m[1]).decode("utf-16-be"),
        s,
    )


def refs(s):
    return [int(v) for v in re.findall(r"#(\d+)", s)]


def tree(raw):
    if hashlib.sha256(raw).hexdigest() != HASH:
        raise ValueError("Unexpected STEP hash")
    d = raw.decode("latin-1")
    p_names = {
        int(i): names(s) for i, s in re.findall(r"#(\d+) = PRODUCT\s*\(\s*'([^']*)'", d)
    }
    numbers = {i: j for j, i in enumerate(p_names)}

    def scan(patt):
        return {
            int(i): refs(s)
            for i, s in re.findall(r"#(\d+) = (?:" + patt + r")\s*\(([^;]+);", d)
        }

    form = scan("PRODUCT_DEFINITION_FORMATION_WITH_SPECIFIED_SOURCE")
    pdef = {i: form[j[0]][0] for i, j in scan("PRODUCT_DEFINITION").items()}
    parents = defaultdict(list)
    usage = {
        i: [pdef[j] for j in ids]
        for i, ids in scan("NEXT_ASSEMBLY_USAGE_OCCURRENCE").items()
    }
    for i, (pid, cid) in usage.items():
        if numbers[cid] in SUB.get(numbers[pid], set()):
            parents[pid].append((cid, i))
    pds = scan("PRODUCT_DEFINITION_SHAPE")
    reps = {
        pdef[pds[p][0]]: r for p, r in scan("SHAPE_DEFINITION_REPRESENTATION").values()
    }
    reps_ids = {
        pdef[pds[p][0]]: k
        for k, (p, r) in scan("SHAPE_DEFINITION_REPRESENTATION").items()
    }
    rel_ids = {a: k for k, (a, b) in scan("SHAPE_REPRESENTATION_RELATIONSHIP").items()}
    trans = scan("ITEM_DEFINED_TRANSFORMATION")
    tr_rel = {
        int(i): refs(s)[-1]
        for i, s in re.findall(r"#(\d+) =\( (REPRESENTATION_RELATIONSHIP [^;]+);", d)
    }
    inst = {
        pds[p][0]: trans[tr_rel[r]]
        for r, p in scan("CONTEXT_DEPENDENT_SHAPE_REPRESENTATION").values()
    }
    # Only need origins and directions for the selected placements.
    needed = {i for sub in parents.values() for _, entry in sub for i in inst[entry]}
    axis = {i: v for i, v in scan("AXIS2_PLACEMENT_3D").items() if i in needed}
    points = {k for v in axis.values() for k in v}

    # A linear scan keeps lookup costs independent of the number of points.
    def parse_xyz(ids):
        data = {}
        for m in re.finditer(
            r"#(\d+) = (?:CARTESIAN_POINT|DIRECTION)\s*\([^;]*?\(([^)]+)\)", d
        ):
            k = int(m[1])
            if k in ids:
                data[k] = np.fromstring(m[2], sep=",")
        return data

    xyz = parse_xyz(points)

    @lru_cache(None)
    def mat(k):
        origin, z, x = (xyz[t] for t in axis[k])
        z = z / np.linalg.norm(z)
        y = np.cross(z, x)
        y = y / np.linalg.norm(y)
        x = np.cross(y, z)
        m = np.eye(4)
        m[:3, :3] = np.array([x, y, z]).T
        m[:3, 3] = origin * 0.001
        return m

    instances = []
    parts = {}
    groups = []

    def descend(pid, transform, path):
        i = numbers[pid]
        name = p_names[pid]
        if pid in parents:
            if i not in SUB:
                raise ValueError("Non-chassis group")
            groups.append(
                dict(
                    path=path,
                    part="p" + str(i),
                    name=name,
                    transform=transform.tolist(),
                )
            )
            for child, e in sorted(parents[pid], key=lambda pair: pair[1]):
                a, b = inst[e]
                sub = mat(a) @ np.linalg.inv(mat(b))
                descend(child, transform @ sub, path + ["n" + str(e)])
        else:
            key = "p" + str(i)
            if key not in parts:
                parts[key] = dict(
                    name=name,
                    headers=[reps_ids[pid], rel_ids[reps[pid]]],
                )
            instances.append(
                dict(
                    id="i" + str(len(instances)),
                    path=path,
                    part=key,
                    transform=transform.tolist(),
                )
            )

    descend(next(pid for pid, n in numbers.items() if n == 22), np.eye(4), ["root"])
    return dict(
        schema="rm.chassis-step.v1",
        sha256=HASH,
        units="m",
        parts=parts,
        instances=instances,
        groups=groups,
    )


def split(file):
    raw = Path(file).read_bytes()
    data = tree(raw)
    root = Path("parts")
    root.mkdir(mode=0o700, exist_ok=True)
    prefix = raw[: raw.index(b"DATA;") + 5] + b"\n"
    ids = np.zeros(2400000, dtype=np.uint32)
    for m in re.finditer(rb"^#(\d+) =", raw, re.M):
        ids[int(m[1])] = m.start()
    header = [
        int(v)
        for v in re.findall(rb"^#(\d+) = APPLICATION_PROTOCOL_DEFINITION", raw, re.M)
    ]
    for key, part in data["parts"].items():
        need = header + part["headers"]
        seen = {}
        while need:
            i = need.pop()
            if i in seen:
                continue
            pos = int(ids[i])
            if pos <= 0:
                raise ValueError(f"Unresolved STEP reference #{i}")
            row = raw[pos : raw.index(b";", pos) + 1]
            seen[i] = row
            need.extend(int(j) for j in re.findall(rb"#(\d+)", row)[1:])
        (root / (key + ".stp")).write_bytes(
            prefix
            + b"\n".join(seen[i] for i in sorted(seen))
            + b"\nENDSEC;\nEND-ISO-10303-21;\n"
        )
        print(key, part["name"], len(seen), flush=True)
    Path("assembly.json").write_text(json.dumps(data, ensure_ascii=False))


def load(key):
    from OCP.STEPControl import STEPControl_Reader
    from OCP.IFSelect import IFSelect_RetDone

    reader = STEPControl_Reader()
    source = Path("parts") / (key + ".stp")
    if reader.ReadFile(str(source)) != IFSelect_RetDone or reader.TransferRoots() != 1:
        raise ValueError(f"{key}: expected one independent part")
    return reader.OneShape()


def volume(shape):
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps
    from OCP.Bnd import Bnd_Box
    from OCP.BRepBndLib import BRepBndLib
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopAbs import TopAbs_SOLID

    b = Bnd_Box()
    BRepBndLib.AddOptimal_s(shape, b, False, False)
    bounds = np.array(b.Get()).reshape(2, 3) * 0.001
    g = GProp_GProps()
    nsolid = 0
    it = TopExp_Explorer(shape, TopAbs_SOLID)
    while it.More():
        shape0 = it.Current()
        nsolid += 1
        g0 = GProp_GProps()
        BRepGProp.VolumeProperties_s(shape0, g0, True)
        if g0.Mass() > 0:
            g.Add(g0)
        it.Next()
    m = g.MatrixOfInertia()
    im = np.array([[m.Value(i, j) for j in (1, 2, 3)] for i in (1, 2, 3)]) * 1e-15
    volume = g.Mass() * 1e-9
    center = (
        np.array(g.CentreOfMass().Coord()) * 0.001
        if volume > 0
        else bounds.mean(axis=0)
    )
    return dict(
        volume_m3=volume,
        center_m=center.tolist(),
        inertia_m5=im.tolist(),
        bounds_m=bounds.tolist(),
        solid_count=nsolid,
    )


def triangles(shape, limit):
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
    from OCP.TopLoc import TopLoc_Location
    from OCP.TopoDS import TopoDS
    from OCP.BRep import BRep_Tool

    mesh = BRepMesh_IncrementalMesh(shape, 0.22, False, 0.4, False)
    if not mesh.IsDone():
        raise ValueError("Meshing failed")
    coords = []
    cells = []
    it = TopExp_Explorer(shape, TopAbs_FACE)
    while it.More():
        face = TopoDS.Face_s(it.Current())
        it.Next()
        loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(face, loc)
        if tri is None:
            continue
        mat = loc.Transformation()
        n = len(coords) - 1
        coords.extend(
            tri.Node(j).Transformed(mat).Coord() for j in range(1, tri.NbNodes() + 1)
        )
        backwards = face.Orientation() == TopAbs_REVERSED
        for j in range(1, tri.NbTriangles() + 1):
            a, b, c = tri.Triangle(j).Get()
            cells.append((n + a, n + c, n + b) if backwards else (n + a, n + b, n + c))
    v = np.array(coords, dtype=np.float64)
    f = np.asarray(cells, dtype=np.int32)
    lo, hi = v.min(axis=0), v.max(axis=0)
    nf = len(f)
    vi, ri = np.unique(
        np.rint(v * 10000).astype(np.int64),
        axis=0,
        return_index=True,
        return_inverse=True,
    )[1:]
    v = v[vi]
    f = ri.reshape(-1)[f].astype(np.int32)
    if len(f) > limit:
        import fast_simplification
        v, f = fast_simplification.simplify(v, f, target_count=limit, agg=6.0)
        v = np.clip(v, lo, hi)
    keep = (
        np.linalg.norm(
            np.cross(v[f[:, 1]] - v[f[:, 0]], v[f[:, 2]] - v[f[:, 0]]), axis=1
        )
        > 1e-8
    )
    idx, tr = np.unique(f[keep].ravel(), return_inverse=True)
    return (v[idx] * 0.001).astype("f4"), tr.reshape(-1, 3).astype("u4"), nf


def process(key):
    print("Start", key, flush=True)
    shape = load(key)
    info = volume(shape)
    print("Volume", key, info["solid_count"], info["volume_m3"], flush=True)
    limit = {
        "p8": 6200,
        "p71": 2600,
        "p116": 3300,
        "p123": 3000,
        "p65": 2000,
        "p30": 1900,
        "p85": 900,
        "p97": 1200,
        "p83": 320,
    }.get(key, 900)
    v, f, count = triangles(shape, limit)
    print("Tessellated", key, len(v), len(f), count, flush=True)
    info.update(triangles=len(f), original=count)
    Path("meta/" + key + ".json").write_text(json.dumps(info))
    np.savez("meta/" + key + ".npz", v=v, f=f)


def pack():
    data = json.loads(Path("assembly.json").read_text())
    if (
        data["sha256"] != HASH
        or len(data["parts"]) != 29
        or len(data["instances"]) != 112
    ):
        raise ValueError("Unverified chassis assembly")
    arrays = {}
    for key, p in data["parts"].items():
        p.pop("headers", None)
        jp = Path("meta/" + key + ".json")
        npz = jp.with_suffix(".npz")
        p.update(json.loads(jp.read_text()))
        with np.load(npz) as src:
            arrays[key + "_v"] = src["v"]
            arrays[key + "_f"] = src["f"]
            if key == "p65" and p["solid_count"] == 0:
                # An isolated detail lies 130 mm outside the body. The
                # rendered shell extents are the useful mass proxy here.
                v = src["v"].astype(float)
                b = np.stack([v.min(0), v.max(0)])
                p["bounds_m"] = b.tolist()
                p["center_m"] = b.mean(0).tolist()
    for obj in data["instances"]:
        part = data["parts"][obj["part"]]
        v = arrays[obj["part"] + "_v"]
        m = np.array(obj["transform"])
        rot = m[:3, :3]
        if (
            not np.allclose(rot.T @ rot, np.eye(3), atol=1e-10)
            or np.linalg.det(rot) <= 0
        ):
            raise ValueError(f"Unexpected rotation of {obj['id']}")
        pos = m[:3, 3]
        u = v @ rot.T + pos
        obj["bounds_m"] = [u.min(axis=0).tolist(), u.max(axis=0).tolist()]
        obj["center_m"] = (rot @ part["center_m"] + pos).tolist()
    np.savez_compressed("meshes.npz", **arrays)
    Path("frame.json").write_text(
        json.dumps(data, ensure_ascii=False, separators=(",", ":"), allow_nan=False)
    )


if __name__ == "__main__":
    from concurrent.futures import ProcessPoolExecutor

    split("frame.step")
    Path("meta").mkdir(exist_ok=True, mode=0o700)
    keys = json.loads(Path("assembly.json").read_text())["parts"].keys()
    keys = sorted(keys, key=lambda k: -Path("parts/" + k + ".stp").stat().st_size)
    with ProcessPoolExecutor(max_workers=6) as workers:
        list(workers.map(process, keys))
    pack()
