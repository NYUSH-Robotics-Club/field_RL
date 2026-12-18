"""Build the fixed-payload educational ground vehicle from one SolidWorks AP214.

From the project root, with the STEP outside the repository:

    uv venv --python 3.12 /tmp/cad-tools-venv
    uv pip install --python /tmp/cad-tools-venv/bin/python cadquery-ocp-novtk==7.9.3.1.1 numpy==2.5.5 fast-simplification==0.1.13 meshoptimizer==0.2.30a0 pillow==13.0.0
    /tmp/cad-tools-venv/bin/python -B -m tools.build_sentry /path/to/sentry.STEP

Only the three final assets go in local-models. All CAD work is serial and
temporary. The companion preview reads the *written* GLB and JSON.
"""

import argparse
import json
import re
import struct
from collections import defaultdict
from contextlib import chdir
from dataclasses import dataclass
from functools import lru_cache
from hashlib import sha256
from itertools import chain, pairwise, product
from pathlib import Path
from tempfile import TemporaryDirectory

import meshoptimizer
import numpy as np

from tools import cad_extract5 as cad
from tools.build_cross import FLU, ORDER, ROOT, combine, shift

HASH = "ad257a0a6be9ee12fe6818a0c6c8146b84498f4058af93a321db771e06076c0c"
UP = np.array([0.0, 0.0, 1.0])
ZERO = np.zeros(3)


@dataclass
class Occurrence:
    path: tuple  # product indices, from the root
    usage: tuple  # NEXT_ASSEMBLY_USAGE_OCCURRENCE ids
    R: np.ndarray
    p: np.ndarray

    @property
    def pid(self):
        return self.path[-1]


def split_step(raw, *, digest=HASH, root=37, entities=2121174, topology=(239, 198, 1126),
               catalog=None):
    """Index this exact export. Like cad_extract5, resolve instances separately
    from part B-reps. Follow only forward references when splitting solids.
    """
    if sha256(raw).hexdigest() != digest:
        raise ValueError("Unrecognized STEP revision")
    offsets = np.zeros(entities, dtype=np.uint32)
    for m in re.finditer(rb"^#(\d+) =", raw, re.MULTILINE):
        offsets[int(m[1])] = m.start()

    def row(i):
        start = int(offsets[i])
        if not start:
            raise ValueError(f"Missing entity #{i}")
        return raw[start : raw.index(b";", start) + 1]

    def links(i):
        return [int(j) for j in re.findall(rb"#(\d+)", row(i))[1:]]

    # The file order, not entity number order, defines the pN identifiers.
    tables = defaultdict(dict)
    pattern = (
        rb"^#(\d+) =\W*?(PRODUCT|PRODUCT_DEFINITION|PRODUCT_DEFINITION_SHAPE|"
        rb"PRODUCT_DEFINITION_FORMATION_WITH_SPECIFIED_SOURCE|SHAPE_DEFINITION_REPRESENTATION|"
        rb"SHAPE_REPRESENTATION_RELATIONSHIP|ITEM_DEFINED_TRANSFORMATION|REPRESENTATION_RELATIONSHIP|"
        rb"CONTEXT_DEPENDENT_SHAPE_REPRESENTATION|NEXT_ASSEMBLY_USAGE_OCCURRENCE|"
        rb"APPLICATION_PROTOCOL_DEFINITION) \("
    )
    for m in re.finditer(pattern, raw, re.MULTILINE):
        k = int(m[1])
        tables[m[2].decode()][k] = links(k)

    ids = {k: j for j, k in enumerate(tables["PRODUCT"])}
    names = {j: cad.names(row(k).decode("latin1").split("'")[1]) for k, j in ids.items()}
    formation = tables["PRODUCT_DEFINITION_FORMATION_WITH_SPECIFIED_SOURCE"]
    pd = {k: ids[formation[v[0]][0]] for k, v in tables["PRODUCT_DEFINITION"].items()}
    shape = {k: v[0] for k, v in tables["PRODUCT_DEFINITION_SHAPE"].items()}
    representation = {a: k for k, (a, b) in tables["SHAPE_REPRESENTATION_RELATIONSHIP"].items()}
    headers = {
        pd[shape[a]]: (k, representation.get(b, b))
        for k, (a, b) in tables["SHAPE_DEFINITION_REPRESENTATION"].items()
    }
    rel = tables["REPRESENTATION_RELATIONSHIP"]
    transform = tables["ITEM_DEFINED_TRANSFORMATION"]
    placement = {
        shape[b]: transform[rel[a][-1]]
        for a, b in tables["CONTEXT_DEPENDENT_SHAPE_REPRESENTATION"].values()
    }
    children = defaultdict(list)
    for k, (a, b) in tables["NEXT_ASSEMBLY_USAGE_OCCURRENCE"].items():
        children[pd[a]].append((k, pd[b]))

    @lru_cache(None)
    def matrix(i):
        xyz = [np.fromstring(row(j).split(b"(")[-1].split(b")")[0], sep=",") for j in links(i)]
        p, z, x = xyz
        z = z / np.linalg.norm(z)
        y = np.cross(z, x)
        y /= np.linalg.norm(y)
        m = np.eye(4)
        m[:3, :3] = np.column_stack((np.cross(y, z), y, z))
        m[:3, 3] = p * 0.001
        return m

    parts = {}
    occurrences = []

    def visit(path, usage, m):
        i = path[-1]
        occurrences.append(Occurrence(path, usage, FLU @ m[:3, :3], FLU @ m[:3, 3]))
        if i not in children:
            parts[i] = headers[i]
        for k, child in sorted(children[i]):
            a, b = placement[k]
            visit(path + (child,), usage + (k,), m @ (matrix(a) @ np.linalg.inv(matrix(b))))

    visit((root,), (), np.eye(4))
    if (len(ids), len(parts), len(occurrences)) != topology:
        raise ValueError("Unexpected assembly topology")
    if catalog is not None:
        catalog.update(names)
    prefix = raw[: raw.index(b"DATA;") + 5] + b"\n"
    Path("parts").mkdir()
    for pid, refs in parts.items():
        need = list(tables["APPLICATION_PROTOCOL_DEFINITION"]) + list(refs)
        seen = set()
        while need:
            i = need.pop()
            if i not in seen:
                seen.add(i)
                need.extend(links(i))
        with Path(f"parts/p{pid}.stp").open("wb") as dest:
            dest.write(prefix)
            for i in sorted(seen):
                dest.write(row(i) + b"\n")
            dest.write(b"ENDSEC;\nEND-ISO-10303-21;\n")
    return occurrences, {pid: names[pid] for pid in parts}


@dataclass
class Part:
    name: str
    v: np.ndarray
    f: np.ndarray
    vol: float
    center: np.ndarray
    tensor: np.ndarray
    bounds: np.ndarray


def read_part(pid, name, *, analytic=None):
    shape = cad.load(f"p{pid}")
    # Only these parts require optimal analytic bounds. For other parts avoid
    # expensive surface extrema (unbounded on one imported fastener).
    if analytic is None:
        analytic = pid in {111, 149, 79, 45}
    if analytic:
        info = cad.volume(shape)
        vol, center, tensor, bounds = map(
            np.asarray, (info["volume_m3"], info["center_m"], info["inertia_m5"], info["bounds_m"])
        )
    else:
        from OCP.BRepGProp import BRepGProp
        from OCP.GProp import GProp_GProps
        from OCP.TopAbs import TopAbs_SOLID
        from OCP.TopExp import TopExp_Explorer

        g = GProp_GProps()
        solids = TopExp_Explorer(shape, TopAbs_SOLID)
        while solids.More():
            one = GProp_GProps()
            BRepGProp.VolumeProperties_s(solids.Current(), one, True)
            if one.Mass() > 0:
                g.Add(one)
            solids.Next()
        vol = g.Mass() * 1e-9
        center = np.array(g.CentreOfMass().Coord()) * 0.001
        m = g.MatrixOfInertia()
        tensor = np.array([[m.Value(i, j) for j in (1, 2, 3)] for i in (1, 2, 3)]) * 1e-15
        bounds = None
    # Keep full resolution until after measurement and collision fitting.
    v, f, _ = cad.triangles(shape, 10**7)
    if bounds is None:
        bounds = np.array([v.min(0), v.max(0)])
    return Part(name, v, f, float(vol), center, tensor, bounds)


def extract(src):
    raw = src.read_bytes()
    with TemporaryDirectory(prefix="sentry-") as directory, chdir(directory):
        occurrences, names = split_step(raw)
        del raw
        parts = {i: read_part(i, name) for i, name in names.items()}
    return occurrences, parts


def corner(x):
    return ORDER.index(tuple(np.sign(x[:2])))


def measure(occurrences, parts):
    by_id = defaultdict(list)
    for o in occurrences:
        by_id[o.pid].append(o)
    (plate,) = by_id[121]
    origin = plate.p.copy()
    origin[2] = np.mean([o.p[2] for o in by_id[67]]) + 0.065
    wheels = [None] * 4
    for unit in by_id[67] + by_id[149]:
        i = corner(unit.p - origin)
        axis = unit.R[:, 1].copy()
        axis *= np.sign(axis[1])  # positive roll has a forward component
        roll = np.cross(axis, UP)
        if abs(axis[2]) > 1e-8 or (unit.pid == 67) != (i in (0, 2)):
            raise ValueError("Unexpected wheel layout")
        if unit.pid == 67:
            rollers = [o for o in by_id[111] if o.usage[: len(unit.usage)] == unit.usage]
            centers = np.array([o.p for o in rollers])
            hub = centers.mean(0)
            rel = centers - hub
            axial = rel @ axis
            radial = rel - np.outer(axial, axis)
            rows, n = np.unique(axial.round(7), return_counts=True)
            pitch = np.linalg.norm(radial, axis=1)
            # The small roller axes are tangent to the rim, not skewed.
            tangents = np.array([o.R[:, 1] for o in rollers])
            if (
                n.tolist() != [14, 14]
                or np.ptp(pitch) > 1e-7
                or np.max(abs(tangents @ axis)) > 1e-7
                or np.max(abs((tangents * radial).sum(1))) > 1e-7
            ):
                raise ValueError("Unexpected omni roller pattern")
            roller_r = round(float(parts[111].bounds[1, 0]), 7)
            radius = round(pitch.mean() + roller_r, 7)
            width = np.ptp(rows) + 2 * roller_r
            extra = {
                "type": "fixed_omni",
                "row_offsets_m": rows,
                "rollers_per_row": 14,
                "roller_radius_m": roller_r,
                "roller_pitch_radius_m": pitch.mean(),
                "tread_width_m": width,
                "free_axis": axis,
            }
        else:
            b = parts[149].bounds
            hub = unit.p + unit.R @ b.mean(0)
            radius = b[1, 0]
            tread = b[1, 1] - b[0, 1]
            width = tread + 2 * np.ptp(parts[79].bounds[:, 1])
            (motor,) = [o for o in by_id[104] if corner(o.p - origin) == i]
            extra = {
                "type": "steerable_tire",
                "tread_width_m": tread,
                "steering_axis": UP,
                "steering_pivot_xy_m": (motor.p - origin)[:2],
            }
        wheels[i] = dict(
            index=i,
            corner=["FR", "FL", "RL", "RR"][i],
            cad_hub_m=hub - origin,
            spin_axis=axis,
            roll_direction=roll,
            radius_m=radius,
            width_m=width,
            **extra,
        )

    floor = wheels[0]["cad_hub_m"][2] - wheels[0]["radius_m"]
    for w in wheels:
        dz = floor + w["radius_m"] - w["cad_hub_m"][2]
        w.update(level_delta_m=dz, hub_m=w["cad_hub_m"] + UP * dz)
    (sensor,) = by_id[45]
    forward = sensor.R[:, 2]
    front = parts[45].bounds[1, 2]
    yaw = np.degrees(np.arctan2(forward[1], forward[0]))
    mount = {
        "name": "Odin1",
        "fixed_to": "Frame",
        "source": "p45 MANIFOLD_TECH_ODIN_1",
        "cad_origin_m": sensor.p - origin,
        "cad_rotation": sensor.R,
        "mount_m": sensor.p - origin + forward * front,
        "rpy_deg": [0.0, 0.0, yaw],
        "forward": forward,
        "assumption": "Freeze the exported pose. Local +Z outward, scan origin at center of front plane. Optical calibration unavailable. Fixed XYZ degrees in vehicle frame.",
    }
    return origin, wheels, floor, mount


def clean(obj):
    if isinstance(obj, dict):
        return {k: clean(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple, np.ndarray)):
        return [clean(v) for v in obj]
    if isinstance(obj, (float, np.floating)):
        return round(float(obj), 11) or 0.0
    return obj


def write_summary(preview, wheels, floor, mount, report=()):
    def fmt(v):
        return " ".join(f"{x:+.6f}" for x in v)

    lines = [
        "sentry.STEP  SHA256 " + HASH,
        "SI / FLU (+X forward, +Y left, +Z up). STEP (x,-z,y) mm to m, centered on p121 in XY.",
        f"Vehicle origin 65 mm above omni axes. Nominal floor z={floor:.6f} m.",
        "Positive rolling direction = spin axis cross +Z. Wheel and Carrier vertices hub-local, GLB nodes translated.",
        "Two fixed twin-row omnis (14 rollers/row), two steerable tires. CAD steering angles frozen.",
        "Leveling is assumed. Width includes tire side plates. Tread width excludes them.",
    ]
    for w in wheels:
        lines.extend(
            [
                f"Wheel{w['index']} {w['corner']} {w['type']}  R={w['radius_m']:.6f} width={w['width_m']:.6f} tread={w['tread_width_m']:.6f}",
                f"  CAD hub {fmt(w['cad_hub_m'])}  leveled {fmt(w['hub_m'])}  dz={w['level_delta_m']:+.6f}",
                f"  spin {fmt(w['spin_axis'])}  roll {fmt(w['roll_direction'])}",
            ]
        )
    lines += [
        f"Odin1 front center {fmt(mount['mount_m'])}, fixed XYZ deg {fmt(mount['rpy_deg'])}.",
        mount["assumption"],
        *report,
    ]
    preview.mkdir(parents=True, exist_ok=True)
    (preview / "geometry.txt").write_text("\n".join(lines) + "\n", encoding="utf8")


# Modeling priors, not vendor specifications. Keep purchased assemblies
# together so embedded connectors and motor internals are not counted twice.
DENSITY = {
    "aluminum": 2700,
    "carbon_plate": 1550,
    "steel": 7850,
    "polymer": 1120,
    "omni_composite": 1510,
    "fixed_payload": 1250,
}
MATERIAL = {
    "aluminum": {16, 163, 88, 31, 228, 215, 144, 212, 139, 101, 191, 160, 14, 126, 131, 134},
    "carbon_plate": {185, 12, 122, 188, 231, 179, 79, 195, 25, 121, 43, 189, 75, 35, 90, 225},
    "steel": {56, 127, 158, 223, 170},
    "polymer": {149},
    "omni_composite": {67},
    "fixed_payload": {58},
}
LUMPS = {
    2: 0.365,
    57: 0.365,
    104: 0.47,
    190: 0.65,
    40: 0.10,
    118: 0.035,
    78: 0.20,
    128: 0.10,
    96: 0.19,
    45: 0.18,
}
ASSEMBLIES = {
    2: "Drive motor",
    67: "Twin-row omni",
    190: "Battery",
    40: "Battery rack",
    118: "Distribution board",
    58: "Fixed upper load",
}
STEER_PLATES = {189, 195}
STEER_CARRIER = {14, 31, 88, 104, 122, 158, 179, 188, 215, 228, 231}
OMNI_CARRIER = {57, 75, 131}
DROP = {(37, 189)}  # extra root occurrence overlaps the installed front-left plate


def partition(o, point):
    """Return physical group, accounting unit and occurrence id of that unit."""
    k = o.pid
    if k in (45, 225):
        return "Frame", k, o.usage
    unit = next((n for n in o.path if n in ASSEMBLIES), k)
    key = o.usage[: o.path.index(unit)]
    if unit == 67 or (62 in o.path and k in {149, 79, 139, 212}):
        return "Wheel" + str(corner(point)), unit, key
    slider = (k == 127 and 100 not in o.path) or (k == 56 and 100 in o.path)
    if 62 in o.path or slider or k in STEER_CARRIER | OMNI_CARRIER | STEER_PLATES:
        return "Carrier" + str(corner(point)), unit, key
    return "Frame", unit, key


def extent(points):
    return np.stack((points.min(0), points.max(0)))


def box_inertia(mass, bounds):
    d2 = np.diff(bounds, axis=0)[0] ** 2
    return mass * np.diag(d2.sum() - d2) / 12


def budget(buckets, parts, wheels):
    """Scale integrated B-rep moments before combining at each group's COM."""
    materials = {k: m for m, ids in MATERIAL.items() for k in ids}
    summary, detail, records = {}, [], defaultdict(list)
    sections = defaultdict(list)
    for (group, k, usage), items in buckets.items():
        solid = [(v, c, I) for v, c, I, _, _ in items if v > 0]
        vol = sum(v for v, _, _ in solid)
        kind = materials.get(k, "lump")
        mass = LUMPS[k] if kind == "lump" else DENSITY[kind] * vol
        if mass <= 0:
            raise ValueError(f"No mass for p{k}")
        if k in {190, 40, 128}:
            # Empty battery shell, rack and surface-only electronics.
            b = extent(np.vstack([a for _, _, _, a, _ in items]))
            center = b.mean(0)
            inertia = box_inertia(mass, b)
            method = "uniform_box"
        else:
            center = sum(v * c for v, c, _ in solid) / vol
            inertia = sum(I + v * shift(c - center) for v, c, I in solid) * (mass / vol)
            method = "closed_solids"
        record = (mass, center, inertia)
        records[group].append(record)
        sections["fixed_upper" if k in {58, 45, 225} else "chassis_only"].append(record)
        pid = f"p{k}"
        label = ASSEMBLIES[k] if k in ASSEMBLIES else parts[k].name
        d = summary.setdefault(
            pid,
            {
                "name": label,
                "count": 0,
                "kind": kind,
                "unit_kg": mass,
                "volume_m3": vol,
                "mass_kg": 0.0,
                "moment_basis": method,
                "leaves_per_unit": len(items),
                "visual": any(visible for *_, visible in items),
            },
        )
        d["count"] += 1
        d["mass_kg"] += mass
        detail.append(
            {"id": "/".join(map(str, usage)), "part": pid, "group": group, "center_m": center, "kg": mass}
        )
    groups = {}
    for name, rec in records.items():
        ref = ZERO if name == "Frame" else wheels[int(name[-1])]["hub_m"]
        groups[name] = combine(rec, ref)
        if name.startswith("Wheel"):
            w = wheels[int(name[-1])]
            axis = w["spin_axis"]
            groups[name].update(
                spin_inertia=sum(axis @ (I + m * shift(c - ref)) @ axis for m, c, I in rec), spin_axis=axis
            )
    total = combine(list(chain.from_iterable(records.values())), ZERO)
    return groups, {
        "hash": HASH,
        "total": total,
        "parts": summary,
        "instances": detail,
        "sections": {name: combine(rec, ZERO) for name, rec in sections.items()},
        "density_kg_m3": DENSITY,
        "assumptions": [
            "All masses are estimates. Volume is from positive closed STEP solids in each accounting unit before visual reduction. No subtraction of assembly overlaps.",
            "Density assignments, drive motor and battery priors follow the cross profiles by analogy. Other lump masses and effective fixed load density are simulation assumptions.",
            "Each pN is either a leaf or a disjoint assembly counted once per instance. p58 is a single fixed load excluding p45 and p225. Empty cases p190/p40 and p128 use the center and inertia of a filled retained bounding box.",
            "Instance centers and total are vehicle-relative. Tensors about COM in vehicle axes [xx,yy,zz,xy,xz,yz], kg m^2. Group COM relative to its GLB node. Spin inertia about the axle through the hub.",
        ],
    }


# Triangle caps per unique part. Omit concealed hardware from the visual LOD.
# Color is an authored material palette. No textures or external dependencies.
SLATE = "35485c"
PLATE = "243448"
ALLOY = "a5bac8"
TEAL = "15958f"
GOLD = "f1a645"
RUBBER = "262d38"
IVORY = "e0e7e9"
LOD = {
    16: (530, ALLOY),
    163: (530, ALLOY),
    185: (980, PLATE),
    12: (300, SLATE),
    56: (160, ALLOY),
    127: (180, TEAL),
    122: (200, SLATE),
    88: (48, GOLD),
    188: (300, PLATE),
    158: (110, ALLOY),
    31: (140, SLATE),
    228: (110, ALLOY),
    231: (240, SLATE),
    179: (240, PLATE),
    215: (100, SLATE),
    144: (270, ALLOY),
    212: (360, GOLD),
    139: (190, ALLOY),
    79: (700, TEAL),
    149: (1000, RUBBER),
    223: (100, ALLOY),
    170: (100, ALLOY),
    195: (220, SLATE),
    101: (200, ALLOY),
    191: (180, SLATE),
    96: (1450, IVORY),
    25: (320, PLATE),
    160: (120, ALLOY),
    121: (410, SLATE),
    14: (72, GOLD),
    126: (90, ALLOY),
    57: (1050, SLATE),
    111: (104, RUBBER),
    227: (460, ALLOY),
    155: (570, TEAL),
    181: (240, ALLOY),
    69: (390, GOLD),
    104: (1000, SLATE),
    43: (430, PLATE),
    189: (260, SLATE),
    75: (430, SLATE),
    131: (320, ALLOY),
    78: (520, SLATE),
    134: (100, ALLOY),
    35: (410, GOLD),
    90: (300, PLATE),
    45: (1650, "183346"),
    225: (640, TEAL),
    9: (450, SLATE),
    107: (450, SLATE),
    116: (400, PLATE),
    187: (120, ALLOY),
    98: (120, ALLOY),
    221: (280, SLATE),
    74: (240, ALLOY),
    113: (80, SLATE),
    178: (180, TEAL),
    211: (100, PLATE),
    128: (360, SLATE),
}


def simplify(v, f, limit):
    if len(f) > limit:
        indices = np.ascontiguousarray(f.ravel(), dtype="u4")
        out = np.empty_like(indices)
        n = meshoptimizer.simplify(
            out,
            indices,
            np.ascontiguousarray(v, dtype="f4"),
            target_index_count=limit * 3,
            target_error=1.0,
        )
        f = out[:n].reshape(-1, 3)
    a, b, c = v[f].transpose(1, 0, 2)
    good = np.linalg.norm(np.cross(b - a, c - a), axis=1) > 1e-12
    # Edge collapses can leave pairs of identical triangles with opposite
    # winding on thin features. One double-sided face is enough.
    f = f[good]
    _, unique = np.unique(np.sort(f, axis=1), axis=0, return_index=True)
    idx, inv = np.unique(f[np.sort(unique)], return_inverse=True)
    return v[idx], inv.reshape(-1, 3)


def collision_region(o, group, center):
    if 58 in o.path:
        return "upper"
    if group != "Frame":
        return group
    if o.pid == 35:
        return "rim"
    if 39 in o.path:
        return "panel" + str(int(np.argmax([center[0], center[1], -center[0], -center[1]])))
    if o.pid == 56:
        return "rails" + str(corner(center))
    if o.pid in {43, 25, 160, 127} or 190 in o.path or 40 in o.path:
        return "deck"
    return "base"


def assemble(occurrences, parts, origin, wheels):
    buckets, scene, regions = defaultdict(list), defaultdict(list), defaultdict(list)
    raw, geometry = [], {}
    count = 0
    for o in occurrences:
        if o.pid not in parts:
            continue
        k = o.pid
        part = parts[k]
        v, f = part.v, part.f
        p = o.p - origin
        raw.append(extent(v @ o.R.T + p))
        count += len(f)
        if o.path in DROP or (2 in o.path and k in {26, 84, 124}):
            continue
        if k == 128:  # retain the housing, not the two unattached plug ends
            f = f[(np.abs(v[f, 2]) < 0.060).all(axis=1)]
            idx, inv = np.unique(f, return_inverse=True)
            v, f = v[idx], inv.reshape(-1, 3)
        group, unit, key = partition(o, p + o.R @ part.bounds.mean(0))
        ref = ZERO
        if group != "Frame":
            w = wheels[int(group[-1])]
            ref = w["hub_m"]
            if 62 in o.path:
                p = p + UP * w["level_delta_m"]
            if k in STEER_PLATES:  # bore centers at local x=y=0
                p[2] = ref[2]
        points = v @ o.R.T + p
        center = o.R @ part.center + p
        regions[collision_region(o, group, points.mean(0))].append(points)
        if k not in geometry:
            limit, color = LOD.get(k, (0, None))
            if unit == 58:
                # One inert load. Allocate triangles to its exterior by size.
                span = np.linalg.norm(np.ptp(v, axis=0))
                limit = int(min(1600, 4200 * span)) if span > 0.040 else 0
                color = IVORY if span > 0.29 else SLATE if span > 0.16 else "8194a6"
            if limit:
                geometry[k] = (*simplify(v, f, limit), color)
            else:
                geometry[k] = None
        if geometry[k] is not None:
            vertices, faces, color = geometry[k]
            scene[group].append((vertices @ o.R.T + p - ref, faces, color))
        buckets[group, unit, key].append(
            (part.vol, center, o.R @ part.tensor @ o.R.T, extent(points), geometry[k] is not None)
        )
    groups, ledger = budget(buckets, parts, wheels)
    ledger.update(
        origin_flu_m=origin,
        source_bounds_m=extent(np.vstack(raw)),
        source_triangles=count,
        source_occurrences=len(raw),
        excluded=[
            "Extra root plate p189 overlapping installed plate.",
            "Free leads p26/84/124 in p2. Only central housing retained for p128.",
        ],
    )
    return scene, groups, ledger, {k: np.vstack(v) for k, v in regions.items()}


def radius_xy(v):
    return np.linalg.norm(v[:, :2], axis=1).max()


def collision(regions, wheels, floor):
    """AABB union for the non-spinning bodies. Bound thin curved corner
    bumpers using a central square plus strips clipped by their outer radius.
    """
    pad = 0.001
    boxes = []

    def add(name, lo, hi):
        boxes.append(
            {
                "name": name,
                "pos": (lo + hi) / 2,
                "size": (hi - lo) / 2 + pad,
                "group": name if name.startswith("Carrier") else "Frame",
            }
        )

    for name, points in regions.items():
        if name not in {"rim", "upper"} and not name.startswith("Wheel"):
            add(name, *extent(points))
    rim = regions["rim"]
    r = radius_xy(rim)
    z0, z1 = rim[:, 2].min(), rim[:, 2].max()
    h = r / np.sqrt(2)
    add("rim", np.array([-h, -h, z0]), np.array([h, h, z1]))
    a = abs(rim[:, :2]).max()
    edges = np.linspace(h, a, 3)
    for j, (lo, hi) in enumerate(pairwise(edges)):
        y = np.sqrt(r * r - lo * lo)
        for i in range(4):
            xy = np.array([[lo, -y], [hi, y]])
            if i % 2:
                xy = xy[:, ::-1]
            if i >= 2:
                xy = -xy[::-1]
            add(f"rim{i}_{j}", np.r_[xy[0], z0], np.r_[xy[1], z1])
    chassis_count = len(boxes)
    add("upper", *extent(regions["upper"]))

    shell = np.vstack([v for k, v in regions.items() if k != "upper"])
    complete = np.vstack((shell, regions["upper"]))
    clearance = min(v[:, 2].min() for k, v in regions.items() if not k.startswith("Wheel")) - floor
    # Include solid wheel hardware and its entire revolution, not just
    # contact widths or the particular roller phases in the drawing.
    swept = []
    for w in wheels:
        axis, roll, hub = w["spin_axis"], w["roll_direction"], w["hub_m"]
        rel = regions["Wheel" + str(w["index"])] - hub
        axial = rel @ axis
        radial = np.linalg.norm(rel - np.outer(axial, axis), axis=1)
        if radial.max() > w["radius_m"] + 0.0001:
            raise ValueError("Spinning geometry exceeds the rolling radius")
        half = max(abs(axial).max(), w["width_m"] / 2)
        w["swept_half_width_m"] = half
        for s, t, u in product([-1, 1], repeat=3):
            swept.append(hub + axis * s * half + w["radius_m"] * (t * roll + u * UP))
    corners = np.vstack([b["pos"] + np.array(list(product([-1, 1], repeat=3))) * b["size"] for b in boxes])
    combined = np.vstack((corners, swept))
    if clearance <= pad or radius_xy(complete) > radius_xy(combined):
        raise ValueError("Inconsistent floor or collision envelope")

    def describe(v):
        return {"bounds_m": extent(v), "radius_m": radius_xy(v)}

    envelope = {
        "chassis": describe(shell),
        "whole": describe(complete),
        "chassis_height_m": shell[:, 2].max() - floor,
        "collision_clearance_m": clearance - pad,
        "conservative": describe(combined),
        "height_m": complete[:, 2].max() - floor,
        "box_padding_m": pad,
        "chassis_box_count": chassis_count,
        "definition": "Vehicle-relative AABBs and XY radii about the origin. First chassis_box_count boxes cover chassis plus carriers. Remaining boxes cover fixed load. All sizes are half extents. Add the four wheel cylinders. Conservative includes padded box corners and full wheel revolutions at fixed steering and nominal ride height.",
    }
    return boxes, envelope, clearance


def glb(scene, wheels, *, poses=None, generator="Sentry CAD", limit=90000):
    """One indexed primitive per rigid group. Store linear vertex colors so
    six copies cost 54 batches with a single shared double-sided material.
    """
    blob, views, accessors, nodes, meshes = bytearray(), [], [], [], []

    def buffer(a, kind, component):
        views.append(
            {
                "buffer": 0,
                "byteOffset": len(blob),
                "byteLength": a.nbytes,
                "target": 34963 if kind == "SCALAR" else 34962,
            }
        )
        blob.extend(a.tobytes())
        blob.extend(b"\0" * (-len(blob) % 4))
        acc = {"bufferView": len(views) - 1, "type": kind, "componentType": component, "count": len(a)}
        if kind == "VEC3":
            acc.update(min=a.min(0).tolist(), max=a.max(0).tolist())
        if component == 5121:
            acc.update(normalized=True)
        accessors.append(acc)
        return len(accessors) - 1

    cost = {}
    for name, batches in sorted(scene.items()):
        position, colors, indices = [], [], []
        offset = 0
        for v, f, color in batches:
            rgb = np.frombuffer(bytes.fromhex(color), dtype="u1") / 255.0
            linear = np.where(rgb <= 0.04045, rgb / 12.92, ((rgb + 0.055) / 1.055) ** 2.4)
            position.append(v)
            colors.append(np.tile(np.rint(np.r_[linear, 1.0] * 255), (len(v), 1)))
            indices.append(f + offset)
            offset += len(v)
        if offset >= 65535:
            raise ValueError(f"{name} exceeds 16-bit index budget")
        xyz = np.vstack(position).astype("<f4")
        ix = np.vstack(indices).astype("<u2").ravel()
        attributes = {
            "POSITION": buffer(xyz, "VEC3", 5126),
            "COLOR_0": buffer(np.vstack(colors).astype("u1"), "VEC4", 5121),
        }
        primitive = {"attributes": attributes, "indices": buffer(ix, "SCALAR", 5123), "material": 0}
        node = {"name": name, "mesh": len(meshes)}
        if poses and name in poses:
            node.update(poses[name])
        elif name != "Frame":
            w = wheels[int(name[-1])]
            node.update(translation=clean(w["hub_m"]))
            if name.startswith("Wheel"):
                node.update(extras={"spin_axis": clean(w["spin_axis"])})
        nodes.append(node)
        meshes.append({"name": name, "primitives": [primitive]})
        cost[name] = len(ix) // 3
    if len(nodes) != 9 + len(poses or {}) or sum(cost.values()) > limit:
        raise ValueError("Unexpected GLB topology or triangle budget")
    material = {
        "name": "Paint",
        "doubleSided": True,
        "pbrMetallicRoughness": {"metallicFactor": 0.12, "roughnessFactor": 0.72},
    }
    doc = {
        "asset": {"version": "2.0", "generator": generator + " / metres, +X forward +Y left +Z up"},
        "scene": 0,
        "scenes": [{"nodes": list(range(len(nodes)))}],
        "nodes": nodes,
        "meshes": meshes,
        "materials": [material],
        "accessors": accessors,
        "bufferViews": views,
        "buffers": [{"byteLength": len(blob)}],
    }
    header = json.dumps(doc, separators=(",", ":"), allow_nan=False).encode()
    header += b" " * (-len(header) % 4)
    data = (
        struct.pack("<4sIII4s", b"glTF", 2, len(header) + len(blob) + 28, len(header), b"JSON")
        + header
        + struct.pack("<I4s", len(blob), b"BIN\0")
        + blob
    )
    return data, {
        "bytes": len(data),
        "sha256": sha256(data).hexdigest(),
        "triangles": sum(cost.values()),
        "by_group": cost,
        "triangles_six_copies": 6 * sum(cost.values()),
        "primitives_per_copy": len(nodes),
    }


def build(occurrences, parts, dest, preview):
    origin, wheels, floor, mount = measure(occurrences, parts)
    write_summary(preview, wheels, floor, mount)
    scene, groups, ledger, regions = assemble(occurrences, parts, origin, wheels)
    boxes, envelope, clearance = collision(regions, wheels, floor)
    data, stats = glb(scene, wheels)
    total = ledger["total"]
    ledger["glb"] = stats
    chassis = {
        "name": "哨兵",
        "mass_kg": total["mass_kg"],
        "com_m": total["com_m"],
        "mass_scope": "Complete vehicle including fixed load. See budget.sections for chassis alone.",
        "motor_count": 4,
        "steering_motor_count": 2,
        "hubs": [w["hub_m"] for w in wheels],
        "half_wheelbase_m": np.mean([abs(w["hub_m"][0]) for w in wheels]),
        "half_track_m": np.mean([abs(w["hub_m"][1]) for w in wheels]),
        "radii_m": [w["radius_m"] for w in wheels],
        "widths_m": [w["width_m"] for w in wheels],
        "ground_z_m": floor,
        "ground_clearance_m": clearance,
        "nominal_origin_height_m": -floor,
    }
    spec = {
        "hash": HASH,
        "units": "m, kg, s",
        "evidence": {
            "measured": "p67 omni local Y, p111 roller placement circles and B-rep radius. p149 tire local Y and contact bounds, p79 side plate thickness. p104 motor centers for vertical pivots. p45 sensor housing pose. Bounds from full-resolution 0.22 mm CAD tessellation.",
            "assumed": "Forward side, positive axle signs, rigid membership, common wheel contact plane, fixed upper pose, sensor boresight, material colors, collision proxies and inertial estimates. The source does not specify steering travel or roller dynamics.",
        },
        "basis": {
            "vehicle": "+X forward (opposite battery), +Y left, +Z up. Origin on deck p121 centerline in XY, 65 mm above mean omni hub height.",
            "step_to_vehicle": "(x,-z,y) * 0.001 - origin_flu_m before ride-height correction",
            "origin_flu_m": origin,
            "glb": "Same Z-up metres. Frame is vehicle-local. WheelN and CarrierN have hub-local vertices in vehicle axes and absolute node translations to leveled hubs. Apply each translation once.",
            "wheels": "FR, FL, RL, RR. Track and wheelbase are averages. Use individual hubs, axes and radii. Roll = spin_axis cross +Z. Positive spin by right-hand rule. Steering axes vertically through steering_pivot_xy_m. Roller rows rotate as a single visual wheel.",
            "inertia": "COM relative to node, tensor about COM in vehicle axes, kg m^2 [xx,yy,zz,xy,xz,yz]. Wheel spin_inertia about hub in kg m^2.",
        },
        "chassis": chassis,
        "wheels": wheels,
        "groups": groups,
        "boxes": boxes,
        "envelope": envelope,
        "odin1": mount,
        "suspension": {
            "stiffness": 3500,
            "damping": 95,
            "travel": [-0.008, 0.012],
            "axis": UP,
            "assumption": "Independent preloaded vertical slides at nominal ride height. N/m and N s/m from cross by analogy. Travel limits in m are illustrative. No spring rates or preload measured. Steering tires and brackets leveled by aligning p62 axles and p189/p195 bore centers to the common contact plane plus tire radius. Carrier membership inferred from rails, blocks and motor mounts.",
        },
    }
    report = [
        f"Chassis height {envelope['chassis']['bounds_m'][1, 2] - floor:.6f} m, whole height {envelope['height_m']:.6f} m.",
        f"Clearance below non-spinning hardware {clearance:.6f} m before 1 mm box padding.",
        f"Rigid radius {envelope['whole']['radius_m']:.6f} m. Conservative nominal radius {envelope['conservative']['radius_m']:.7f} m.",
        f"Conservative bounds (m) {fmt_bounds(envelope['conservative']['bounds_m'])}.",
        f"Raw STEP mesh bounds (m) {fmt_bounds(ledger['source_bounds_m'])}. Loose leads omitted.",
        f"Estimated {total['mass_kg']:.5f} kg, COM (m) {np.round(total['com_m'], 7).tolist()}. Density and purchased-unit masses assumed.",
        f"GLB {stats['bytes']} bytes, {stats['triangles']} triangles, {stats['primitives_per_copy']} primitives. Six copies {stats['triangles_six_copies']} triangles.",
    ]
    write_summary(preview, wheels, floor, mount, report)
    dest.mkdir(parents=True, exist_ok=True)
    (dest / "sentry.glb").write_bytes(data)
    for name, obj in [("model", spec), ("budget", ledger)]:
        (dest / f"sentry-{name}.json").write_text(
            json.dumps(clean(obj), ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf8"
        )
    print("\n".join(report))


def fmt_bounds(b):
    return str(b.round(7).tolist())


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("step", type=Path)
    parser.add_argument("--dest", type=Path, default=ROOT / "local-models")
    parser.add_argument("--preview", type=Path, default=Path("/tmp/sentry-cad-preview"))
    args = parser.parse_args()
    build(*extract(args.step), args.dest, args.preview)
    from tools.preview_sentry import render

    render(args.dest, args.preview)
