"""CrossTunnel upper-assembly tree tools.

Splits the merged upper-structure mesh (GLB node "Surface_cad1ee") into the
kinematic parts of the turret and checks the hand-written assembly definition
in local-models/cross-turret-assembly.json against the real geometry.

Component numbering is canonical: components are numbered by the order of
their first triangle in the index buffer. The browser re-implements the same
rule, so ids in the definition file are stable across Python and JavaScript.
"""
from __future__ import annotations

import argparse
import json
import pathlib
import struct

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parent.parent
GLB = ROOT / "local-models" / "cross.glb"
DEFINITION = ROOT / "local-models" / "cross-turret-assembly.json"
UPPER_NODE = "Surface_cad1ee"
TOL = 1e-6


def load_glb(path: pathlib.Path = GLB):
    raw = path.read_bytes()
    json_len = struct.unpack_from("<I", raw, 12)[0]
    gltf = json.loads(raw[20:20 + json_len])
    base = 20 + json_len + 8

    def accessor(index: int) -> np.ndarray:
        acc = gltf["accessors"][index]
        view = gltf["bufferViews"][acc["bufferView"]]
        offset = base + view.get("byteOffset", 0) + acc.get("byteOffset", 0)
        width = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4}[acc["type"]]
        dtype = {5126: np.float32, 5125: np.uint32, 5123: np.uint16, 5121: np.uint8}[acc["componentType"]]
        data = np.frombuffer(raw, dtype=dtype, count=acc["count"] * width, offset=offset)
        return data.reshape(acc["count"], width)

    return gltf, accessor


def upper_mesh(path: pathlib.Path = GLB):
    gltf, accessor = load_glb(path)
    node = next(n for n in gltf["nodes"] if n.get("name") == UPPER_NODE)
    primitive = gltf["meshes"][node["mesh"]]["primitives"][0]
    position = accessor(primitive["attributes"]["POSITION"]).astype(np.float64)
    index = accessor(primitive["indices"]).reshape(-1).astype(np.int64)
    return position, index


def connected_components(position: np.ndarray, index: np.ndarray):
    """Return (component id per triangle corner, bounds, triangle counts)."""
    parent = np.arange(len(position), dtype=np.int64)

    def find(x: int) -> int:
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x

    for start in range(0, len(index), 3):
        a = find(index[start])
        b = find(index[start + 1])
        c = find(index[start + 2])
        if a != b:
            parent[b] = a
        a = find(index[start])
        if a != c:
            parent[c] = a

    corners = index[start::1][:0]  # placeholder for clarity
    roots = np.array([find(int(i)) for i in index], dtype=np.int64)
    order: dict[int, int] = {}
    ids = np.empty(len(roots), dtype=np.int64)
    for corner, root in enumerate(roots):
        if root not in order:
            order[root] = len(order)
        ids[corner] = order[root]
    count = len(order)

    tri = ids.reshape(-1, 3)
    lo = np.full((count, 3), np.inf)
    hi = np.full((count, 3), -np.inf)
    tris = np.zeros(count, dtype=np.int64)
    for axis in range(3):
        for corner in range(3):
            np.minimum.at(lo[:, axis], tri[:, corner], position[index.reshape(-1, 3)[:, corner], axis])
            np.maximum.at(hi[:, axis], tri[:, corner], position[index.reshape(-1, 3)[:, corner], axis])
    np.add.at(tris, tri[:, 0], 1)
    return ids, lo, hi, tris


def box_contains(lo, hi, box) -> bool:
    for axis in range(3):
        if lo[axis] < box[0][axis] - TOL or hi[axis] > box[1][axis] + TOL:
            return False
    return True


def resolve(definition: dict, lo, hi):
    """Expand the definition rules into {part: [component ids]}."""
    parts = definition["parts"]
    assigned: dict[int, str] = {}
    for name in sorted(parts, key=lambda n: parts[n].get("priority", 100)):
        rule = parts[name]["rule"]
        for cid in range(len(lo)):
            if cid in assigned:
                continue  # first matching rule wins, parts are ordered by priority
            if rule["type"] == "box":
                hit = box_contains(lo[cid], hi[cid], rule["box"])
            elif rule["type"] == "z_range":
                hit = rule["z_min"] - TOL <= lo[cid][2] and hi[cid][2] <= rule["z_max"] + TOL
            elif rule["type"] == "always":
                hit = True
            else:
                raise ValueError(f"unknown rule type {rule['type']}")
            if hit:
                assigned[cid] = name
        for cid in parts[name].get("add", []):
            assigned[cid] = name
        for cid in parts[name].get("remove", []):
            if assigned.get(cid) == name:
                del assigned[cid]
    return assigned


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--definition", type=pathlib.Path, default=DEFINITION)
    ap.add_argument("--report", action="store_true", help="print every component and its part")
    args = ap.parse_args()

    position, index = upper_mesh()
    ids, lo, hi, tris = connected_components(position, index)
    definition = json.loads(args.definition.read_text(encoding="utf8"))
    assigned = resolve(definition, lo, hi)

    missing = [c for c in range(len(lo)) if c not in assigned]
    groups: dict[str, list[int]] = {}
    for cid, name in assigned.items():
        groups.setdefault(name, []).append(cid)

    print(f"components: {len(lo)}  assigned: {len(assigned)}  unassigned: {len(missing)}")
    for name in definition["parts"]:
        members = sorted(groups.get(name, []))
        if not members:
            continue
        box_lo = lo[members].min(axis=0)
        box_hi = hi[members].max(axis=0)
        tris_total = int(tris[members].sum())
        print(f"  {name:8s} parts={len(members):4d} tris={tris_total:7d} "
              f"lo={np.round(box_lo, 4).tolist()} hi={np.round(box_hi, 4).tolist()}")
    if missing:
        print("UNASSIGNED:", missing[:40])
    if args.report:
        for cid in range(len(lo)):
            print(f"{cid:4d} {assigned.get(cid, '-'):8s} tris={int(tris[cid]):7d} "
                  f"lo={np.round(lo[cid], 4).tolist()} hi={np.round(hi[cid], 4).tolist()}")
    return 1 if missing else 0


if __name__ == "__main__":
    raise SystemExit(main())
