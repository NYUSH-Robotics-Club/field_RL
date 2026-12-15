"""Read back the nine-node GLB and draw the Stage 1 diagnostics, CPU only.

Run with the isolated CAD interpreter as python -B -m tools.preview_sentry.
"""

import json
import struct
from hashlib import sha256
from itertools import product
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFilter, ImageFont

ROOT = Path(__file__).resolve().parents[1]
VIEWS = {
    "front": ([1, 0, 0], [0, 0, 1], "Front", "Looking along -X"),
    "side": ([0, -1, 0], [0, 0, 1], "Right side", "Looking along +Y"),
    "top": ([0, 0, 1], [1, 0, 0], "Top", "Forward points up"),
    "perspective": ([1.3, -1, 0.82], [0, 0, 1], "Perspective", "Front right"),
}
SCALE = 2
W, H = 1440 * SCALE, 1360 * SCALE
INK = "#172f46"
BLUE = "#2b76bc"
ORANGE = "#d76c21"
PINK = "#c52c65"
GREEN = "#00856d"


def read_glb(dest, spec):
    raw = (dest / "sentry.glb").read_bytes()
    stats = json.loads((dest / "sentry-budget.json").read_text())["glb"]
    magic, version, n, size, tag = struct.unpack_from("<4sIII4s", raw)
    if (magic, version, n, tag) != (b"glTF", 2, len(raw), b"JSON") or sha256(raw).hexdigest() != stats[
        "sha256"
    ]:
        raise ValueError("Invalid GLB or mismatched budget")
    doc = json.loads(raw[20 : 20 + size])
    binary = memoryview(raw)[28 + size :]

    def get(k):
        a = doc["accessors"][k]
        view = doc["bufferViews"][a["bufferView"]]
        dt = {5126: "<f4", 5121: "u1", 5123: "<u2"}[a["componentType"]]
        data = binary[view["byteOffset"] : view["byteOffset"] + view["byteLength"]]
        return np.frombuffer(data, dtype=dt).reshape(a["count"], -1)

    tris, paint = [], []
    if {n["name"] for n in doc["nodes"]} != set(spec["groups"]):
        raise ValueError("GLB and model group names differ")
    for node in doc["nodes"]:
        name = node["name"]
        t = node.get("translation", [0, 0, 0])
        if name != "Frame" and t != spec["chassis"]["hubs"][int(name[-1])]:
            raise ValueError(f"Incorrect pivot {name}")
        (primitive,) = doc["meshes"][node["mesh"]]["primitives"]
        v = get(primitive["attributes"]["POSITION"]) + t
        f = get(primitive["indices"]).reshape(-1, 3)
        c = get(primitive["attributes"]["COLOR_0"])
        if len(f) != stats["by_group"][name] or not np.isfinite(v).all():
            raise ValueError(f"Invalid mesh {name}")
        tris.append(v[f])
        paint.append(c[f[:, 0], :3] / 255.0)
    return np.vstack(tris), np.vstack(paint)


def unit(v):
    return v / np.linalg.norm(v)


def raster(points, colors):
    """Depth test in screen space, using reciprocal depth for perspective."""
    buf = np.full((H, W), -np.inf, dtype="f4")
    image = np.full((H, W, 3), [242, 246, 249], dtype="u1")
    b0 = np.maximum(np.ceil(points.min(1)[:, :2]).astype(int), 0)
    b1 = np.minimum(np.floor(points.max(1)[:, :2]).astype(int) + 1, [W, H])
    a, b, c = points.transpose(1, 0, 2)
    e, f = b - a, c - a
    det = e[:, 0] * f[:, 1] - e[:, 1] * f[:, 0]
    visible = ((b1 > b0).all(1)) & (np.abs(det) > 1e-6)
    for i in np.flatnonzero(visible):
        x, y = b0[i]
        r, s = b1[i]
        dx = np.arange(x, r) - a[i, 0]
        dy = np.arange(y, s)[:, None] - a[i, 1]
        u = (dx * f[i, 1] - dy * f[i, 0]) / det[i]
        v = (dy * e[i, 0] - dx * e[i, 1]) / det[i]
        z = a[i, 2] + u * e[i, 2] + v * f[i, 2]
        depth = buf[y:s, x:r]
        mask = (u >= 0) & (v >= 0) & (u + v <= 1) & (z > depth)
        depth[mask] = z[mask]
        image[y:s, x:r][mask] = colors[i]
    return Image.fromarray(image)


def draw_view(view, tri, paint, spec):
    normal, vertical, title, sub = VIEWS[view]
    camera = unit(np.array(normal))
    right = unit(np.cross(vertical, camera))
    basis = np.stack((right, -np.cross(camera, right), camera))
    center = np.array([0.0, 0.0, np.mean(spec["envelope"]["whole"]["bounds_m"], 0)[2]])
    zoom = {"top": 1410, "perspective": 1280}.get(view, 1720) * SCALE

    def project(v):
        p = (np.asarray(v) - center) @ basis.T
        if view == "perspective":
            p[..., 2] = 1 / (1 - p[..., 2] / 1.7)
            p[..., :2] *= p[..., 2, None]
        p[..., :2] = p[..., :2] * zoom + [W / 2, H * (0.48 if view == "perspective" else 0.506)]
        return p

    pts = project(tri)
    a, b, c = tri.transpose(1, 0, 2)
    normals = np.cross(b - a, c - a)
    normals /= np.maximum(np.linalg.norm(normals, axis=1)[:, None], 1e-12)
    normals[(normals @ camera) < 0] *= -1
    key = unit(np.array([0.3, -0.45, 0.95]) + 0.5 * camera - 0.28 * right)
    light = 0.38 + 0.72 * np.maximum(0, normals @ key) + 0.15 * np.maximum(0, normals @ right)
    colors = np.minimum(255, 255 * (paint * light[:, None]) ** (1 / 2.2)).astype("u1")
    img = raster(pts, colors)
    draw = ImageDraw.Draw(img, "RGBA")

    def text(x, y, s, size=22, fill=INK, anchor="lm"):
        draw.text(
            (x * SCALE, y * SCALE),
            s,
            fill=fill,
            font=ImageFont.load_default(size=size * SCALE),
            anchor=anchor,
        )

    def line(points, color, width=2):
        q = project(points)[:, :2]
        draw.line([tuple(row) for row in q], fill=color, width=max(1, round(width * SCALE)))

    def arrow(a, b, color):
        line([a, b], "#ffffffdc", 5)
        line([a, b], color, 3)
        start, end = project([a, b])[:, :2]
        if np.linalg.norm(end - start) > 16 * SCALE:
            d = unit(end - start) * SCALE
            perp = np.array([-d[1], d[0]])
            draw.polygon(
                [tuple(end), tuple(end - 15 * d + 6 * perp), tuple(end - 15 * d - 6 * perp)], fill=color
            )

    floor = spec["chassis"]["ground_z_m"]
    radius = spec["envelope"]["conservative"]["radius_m"]
    if view in ("top", "perspective"):
        t = np.linspace(0, 2 * np.pi, 257)
        line(np.c_[radius * np.cos(t), radius * np.sin(t), np.full(len(t), floor)], INK + "88", 1.4)
    else:
        ground = np.array([0, 0, floor])
        line([ground - 0.365 * right, ground + 0.365 * right], INK + "99")
    corners = np.array(list(product((-1, 1), repeat=3)))
    for box in spec["boxes"]:
        carrier = box["group"] != "Frame"
        col = ORANGE if carrier else BLUE
        verts = box["pos"] + box["size"] * corners
        for i in range(8):
            for j in (1, 2, 4):
                if not i & j:
                    line(verts[[i, i + j]], col + ("98" if carrier else "60"), 1.5 if carrier else 1.2)
    sensor = spec["odin1"]
    origin = np.array(sensor["mount_m"])
    arrow(origin, origin + 0.109 * np.array(sensor["forward"]), GREEN)
    for w in spec["wheels"]:
        p = np.array(w["hub_m"])
        axis = np.array(w["spin_axis"])
        roll = np.array(w["roll_direction"])
        t = np.linspace(0, 2 * np.pi, 100)
        ring = w["radius_m"] * (np.outer(np.cos(t), roll) + np.outer(np.sin(t), [0, 0, 1]))
        for sign in (-1, 1):
            line(p + ring + sign * axis * w["width_m"] / 2, PINK + "92", 1.3)
        line([p - 0.058 * axis, p + 0.058 * axis], "#ffffffdc", 5)
        line([p - 0.058 * axis, p + 0.058 * axis], PINK, 2.7)
        if view == "top":
            arrow(p, p + roll * 0.09, INK)
        x, y = project(p)[:2] / SCALE
        draw.ellipse(
            tuple(v * SCALE for v in [x - 15, y - 15, x + 15, y + 15]),
            fill=PINK,
            outline="white",
            width=2 * SCALE,
        )
        text(x, y, str(w["index"]), 19, "white", "mm")
    text(60, 48, "SENTRY    /    STAGE 1", 20, BLUE)
    text(400, 48, sub.upper(), 20, BLUE)
    text(60, 101, title, 48)
    if view == "top":
        text(400, 103, "Black arrows show positive roll", 22, INK)
    text(
        1380, 52, f"Ground clearance   {spec['chassis']['ground_clearance_m'] * 1000:.1f} mm", 24, INK, "rm"
    )
    text(1380, 98, f"Nominal envelope   R {radius * 1000:.1f} mm", 24, INK, "rm")
    for x, label, col in [
        (62, "Fixed boxes", BLUE),
        (330, "Carriers", ORANGE),
        (557, "Hubs and tires", PINK),
        (856, "Odin1", GREEN),
        (1070, "+X forward   +Y left   +Z up", INK),
    ]:
        draw.line([(x * SCALE, 1294 * SCALE), ((x + 32) * SCALE, 1294 * SCALE)], fill=col, width=5 * SCALE)
        text(x + 45, 1294, label, 23, col)
    return img.resize((W // SCALE, H // SCALE), Image.Resampling.LANCZOS).filter(
        ImageFilter.UnsharpMask(1, 55, 3)
    )


def render(dest, preview):
    spec = json.loads((dest / "sentry-model.json").read_text())
    tri, paint = read_glb(dest, spec)
    preview.mkdir(parents=True, exist_ok=True)
    for key in VIEWS:
        image = draw_view(key, tri, paint, spec)
        image.save(preview / (key + ".png"))
        print("Rendered", key, flush=True)


if __name__ == "__main__":
    render(ROOT / "local-models", Path("/tmp/sentry-cad-preview"))
