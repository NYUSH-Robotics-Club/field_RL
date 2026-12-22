"""2027 driving surfaces. Units are metres, radians, XYZ with +Z up.

UL contact primitives follow the checked-in CAD landmark table in fields/.
The browser draws the actual tessellations independently from contact proxies.
UC uses the checksum-pinned reference geometry with synthetic closures removed.
"""
from functools import lru_cache
from hashlib import sha256
import json
from math import pi, tan, radians, cos, copysign
from pathlib import Path
import struct
from weakref import WeakKeyDictionary
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np

FIELDS = Path(__file__).resolve().parents[1] / "fields"
_UC_ANGLE = radians(1.5)
_UC_BANK = tan(_UC_ANGLE)
_UC_START = -.001 - 1.85 * _UC_BANK

# Keep the original mesh definitions for small, independent ray batches.
# Entries expire with their world. Never reconstruct a mesh from rounded poses.
_RAY_ASSETS = WeakKeyDictionary()


def ray_assets(model):
    return _RAY_ASSETS.get(model)


# UL3 ground navigation must exclude the full low passage, even though its
# thin floor marker falls below the height threshold used for obstacles.
UL3_GROUND_EXCLUSIONS = frozenset(f"{side}_{part}" for side in ("red", "blue")
                                  for part in ("passage", "platform"))


def spawns(field: str, *, relief=False) -> list[tuple[float, float, float, float]]:
    """Training grid: red then blue. The third coordinate is floor height."""
    if field == "ul3":
        # The centre vehicle would straddle a 1 mm recessed marking at y=2.72.
        lane = 2.55 if relief else 2.72
        red = [(x, lane, .003, -pi/2) for x in (-4.75, -5.55, -3.95)]
    elif field == "ul1":
        red = [(-2., 2., .001, -pi/4)]
    elif field == "uc":
        red = [(-11.9, -1.85, _UC_START, 0.), (-11.9, 1.85, _UC_START, 0.),
               (-10.6, -1.85, _UC_START, 0.), (-10.6, 1.85, _UC_START, 0.),
               (-9.3, -1.85, _UC_START, 0.)]
    else:
        raise ValueError(f"Unknown field {field!r}")
    return red + [(-x, -y, z, yaw + pi) for x, y, z, yaw in red]


def _numbers(values):
    return " ".join(f"{x:.9g}" for x in values)


def _convex_patches(faces):
    """Merge neighbours only when their union stays convex; never bridge holes."""
    def turn(p,q,r):
        return (q[0]-p[0])*(r[1]-q[1]) - (q[1]-p[1])*(r[0]-q[0])

    polygons = [[tuple(v) for v in face] for face in faces]
    while True:
        edges = {}
        for i, poly in enumerate(polygons):
            for j, a in enumerate(poly):
                b = poly[(j+1) % len(poly)]
                if (b,a) in edges:
                    k, t = edges[b,a]
                    other = polygons[k]
                    # Walk each polygon's boundary except for the shared edge.
                    merged = poly[j+1:] + poly[:j+1] + (other[t:]+other[:t])[2:]
                    if all(turn(merged[m-2], merged[m-1], v) > 0
                           for m,v in enumerate(merged)):
                        polygons[k] = merged
                        polygons.pop(i)
                        break
                edges[a,b] = i,j
            else:
                continue
            break
        else:
            return polygons


@lru_cache(maxsize=1)
def _relief():
    """Read the three top-surface sets from the approved UL3 STEP export."""
    raw = (FIELDS / "ul3.glb").read_bytes()
    source = json.loads((FIELDS / "manifest.json").read_text(encoding="utf-8"))["ul3"]
    if sha256(raw).hexdigest() != source['file_sha256']:
        raise ValueError("Unexpected UL3 CAD export")
    size = struct.unpack_from("<I", raw, 12)[0]
    glb = json.loads(raw[20:20+size])

    def array(index, dtype):
        acc = glb["accessors"][index]
        view = glb["bufferViews"][acc["bufferView"]]
        start = 28 + size + view.get("byteOffset",0) + acc.get("byteOffset",0)
        count = acc["count"] * (3 if acc["type"] == "VEC3" else 1)
        return np.frombuffer(raw, dtype, count, offset=start).reshape(-1,3)

    batches = []
    for obj in glb["meshes"]:
        if obj["name"].startswith("CAD_"):
            for part in obj["primitives"]:
                xyz = array(part["attributes"]["POSITION"], "<f4")
                batches.append(xyz[array(part["indices"], "<u4")])
    triangles = np.concatenate(batches).astype(float)
    # Spawn lettering is recessed to 2 mm; centre and upper marks are raised.
    result = []
    for z, expected in ((.003,82), (.011,32), (.2016,64)):
        top = triangles[np.max(np.abs(triangles[:,:,2]-z),axis=1) < 1e-7]
        if len(top) != expected or np.any(np.cross(top[:,1]-top[:,0], top[:,2]-top[:,0])[:,2] <= 0):
            raise ValueError("Unexpected UL3 relief topology")
        for poly in _convex_patches(top[:,:,:2]):
            color = ("red" if poly[0][0]<0 else "blue") if z == .003 else "edge"
            result.append((poly,z,color))
    return result


def _league(field, bodies, relief=False, mechanisms=''):
    a, b = (6., 4.) if field == "ul3" else (2.5, 2.5)
    geoms, meshes = [], []
    colors = {"deck": ".13 .18 .23 1", "obstacle": ".38 .43 .50 1",
              "edge": ".78 .83 .89 1", "red": ".70 .085 .09 1",
              "blue": ".02 .22 .80 1", "tile": ".24 .31 .38 1"}

    def box(name, x0, y0, z0, x1, y1, z1, color="obstacle", sign=1):
        pos = _numbers((sign*(x0+x1)/2, sign*(y0+y1)/2, (z0+z1)/2))
        size = _numbers(((x1-x0)/2, (y1-y0)/2, (z1-z0)/2))
        mask = ' contype="4097"' if name == 'track' else ''
        geoms.append(f'<geom type="box" name="{name}"{mask} pos="{pos}" size="{size}" rgba="{colors[color]}"/>')

    def hull(name, xyz, color="obstacle"):
        vertices = _numbers(v for p in xyz for v in p)
        meshes.append(f'<mesh name="{name}" vertex="{vertices}"/>')
        mask = ' contype="4097"' if name.endswith('_corner') else ''
        geoms.append(f'<geom name="{name}"{mask} type="mesh" mesh="{name}" rgba="{colors[color]}"/>')

    def prism(name, xy, z0, z1, sign, color="obstacle"):
        hull(name, [(sign*x, sign*y, z) for z in (z0, z1) for x, y in xy], color)

    box("track", -a, -b, -.10, a, b, 0., "deck")
    for sign, side in ((1, "red"), (-1, "blue")):
        box(side+"_end", -a-.3, -b, 0, -a, b, .42, "edge", sign)
        box(side+"_side", -a-.3, b, 0, a+.3, b+.3, .42, "edge", sign)
        if field == "ul1":
            # +Y in the original file is up. The Z axis maps to -Y.
            box(side+"_pad", -2.5, 1.5, 0, -1.5, 2.5, .001, side, sign)
            box(side+"_cap1", -1.353122, -.327817, 0, -1.176346, -.115685, .42, "obstacle", sign)
            box(side+"_cap2", -.610660, .237868, 0, -.433883, .450, .42, "obstacle", sign)
            prism(side+"_diagonal", [(-1.176346, -.327817), (-.610660, .237868),
                                    (-.610660, .450), (-1.176346, -.115685)], 0., .42, sign)
            continue

        # The platform and the narrow back rail are separate. Do not convex-fill
        # the .800 m wide passage between them or the space under its crossbar.
        pad_base = .002 if relief else .003
        box(side+"_pad", -6., 2., 0., -3.5, 4., pad_base, side, sign)
        prism(side+"_corner", [(-6., 3.60), (-5.95, 3.55), (-5.30, 3.55),
                               (-5.25, 3.60), (-5.25, 3.95), (-5.30, 4.),
                               (-5.95, 4.), (-6., 3.95)], 0., .403, sign)
        prism(side+"_platform", [(-3.5, -1.), (-1.5, -1.), (-1.5, 2.98),
                                  (-1.638564, 3.06), (-3.361436, 3.06),
                                  (-3.5, 2.98)], 0., .2, sign)
        prism(side+"_rail", [(-3.5, 4.), (-3.5, 3.94), (-3.361436, 3.86),
                             (-1.638564, 3.86), (-1.5, 3.94), (-1.5, 4.)], 0., .2, sign)
        box(side+"_barrier", -1.65, -.1, .2, -1.5, 1.7, .4, "edge", sign)
        box(side+"_top_pad", -3.1, .2, .2, -1.9, 1.4, .2012, side, sign)
        box(side+"_passage", -3.5, 3.06, 0., -1.5, 3.86, .0005, "deck", sign)
        box(side+"_bridge", -2.675, 3.06, .25, -2.325, 3.86, .27, "edge", sign)
        for i, section in enumerate((
            ((2.92,.2), (2.92,.21), (2.98,.27), (3.06,.27), (3.06,.2)),
            ((3.86,.2), (3.86,.27), (3.94,.27), (4.,.21), (4.,.2)))):
            hull(f"{side}_lip{i}", [(sign*x, sign*y, z) for x in (-2.675,-2.325)
                                     for y,z in section], "edge")
    if field == "ul3":
        box("center_pad", -1.5, -1.5, 0., 1.5, 1.5, .010, "tile")
        if relief:
            for i, (poly, z, color) in enumerate(_relief()):
                # Extend into the substrate to avoid numerically thin convex meshes.
                prism(f"relief_{i}", poly, z-.025, z, 1, color)
    xml = f"""<mujoco model="{field}_2027">
      <compiler angle="radian" autolimits="true"/>
      <option timestep=".002" integrator="implicitfast"/>
      <visual><global offwidth="1920" offheight="1080"/>
        <quality shadowsize="0" offsamples="4"/></visual>
      <asset>{''.join(meshes)}</asset>
      <worldbody><light pos="0 0 9" dir="0 0 -1" directional="true" castshadow="false"/>
       {''.join(geoms)}{bodies}
      </worldbody>{mechanisms}</mujoco>"""
    model = mj.MjModel.from_xml_string(xml)
    if field == 'ul3' and not relief:
        extra = ET.fromstring(f'<root>{mechanisms}</root>').findall('asset/mesh')
        _RAY_ASSETS[model] = ''.join(meshes) + ''.join(ET.tostring(m, encoding='unicode') for m in extra)
    return model


def _align_uc_decks(assets):
    """Place the upper side of 5 mm collision sheets on two surveyed planes.

    The source collision model centres these sheets on the STEP surface.
    Shift only verified classes of coplanar sheets vertically, keeping the XY
    footprint intact, including where the mirrored banks meet. See uc-check.md.
    """
    geoms = ET.fromstring(assets["collision_geoms.xml"])
    meshes = {m.get("name"):m.get("vertex") for m in
              ET.fromstring(assets["collision_assets.xml"]).iter("mesh")}
    counts = [0, 0]
    for g in geoms.iter("geom"):
        if not g.get("name","").startswith("rmuc2027_surface_"):
            continue
        px, py, pz = map(float, g.get("pos").split())
        intercept = pz + abs(py) * _UC_BANK
        deck = int(intercept > .15)
        if abs(intercept - (.299 if deck else -.001)) > 1e-5:
            continue
        w,x,y,z = map(float, g.get("quat", "1 0 0 0").split())
        nx,ny,nz = 2*(x*z+y*w), 2*(y*z-x*w), 1-2*(x*x+y*y)
        if abs(nz)<.999 or abs(nx)>1e-5 or abs(ny/nz-copysign(_UC_BANK,py))>1e-5:
            continue
        if g.get("mesh"):
            heights = np.fromstring(meshes[g.get("mesh")],sep=" ")[2::3]
            if np.any(np.abs(np.abs(heights)-.0025)>1e-8):
                continue
        elif g.get("type")!="box" or abs(float(g.get("size").split()[-1])-.0025)>1e-8:
            continue
        g.set("pos", f"{px} {py} {pz-.0025/cos(_UC_ANGLE):.12f}")
        counts[deck] += 1
    if counts != [429,137]:
        raise ValueError(f"Unexpected UC deck collision inventory {counts}")
    assets["collision_geoms.xml"] = ET.tostring(geoms)


@lru_cache(maxsize=1)
def _championship_assets():
    from tools.scene import reference
    assets = reference()
    _align_uc_decks(assets)
    root = ET.fromstring(assets.pop("model.xml"))
    world = root.find("worldbody")
    docks = [node for node in world.findall("body") if node.get("name", "").startswith("rmuc2027_dock_")]
    if len(docks) != 2:
        raise ValueError("Unexpected UC reference structure")
    for node in docks:
        world.remove(node)

    # Keep only the ripple-road height fields in the third-party patch files.
    for key, tag in (("closure_assets.xml", "hfield"), ("closure_geoms.xml", "geom")):
        source = ET.fromstring(assets[key])
        keep = [t for t in source.iter(tag) if "ripple" in t.get("name", "")]
        if len(keep) != 2:
            raise ValueError("Expected two UC ripple segments")
        target = ET.Element("mujocoinclude")
        container = ET.SubElement(target, "asset") if tag == "hfield" else target
        container.extend(keep)
        assets[key] = ET.tostring(target)
    visual = ET.fromstring(assets["visual_assets.xml"])
    asset = visual.find("asset")
    for node in list(asset):
        if "rmuc2027_dock" in node.get("name", ""):
            asset.remove(node)
    assets["visual_assets.xml"] = ET.tostring(visual)
    assets.pop("assets/rm27_dock_visual.obj", None)
    root.find("visual/global").attrib.update(offwidth="1920", offheight="1080")
    ET.SubElement(root.find("visual"), "quality", shadowsize="0", offsamples="4")
    for light in root.iter("light"):
        light.set("castshadow", "false")
    return ET.tostring(root, encoding="unicode"), assets


def build(field: str, bodies: str, *, relief=False, mechanisms='') -> mj.MjModel:
    """Compile one field and trusted, server-generated MJCF vehicle fragments."""
    if field in ("ul3", "ul1"):
        return _league(field, bodies, relief=relief, mechanisms=mechanisms)
    if field == "uc":
        source, assets = _championship_assets()
        xml = source.replace("</worldbody>", bodies + "</worldbody>" + mechanisms)
        return mj.MjModel.from_xml_string(xml, assets=assets)
    raise ValueError(f"Unknown field {field!r}")
