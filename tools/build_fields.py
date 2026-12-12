"""Rebuild the static desktop GLBs. See fields/README.md for the source terms.

The League maps are tessellations of the organizer's two STEP files. The UC
reference's 131 visual meshes are read from its pinned neutral geometry archive.
This offline tool writes Z-up metres deliberately, as consumed by this client.
"""
import argparse
from collections import defaultdict
from hashlib import sha256
import json
from pathlib import Path
import struct
from subprocess import run
import xml.etree.ElementTree as ET
from zipfile import ZipFile

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
FIELDS = ROOT / "fields"
SOURCES = {
    "ul1": ("cc52e8820e32454e8d34bcddc0b8ddfa1791994866414/RMUL2027_1V1_V1.0.0.stp",
            "954936e74885493836d73ba215e1c42efc3b6d40279478f5e5d626109e2cf6d1"),
    "ul3": ("12d6225c83984f00a0cc27628ecea74b1791994867597/RMUL2027_3V3_V1.0.0.stp",
            "7d47c1b6a6a0253a732e46cb122bb84410b11d5134bcb5658104299db4a48ca4"),
}
UC_REVISION = "ffd1eb7d1d1a2d1654125d8f316fdb0fdac6d001"
UC_HASH = "90777f66e705e0b16034c6317d110de485265c91d744fda8bcee9c8206e1a295"
FLOOR, PANEL, INK, WHITE, COOL = '49596b', '66798c', '263747', 'e0e8ee', 'a6b7c6'
RED, BLUE, GOLD = 'f24852', '2079ef', 'fdbf46'


class GLB:
    """Flat-shaded material batches with shared vertex indices."""
    def __init__(self):
        self.parts = defaultdict(list)

    def triangles(self, color, points, name='CAD'):
        self.parts[(name, color)].append(np.asarray(points).reshape(-1, 3, 3))

    def rect(self, x, y, w, h, z, color):
        points = [[x-w/2, y-h/2, z], [x+w/2, y-h/2, z], [x+w/2, y+h/2, z], [x-w/2, y+h/2, z]]
        self.triangles(color, np.asarray(points)[[0,1,2,2,3,0]], 'TrainingPaint')

    def save(self, filename):
        blob, accessors, views, nodes, meshes, materials = bytearray(), [], [], [], [], []
        def buffer(values, kind):
            position = kind == "VEC3"
            data = values.astype("<f4" if position else "<u4", copy=False).tobytes()
            views.append(dict(buffer=0, byteOffset=len(blob), byteLength=len(data),
                              target=34962 if position else 34963))
            blob.extend(data)
            acc = dict(bufferView=len(views)-1, componentType=5126 if position else 5125,
                       count=len(values), type=kind)
            if position:
                acc.update(min=values.min(axis=0).tolist(), max=values.max(axis=0).tolist())
            accessors.append(acc)
            return len(accessors)-1
        total = 0
        for (prefix, color), groups in self.parts.items():
            points = np.concatenate(groups).reshape(-1, 3).astype("<f4")
            if not len(points):
                continue
            points[points==0] = 0
            # Compare raw 12-byte positions to preserve separate small bevels.
            _, unique, idx = np.unique(points.view("V12").ravel(), return_index=True, return_inverse=True)
            pos = buffer(points[unique], 'VEC3')
            faces = buffer(idx.reshape(-1), 'SCALAR')
            total += idx.size // 3
            srgb = np.array(list(bytes.fromhex(color))) / 255.
            rgb = np.where(srgb <= .04045, srgb/12.92, ((srgb+.055)/1.055)**2.4)
            pbr = dict(baseColorFactor=rgb.tolist()+[1.], roughnessFactor=.81, metallicFactor=.06)
            intensity = .18 if color in (RED, BLUE, GOLD) else .035
            name = f"{prefix}_{color}"
            materials.append(dict(name=name, doubleSided=True, pbrMetallicRoughness=pbr,
                                  emissiveFactor=(rgb*intensity).tolist()))
            meshes.append(dict(name=name, primitives=[dict(attributes=dict(POSITION=pos),
                                        indices=faces, material=len(materials)-1)]))
            nodes.append(dict(name=name, mesh=len(meshes)-1))
        doc = dict(asset={"version":"2.0", "generator":"RM Sim • Z up, metres"},
                   scene=0, scenes=[dict(nodes=list(range(len(nodes))))], nodes=nodes, meshes=meshes,
                   materials=materials, buffers=[dict(byteLength=len(blob))], bufferViews=views, accessors=accessors)
        header = json.dumps(doc, separators=(',',':')).encode()
        header += b' ' * (-len(header) % 4)
        with filename.open('wb') as out:
            out.write(struct.pack("<4sIII4s", b'glTF', 2, len(header)+len(blob)+28, len(header), b'JSON'))
            out.write(header)
            out.write(struct.pack("<I4s", len(blob), b'BIN\x00'))
            out.write(blob)
        print(filename.name, total, 'triangles', len(nodes), 'batches', filename.stat().st_size, 'bytes')
        return total


def read_step(path, field):
    from OCP.STEPControl import STEPControl_Reader
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.BRep import BRep_Tool
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopLoc import TopLoc_Location
    from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
    from OCP.TopoDS import TopoDS
    reader = STEPControl_Reader()
    reader.ReadFile(str(path))
    if not reader.TransferRoots():
        raise ValueError('No STEP roots')
    shape = reader.OneShape()
    BRepMesh_IncrementalMesh(shape, .12, False, .16, True)
    faces = TopExp_Explorer(shape, TopAbs_FACE)
    triangles = []
    one = field == 'ul1'
    transform = [1,-1,1] if one else [1,1,-1]
    while faces.More():
        face = TopoDS.Face(faces.Current())
        loc = TopLoc_Location()
        poly = BRep_Tool.Triangulation_s(face, loc)
        if poly is None:
            raise ValueError('Unmeshed CAD face')
        p = np.array([poly.Node(i).Transformed(loc.Transformation()).Coord()
                      for i in range(1, poly.NbNodes()+1)])
        # Both transforms preserve handedness. The 1v1 source is +Y-up.
        p = p[:,[0,2,1]]*transform
        idx = np.array([poly.Triangle(i).Get() for i in range(1,poly.NbTriangles()+1)])-1
        if face.Orientation() == TopAbs_REVERSED:
            idx = idx[:,::-1]
        triangles.append(p[idx])
        faces.Next()
    t = np.concatenate(triangles)
    if len(triangles) != (707 if one else 1274):
        raise ValueError('Unexpected CAD face count')
    if not np.allclose(t.max((0,1)), (2800,2800,420) if one else (6300,4300,420)):
        raise ValueError('Check CAD units or vertical orientation')
    return t / 1000.


def league_surface(field, tri):
    x,y,z = tri.mean(axis=0)
    team = RED if x < 0 else BLUE
    zlo,zhi = tri[:,2].min(), tri[:,2].max()
    if zhi-zlo < 1e-6:
        h = round(z * 1000, 1)
        if h == 0: return FLOOR
        if h in (3,1,201.2): return '92353f' if x < 0 else '1c519a'
        if h in (2,11,201.6): return WHITE
        if h == 10: return '314357'
        if h == 200: return PANEL
        if h == 270: return GOLD
        if h == 403: return team
        if h == 400: return COOL
        if h == 420:
            if field == 'ul1' and abs(x)<1.5 and abs(y)<.6: return COOL
            return INK
    if zhi-zlo > .12:
        if field == 'ul3' and abs(x)<3.51 and abs(y)<4 and abs(zhi-.2)<.001: return '34495c'
        if abs(x) > (6 if field=='ul3' else 2.5)-.001: return INK
        return '415062'
    return INK


def paint(scene, field):
    """Optional graphics only. No painted detail changes a collision."""
    a,b = (6.,4.) if field == 'ul3' else (2.5,2.5)
    for x in np.arange(-a+.5,a,.5):
        scene.rect(x,0,.004,2*b,.00022,'516375')
    for y in np.arange(-b+.5,b,.5):
        scene.rect(0,y,2*a,.004,.00022,'516375')
    for s,color in [(-1,RED),(1,BLUE)]:
        scene.rect(s*(a-.065),0,.024,2*b-.12,.00045,WHITE)
        scene.rect(0,s*(b-.065),2*a-.12,.024,.00045,WHITE)
        scene.rect(s*(a+.1),0,.14,2*b,.4206,color)
        scene.rect(s*(a/2+.07), b+.1, a-.14,.14,.4206,color)
        scene.rect(s*(a/2+.07),-b-.1, a-.14,.14,.4206,color)
        for y in np.arange(-b+.25,b,.5):
            scene.rect(s*(a+.23),y,.064,.014,.4208,COOL)
        for x in np.arange(-a+.25,a,.5):
            scene.rect(x,s*(b+.23),.014,.064,.4208,COOL)
        w,h,top = (2.5,2,.0035) if field == 'ul3' else (1.,1.,.0015)
        x,y = s*(a-w/2),-s*(b-h/2)
        for t in (-1,1):
            scene.rect(x+t*(w/2-.055),y,.038,h-.072,top,color)
            scene.rect(x,y+t*(h/2-.055),w-.072,.038,top,color)
        if field == 'ul3':
            scene.rect(0,s*1.45,2.94,.04,.0104,WHITE)
            scene.rect(s*1.45,0,.04,2.94,.0104,WHITE)
            scene.rect(s*2.5,s*.96,1.92,.033,.2006,WHITE)
            scene.rect(s*3.46,-s*.99,.033,3.93,.2006,WHITE)
            scene.rect(s*1.575,-s*.80,.102,1.70,.4005,color)
            for t in (-1,1):
                scene.rect(s*2.5,-s*.8+t*.575,1.17,.02,.2016,color)
                scene.rect(s*2.5+t*.575,-s*.8,.02,1.17,.2016,color)
            for t in np.arange(.2,1.34,.17):
                scene.rect(t*s,s*1.35,.085,.02,.0104,color)
        else:
            for x0,y0 in ((.522272,-.343934),(1.264734,.221751)):
                scene.rect(s*x0,s*y0,.13,.164,.4206,color)
            for t in np.arange(-2.35,2.45,.24):
                scene.rect(.025*s,t,.012,.14,.0005,color)


def make_ul(cache, field):
    source, expected = SOURCES[field]
    url = 'https://hz-rm-bbs-web-prod.oss-cn-hangzhou.aliyuncs.com/' + source
    step = cache / (field+'.stp')
    if not step.exists():
        run(['curl','-fsSL','--max-time','60',url,'-o',str(step)], check=True)
    if sha256(step.read_bytes()).hexdigest() != expected:
        raise ValueError(f'Official STEP hash mismatch for {field}')
    all_tri = read_step(step, field)
    scene = GLB()
    for tri in all_tri:
        scene.triangles(league_surface(field, tri), tri)
    paint(scene, field)
    count = scene.save(FIELDS / (field+'.glb'))
    return dict(source=url, source_sha256=expected, cad_triangles=len(all_tri), triangles=count,
                transform='X,-Z,Y' if field=='ul1' else 'X,Z,-Y')



def uc_color(r, g, b, opacity):
    if r > .54 and g < .13 and b < .14: return RED
    if b > .65 and r < .14 and g < .23: return BLUE
    if max(r,g,b) - min(r,g,b) < .085:
        if g < .12: return INK
        if g < .24: return '364353'
        if g < .26: return '56677a'
        if g < .30: return FLOOR
        if g < .52: return PANEL
        if g < .70: return COOL
        return WHITE
    return ''.join(f'{x:02x}' for x in np.round(255*np.clip([r,g,b],0,1)).astype(int))


def simplify(p, faces, cell):
    # Quantize only the cluster key. Keep one actual source point per group.
    # This does not change the MuJoCo contact or visual assets.
    key = np.round(p / cell).astype(np.int64) @ np.array([1,10**6,10**12])
    _, idx, lookup = np.unique(key, return_index=True, return_inverse=True)
    a, b, c = lookup[faces].T
    good = (a!=b) & (a!=c) & (b!=c)
    return p[idx][lookup[faces[good]]]


def make_uc(source=False):
    archive = ROOT / '.cache' / (UC_REVISION+'.zip')
    data = {}
    checksum = sha256()
    with ZipFile(archive) as z:
        for name in sorted(z.namelist()):
            if '/arena_mjcf/' not in name or not name.endswith(('.xml','.bin','.obj','.msh')):
                continue
            key = name.split('/arena_mjcf/',1)[1]
            raw = z.read(name)
            checksum.update(key.encode()+b'\0'+sha256(raw).digest())
            if key.endswith('.msh') or key == 'visual_geoms.xml':
                data[key] = raw
    if checksum.hexdigest() != UC_HASH:
        raise ValueError('Unverified UC reference')
    scene = GLB()
    n = 0
    high_detail = set(range(8)) | {26}
    for geom in ET.fromstring(data['visual_geoms.xml']).iter('geom'):
        mesh = geom.get('mesh')
        raw = data['assets/'+mesh+'.msh']
        nv, nn, nt, nf = [int(k) for k in np.frombuffer(raw, '<i4', 4)]
        p = np.frombuffer(raw, '<f4', nv*3, offset=16).reshape(-1,3)
        idx = np.frombuffer(raw, '<i4', nf*3, offset=16+nv*12+nn*12+nt*8).reshape(-1,3)
        if geom.get('pos') or geom.get('quat') or not np.isfinite(p).all():
            raise ValueError(f'Unexpected UC geometry transform {mesh}')
        n += nf
        color = uc_color(*map(float, geom.get('rgba').split()))
        cell = .002 if int(mesh[-3:]) in high_detail else .008
        t = simplify(p,idx,cell) if not source and nf > 12000 else p[idx]
        if len(t):
            scene.triangles(color, t)
    count = scene.save(FIELDS/('uc-source.glb' if source else 'uc.glb'))
    if source and n != count:
        raise ValueError('Source face count changed')
    return dict(source='https://github.com/CosmosMount/rmuc2027_mjarena/tree/'+UC_REVISION+'/rmuc2027_mjarena/arena_mjcf',
                combined_source_sha256=UC_HASH, source_triangles=n, triangles=count, transform="X,Y,Z")


def make_lite():
    """Generate a software-renderer preview without changing physics assets."""
    raw = (FIELDS / "uc.glb").read_bytes()
    size = struct.unpack_from("<I", raw, 12)[0]
    doc = json.loads(raw[20:20+size])

    def array(index, dtype):
        acc = doc["accessors"][index]
        view = doc["bufferViews"][acc["bufferView"]]
        start = 28+size+view["byteOffset"]
        return np.frombuffer(raw, dtype, view["byteLength"]//4, start).reshape(-1,3)

    scene = GLB()
    for obj in doc["meshes"]:
        primitive = obj["primitives"][0]
        p = array(primitive["attributes"]["POSITION"], "<f4")
        f = array(primitive["indices"], "<u4")
        color = obj["name"].removeprefix('CAD_')
        cell = .012 if color in (RED, BLUE, WHITE) else (.017 if color == FLOOR else .036)
        # Preserve the most significant adjacent surface in each voxel. A
        # decorative fastener must not move a large floor or wall triangle.
        normal = np.cross(p[f[:,1]]-p[f[:,0]], p[f[:,2]]-p[f[:,0]])
        area = np.linalg.norm(normal, axis=1)
        weight = np.zeros(len(p))
        for column in f.T:
            np.maximum.at(weight, column, area)
        order = np.argsort(-weight, kind="stable")
        keys = np.round(p[order]/cell).astype(np.int64) @ np.array([1,10**6,10**12])
        _, first, cluster = np.unique(keys, return_index=True, return_inverse=True)
        index = np.empty(len(p), dtype=int)
        index[order] = cluster
        t = index[f]
        a, b, c = t.T
        t = t[(a!=b)&(a!=c)&(b!=c)]
        _, keep = np.unique(np.sort(t, axis=1), axis=0, return_index=True)
        if len(keep):
            scene.triangles(color, p[order[first]][t[keep]])
    total = scene.save(FIELDS/'uc-lite.glb')
    return dict(parent='uc.glb', parent_sha256=sha256(raw).hexdigest(), triangles=total,
                transform='X,Y,Z', purpose='software-rendering preview only')


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--cache', type=Path, default=ROOT/'.cache')
    cli.add_argument('--only', choices=['ul1','ul3','uc','uc-lite','uc-source'])
    args = cli.parse_args()
    FIELDS.mkdir(exist_ok=True)
    args.cache.mkdir(parents=True,exist_ok=True)
    path = FIELDS/'manifest.json'
    metadata = json.loads(path.read_text()) if path.is_file() else {}
    for field in ([args.only] if args.only else ('ul3','ul1','uc','uc-lite')):
        if field == 'uc-source':
            item = make_uc(source=True)
        elif field == 'uc-lite':
            item = make_lite()
        else:
            item = make_uc() if field=='uc' else make_ul(args.cache, field)
        item['file_sha256'] = sha256((FIELDS/(field+'.glb')).read_bytes()).hexdigest()
        metadata[field] = item
    path.write_text(json.dumps(metadata, indent=2, sort_keys=True)+'\n')
