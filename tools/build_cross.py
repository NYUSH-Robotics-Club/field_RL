"""Build the local mobile chassis assets from the whitelisted CAD extraction."""
from collections import defaultdict
import json
from pathlib import Path
import sys

import numpy as np

from tools.build_fields import GLB

ROOT = Path(__file__).resolve().parents[1]
ORDER = ((1,-1),(1,1),(-1,1),(-1,-1))
FLU = np.array([[1,0,0],[0,0,-1],[0,1,0]])
eye = np.eye(3)


def load(path):
    return json.loads(path.read_text(encoding='utf8'))


def shift(r):
    return eye*(r@r) - np.outer(r, r)


def combine(records, ref):
    m = sum(x[0] for x in records)
    c = sum(x[0]*x[1] for x in records)/m
    inertia = sum(t + w*shift(p-c) for w,p,t in records)
    eig = np.linalg.eigvalsh(inertia)
    if not (0 < eig[0] and eig[2] <= eig[:2].sum()+1e-10):
        raise ValueError('Invalid principal inertias')
    return dict(mass_kg=m, com_m=(c-ref).tolist(),
                inertia_kg_m2=inertia[[0,1,2,0,0,1],[0,1,2,1,2,2]].tolist())


def build(src, dest):
    a = load(src/'frame.json')
    mat = load(ROOT/'profiles/cross-materials.json')
    cfg = load(ROOT/'profiles/cross-assembly.json')
    if a['sha256'] != mat['cad']['sha256'] or a['units'] != 'm':
        raise ValueError('Unexpected chassis revision')
    items = a['instances']
    meshes = np.load(src/'meshes.npz',allow_pickle=False)
    who = {i:k for k,parts in cfg['assign'].items() for i in parts}
    densities = {k:v['density_kg_m3'] for k,v in mat['materials'].items()}
    densities.update(cfg['densities_kg_m3'])
    halves = np.array([FLU@i['center_m'] for i in items if i['part']=='p8'])
    if halves.shape != (8,3):
        raise ValueError('Need four twin-row wheels')
    origin = np.mean(halves, axis=0) + [0,0,cfg['origin_above_hub_m']]
    hubs = []
    for corner in ORDER:
        pair = halves[(np.sign(halves[:,:2])==corner).all(axis=1)]
        if len(pair)!=2:
            raise ValueError('Mismatched wheel pair')
        hubs.append(np.mean(pair,axis=0)-origin)
    hubs = np.array(hubs)
    radius = max(abs(np.array(a['parts']['p8']['bounds_m'])[:,2])).round(6).item()
    records = defaultdict(list)
    summary = {}
    detail = []
    boxes = []
    scene = GLB()
    geom = {}
    for key in a['parts']:
        v,f = meshes[key+'_v'], meshes[key+'_f']
        # Lower visual LOD for a ten-seat room. Never recompute mass from this mesh.
        limit = {8:4000,71:2600,85:1800,116:6500,123:3400,65:1500,30:1400,97:1750}.get(int(key[1:]),900)
        if len(f)>limit:
            import fast_simplification
            v,f = fast_simplification.simplify(v.astype(float),f.astype('i4'),target_count=limit,agg=6.)
        geom[key] = v,f
    for i in items:
        key = i['part']
        pid = int(key[1:])
        part = a['parts'][key]
        vol = part['volume_m3']
        kind = who.get(pid,'lump')
        if kind == 'lump':
            mass = cfg['lumped_kg_each'][str(pid)]
        elif kind in mat['motors']:
            mass = mat['motors'][kind]['mass_kg']
        else:
            mass = vol * densities[kind]
        if mass <= 0:
            raise ValueError('Nonpositive mass for '+key)
        tr = np.array(i['transform'])
        rot = FLU @ tr[:3,:3]
        lo,hi = np.sort(np.array(i['bounds_m']) @ FLU.T - origin,axis=0)
        mid = .5*(lo+hi)
        if vol>0:
            center = FLU @ i['center_m'] - origin
            inertia = rot @ np.asarray(part['inertia_m5']) @ rot.T * mass/vol
        else:
            center = mid
            d2 = (hi-lo)**2
            inertia = np.diag(d2.sum()-d2)*mass/12
        group,ref = 'Frame', np.zeros(3)
        if pid in cfg['wheel']+cfg['carrier']:
            index = ORDER.index(tuple(np.sign(center[:2])))
            group = ('Wheel' if pid in cfg['wheel'] else 'Carrier') + str(index)
            ref = hubs[index]
        records[group].append((mass,center,inertia))
        if pid in (97,123,85,24,30):
            boxes.append(dict(pos=mid.tolist(),size=((hi-lo)/2).tolist()))
        # Visual-only supports are separate from the assembly mass budget.
        # Every item contributes to the budget even when its mesh is hidden.
        if pid not in cfg['mass_only']:
            v,f = geom[key]
            points = v @ rot.T + (FLU @ tr[:3,3] - origin - ref)
            scene.triangles(cfg['colors'][str(pid)],points[f], 'Team' if pid in (97,85) else group)
        s = summary.setdefault(key,dict(name=part['name'],count=0,kind=kind,unit_kg=mass,
                          volume_m3=vol,mass_kg=0.,visual=pid not in cfg['mass_only']))
        s['count']+=1
        s['mass_kg']+=mass
        detail.append(dict(id=i['id'],part=key,group=group,center_m=center.tolist(),kg=mass))
    if summary['p71']['count']!=4 or len(records)!=9 or len(detail)!=112:
        raise ValueError('Unexpected topology')
    groups = {k:combine(v,np.zeros(3) if k=='Frame' else hubs[int(k[-1])]) for k,v in records.items()}
    for j,(sx,sy) in enumerate(ORDER):
        # Spherical roller proxy uses physical spin inertia about its axle.
        axis = np.array([sx*sy,1,0])/np.sqrt(2.)
        groups['Wheel'+str(j)]['spin_inertia'] = float(sum(
            axis @ (I + mass*shift(p-hubs[j])) @ axis for mass,p,I in records['Wheel'+str(j)]))
    total = combine(sum(records.values(),[]),np.zeros(3))
    chassis = dict(name='过洞步兵',mass_kg=total['mass_kg'],com_m=total['com_m'],radius_m=radius,
                   half_track_m=abs(hubs[:,1]).mean(), half_wheelbase_m=abs(hubs[:,0]).mean(),
                   hubs=hubs.round(9).tolist(),motor_count=4)
    spec = dict(hash=a['sha256'], chassis=chassis, groups=groups, boxes=boxes,suspension=cfg['suspension'])
    dest.mkdir(exist_ok=True,mode=0o700)
    for name,obj in [('cross-model',spec),('cross-budget',dict(hash=a['sha256'],origin_flu_m=origin.tolist(),
                        total=total,parts=summary,instances=detail))]:
        (dest/(name+'.json')).write_text(json.dumps(obj,ensure_ascii=False,allow_nan=False,indent=2)+'\n',encoding='utf8')
    scene.save(dest/'cross.glb')
    print(chassis,groups['Wheel0'])


if __name__ == '__main__':
    build(Path(sys.argv[1]),ROOT/'local-models')
