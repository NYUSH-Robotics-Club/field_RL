"""Offline lens-centre distances to reduced Heavy triangles and the UL3 bench."""
from itertools import product

from embreex.mesh_construction import TriangleMesh
from embreex.rtcore_scene import EmbreeScene
import mujoco as mj
import numpy as np

from arena.heavy import DURATION, LOCAL
from arena.heavy_arm import forward, solve
from arena.heavy_vr import Motion
from arena.world import World
from tools.turret_assembly import load_glb


def distance(point, triangles):
    """Minimum over edge segments and perpendiculars landing inside a face."""
    a, b, c = (triangles-point).transpose(1, 0, 2)
    normal = np.cross(b-a, c-a)
    area2 = (normal*normal).sum(1)
    inside = area2 > 1e-22
    best = np.inf
    for p, q in ((a, b), (b, c), (c, a)):
        edge = q-p
        inside &= (np.cross(edge, -p)*normal).sum(1) >= 0
        t = (-p*edge).sum(1)/np.maximum((edge*edge).sum(1), 1e-24)
        delta = p+edge*np.clip(t, 0, 1)[:, None]
        best = min(best, (delta*delta).sum(1).min())
    plane = (a[inside]*normal[inside]).sum(1)**2/area2[inside]
    return np.sqrt(min(best, plane.min(initial=np.inf)))


def obstacles(model, data, prefix, side):
    doc, read = load_glb(LOCAL/'heavy.glb')
    names = dict(Frame='', PitchCradle='_pitch', YawCradle='_yaw')
    for mesh in doc['meshes']:
        key = mesh['name']
        if key.startswith(('Wheel', 'Carrier')):
            names[key] = '_'+key.lower()
        primitive, = mesh['primitives']
        vertices = read(primitive['attributes']['POSITION'])
        faces = read(primitive['indices']).reshape(-1, 3)
        yield key, data.body(prefix+names.get(key, '_'+key)), vertices[faces]
    table = model.geom(side+'_corner')
    mesh = model.geom_dataid[table.id]
    vertices = model.mesh_vert[model.mesh_vertadr[mesh]:][:model.mesh_vertnum[mesh]]
    faces = model.mesh_face[model.mesh_faceadr[mesh]:][:model.mesh_facenum[mesh]]
    yield 'Workbench', data.geom(table.id), vertices[faces]


def poses(car):
    for tick in range(0, DURATION+1, 25):
        car.phase = tick
        car._pose()
        yield 'transfer'
    for mode in ('stow', 'dock'):
        car.phase = 0 if mode == 'stow' else DURATION
        car._pose()
        spec = car.arm['workspace']
        box = spec['cells'][mode][0]
        for ref in product(*(np.linspace(lo, hi, 3) for lo, hi in zip(box['low'], box['high']))):
            for clamp in (0., 1.):
                car.set_pose(solve(car.arm, ref), car.head, clamp)
                yield 'box'
        motion = Motion(car.arm, car.arm['park_grip_m'], car.dt)
        for ref in np.linspace(*spec['paths'][mode][:2], 21):
            motion.ref = ref
            for pitch, yaw, clamp in product((-1, 0, 1), (-1, 0, 1), (0., 1.)):
                angles = motion.free_angles((pitch, yaw))
                car.set_pose(solve(car.arm, ref, *angles), car.head, clamp)
                yield 'rise'


def rise_checks(objects):
    """Cast gripper edges against the frame, head and receiver as the wrist turns."""
    scenes, links = [], []
    for name, body, tris, *_ in objects:
        if name in ('Frame', 'PitchCradle', 'DetachHead', 'YawCradle', 'Workbench') or name.startswith(('Wheel', 'Carrier')):
            scene = EmbreeScene()
            indices = np.arange(tris.size//3, dtype='i').reshape(-1, 3)
            mesh = TriangleMesh(scene, tris.reshape(-1, 3), indices)
            scenes.append((name, body, scene, mesh, tris.min((0,1)), tris.max((0,1))))
        elif name in ('Gripper', 'JawA', 'JawB'):
            links.append((name, body, tris.reshape(-1, 3)))

    def check():
        for name, link, vertices in links:
            xyz = vertices @ link.xmat.reshape(3, 3).T+link.xpos
            for obstacle, body, scene, _, lo, hi in scenes:
                local = ((xyz-body.xpos) @ body.xmat.reshape(3, 3)).astype('f')
                if (local.min(0)>hi).any() or (local.max(0)<lo).any():
                    continue
                ends = np.roll(local.reshape(-1, 3, 3), -1, axis=1).reshape(-1, 3)
                hit = scene.run(local, ends-local, query='DISTANCE')
                if ((hit > 1e-5) & (hit < .99999)).any():
                    raise ValueError(f'{name} intersects {obstacle} on unloaded rise')
    return check


def main():
    world = World('ul3', profile='mixed')
    for car in world.heavies:
        audit(world, car, 'red' if car.index==2 else 'blue')


def audit(world, car, side):
    data = world.data
    prefix = f'cart_{car.index}'
    mount = car.arm['workspace']['wrist_camera']['position_m']
    tool = data.body(prefix+'_Gripper')
    objects = [(key, body, tris, tris.min(1), tris.max(1))
               for key, body, tris in obstacles(world.model, data, prefix, side)]
    check_rise = rise_checks(objects)
    gaps = {}
    if not car.at_stage:
        raise ValueError(f'Workbench out of reach at reset {car.local_stage}')
    for motion in poses(car):
        car.locate(data)
        data.qpos[car.arm_q] = car.pose
        mj.mj_forward(world.model, data)
        np.testing.assert_allclose(data.site(prefix+'_pin').xpos, data.site(prefix+'_rocker').xpos,
                                   atol=1e-9, rtol=0)
        base = data.body(prefix)
        tcp = tool.xpos + tool.xmat.reshape(3,3) @ car.arm['tcp_m']
        np.testing.assert_allclose(base.xmat.reshape(3,3).T @ (tcp-base.xpos),
                                   forward(car.arm,car.pose), atol=1e-9, rtol=0)
        if motion in ('box', 'rise'):
            check_rise()
        lens = tool.xpos+tool.xmat.reshape(3, 3) @ mount
        for name, body, tris, lo, hi in objects:
            point = (lens-body.xpos) @ body.xmat.reshape(3, 3)
            best = gaps.get((motion, name), np.inf)
            # Discard faces whose bounding boxes cannot improve this minimum.
            near = np.all((point >= lo-best) & (point <= hi+best), axis=1)
            if near.any():
                gaps[motion, name] = min(best, distance(point, tris[near]))
    for (motion, name), gap in sorted(gaps.items()):
        print(f'{side} {motion:10} {name:12} {gap*1000:8.3f} mm')
    if min(gaps.values()) < .005:
        raise ValueError('Insufficient space for a 5 mm radius lens envelope')


if __name__ == '__main__':
    main()
