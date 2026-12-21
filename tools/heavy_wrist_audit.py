"""Offline lens-centre distances to reduced Heavy triangles and the UL3 bench."""
from itertools import product

from embreex.mesh_construction import TriangleMesh
from embreex.rtcore_scene import EmbreeScene
import mujoco as mj
import numpy as np

from arena.heavy import DURATION, LOCAL
from arena.heavy_arm import rx, ry, rz, solve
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


def obstacles(model, data):
    doc, read = load_glb(LOCAL/'heavy.glb')
    names = dict(Frame='', PitchCradle='_pitch', YawCradle='_yaw')
    for mesh in doc['meshes']:
        key = mesh['name']
        if key.startswith(('Wheel', 'Carrier')):
            continue
        primitive, = mesh['primitives']
        vertices = read(primitive['attributes']['POSITION'])
        faces = read(primitive['indices']).reshape(-1, 3)
        yield key, data.body('cart_2'+names.get(key, '_'+key)), vertices[faces]
    table = model.geom('red_corner')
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
        for ref in np.linspace(*spec['paths'][mode][:2], 21):
            motion = Motion(car.arm, ref, car.dt)
            for roll, pitch, yaw, clamp in product((-.9, 0., .9), (-.7, .7), (-2., 0., 2.), (0., 1.)):
                motion.unwrapped = None
                goal = rz(yaw)@ry(pitch)@rx(roll)
                motion.angles = motion.wrist(mode, goal)
                car.set_pose(motion.pose(), car.head, clamp)
                yield 'rise'


def rise_checks(objects):
    """Cast gripper edges against the frame, head and receiver as the wrist turns."""
    scenes, links = [], []
    for name, body, tris, *_ in objects:
        if name in ('Frame', 'PitchCradle', 'DetachHead', 'Workbench', 'ForearmRoll', 'WristCrank', 'WristCoupler'):
            scene = EmbreeScene()
            indices = np.arange(tris.size//3, dtype='i').reshape(-1, 3)
            mesh = TriangleMesh(scene, tris.reshape(-1, 3), indices)
            scenes.append((name, body, scene, mesh))
        elif name in ('Gripper', 'JawA', 'JawB'):
            links.append((name, body, tris.reshape(-1, 3)))

    def check():
        for name, link, vertices in links:
            xyz = vertices @ link.xmat.reshape(3, 3).T+link.xpos
            for obstacle, body, scene, _ in scenes:
                local = ((xyz-body.xpos) @ body.xmat.reshape(3, 3)).astype('f')
                ends = np.roll(local.reshape(-1, 3, 3), -1, axis=1).reshape(-1, 3)
                hit = scene.run(local, ends-local, query='DISTANCE')
                if ((hit > 1e-5) & (hit < .99999)).any():
                    raise ValueError(f'{name} intersects {obstacle} on unloaded rise')
    return check


def main():
    world = World('ul3', profile='mixed')
    car, data = world.carts[2], world.data
    mount = car.arm['workspace']['wrist_camera']['position_m']
    tool = data.body('cart_2_Gripper')
    objects = [(key, body, tris, tris.min(1), tris.max(1))
               for key, body, tris in obstacles(world.model, data)]
    check_rise = rise_checks(objects)
    gaps = {}
    for motion in poses(car):
        car.locate(data)
        data.qpos[car.gimbal_actuators['yaw'][2]] = car.arm['service_yaw_rad']
        data.qpos[car.arm_q] = car.pose
        mj.mj_forward(world.model, data)
        if motion == 'rise':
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
        print(f'{motion:10} {name:12} {gap*1000:8.3f} mm')
    if min(gaps.values()) < .005:
        raise ValueError('Insufficient space for a 5 mm radius lens envelope')


if __name__ == '__main__':
    main()
