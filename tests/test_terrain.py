"""Geometry checks with no display, network connection or CAD installation."""
import hashlib
import json
import struct
import unittest

import mujoco as mj
import numpy as np

from arena.cart import body
from arena.terrain import FIELDS, build, spawns
from tools.scene import PROJECT, REVISION


def distance(model, data, origin, direction=(0., 0., -1.), groups=None):
    out = np.empty(1, dtype=np.int32)
    return mj.mj_ray(model, data, np.asarray(origin, float), np.asarray(direction, float),
                     groups, True, -1, out)


class FieldTests(unittest.TestCase):
    def test_asset_integrity(self):
        manifest = json.loads((FIELDS / "manifest.json").read_text())
        self.assertEqual(manifest["uc-lite"]["parent_sha256"], manifest["uc"]["file_sha256"])
        self.assertLess(manifest["uc-lite"]["triangles"], 130000)
        self.assertEqual(manifest["uc-source"]["triangles"], 3488788)
        for field, half in (("ul1", (2.8, 2.8)), ("ul3", (6.3, 4.3)),
                            ("uc", (14., 8.001566)), ("uc-source", (14., 8.001566)), ("uc-lite", (14., 8.001566))):
            with self.subTest(field=field):
                raw = (FIELDS / (field + ".glb")).read_bytes()
                self.assertEqual(hashlib.sha256(raw).hexdigest(), manifest[field]["file_sha256"])
                magic, version, size, json_size, kind = struct.unpack_from("<4sIII4s", raw)
                self.assertEqual((magic, version, size, kind), (b'glTF', 2, len(raw), b'JSON'))
                doc = json.loads(raw[20:20+json_size])
                self.assertEqual(len(doc["buffers"]), 1)
                self.assertEqual(doc["buffers"][0]["byteLength"], len(raw)-28-json_size)
                pos = [a for a in doc["accessors"] if a["type"] == "VEC3"]
                np.testing.assert_allclose(np.min([a["min"] for a in pos], 0)[:2], -np.array(half), atol=2e-5)
                np.testing.assert_allclose(np.max([a["max"] for a in pos], 0)[:2], half, atol=2e-5)
                self.assertEqual(sum(a["count"] for a in doc["accessors"] if a["type"] == "SCALAR"),
                                 3*manifest[field]["triangles"])

    def test_league_spawns_and_outer_walls(self):
        for field, count, hx, hy in (("ul1", 2, 2.5, 2.5), ("ul3", 6, 6., 4.)):
            with self.subTest(field=field):
                points = spawns(field)
                self.assertEqual(len(points), count)
                model = build(field, ''.join(body(i, p) for i, p in enumerate(points)))
                self.assertEqual(model.opt.timestep, .002)
                data = mj.MjData(model)
                mj.mj_forward(model, data)
                for x,y,z,yaw in points:
                    self.assertAlmostEqual(.05-distance(model, data, (x, y, .05)), z, places=5)
                for sign in (1,-1):
                    self.assertAlmostEqual(distance(model, data, (sign*(hx-.2),0,.2), (sign,0,0)), .2)
                    self.assertAlmostEqual(distance(model, data, (0,sign*(hy-.2),.2), (0,sign,0)), .2)
                mj.mj_step(model, data, nstep=250)
                self.assertEqual(data.ncon, 4*count)
                self.assertFalse(any(w.number for w in data.warning))

    def test_ul3_multi_level(self):
        model = build("ul3", "")
        data = mj.MjData(model)
        mj.mj_forward(model, data)
        for x, y, z in ((0,0,.010), (1.57,-.5,.4), (2.5,-.8,.2012), (2.5,.8,.2),
                        (2.5,-3.46,.27), (2.,-3.46,.0005), (5.625,-3.8,.403),
                        (5.975,-3.99,.003), (5.625,-3.99,.403)):
            for s in (-1,1):
                self.assertAlmostEqual(1-distance(model,data,(s*x,s*y,1)), z, places=5)
        self.assertAlmostEqual(.18-distance(model,data,(2.5,-3.46,.18)), .0005, places=6)
        self.assertAlmostEqual(distance(model,data,(2.5,-3.46,.18),(0,0,1)), .07, places=6)

    def test_ul3_engraving_and_raised_patches(self):
        # Each height pair samples the unmarked substrate and a CAD marking.
        for relief in (False, True):
            m = build("ul3", "", relief=relief)
            d = mj.MjData(m)
            mj.mj_forward(m, d)
            for x, y, plain, detailed in [(-4.68, 2.22, 3, 3), (-4.78, 2.99, 3, 2),
                                          (.15, 1.18, 10, 10), (.24, .13, 10, 11),
                                          (-2.54, .34, 201.2, 201.2), (-2.42, .73, 201.2, 201.6)]:
                for s in (1,-1):
                    height = 1000*(1-distance(m,d,(s*x,s*y,1)))
                    self.assertAlmostEqual(height, detailed if relief else plain, delta=.001)
            self.assertAlmostEqual(distance(m,d,(-2.5,3.46,.125),(0,0,1)),.125)
            self.assertAlmostEqual(distance(m,d,(-2.5,3.46,.125)),.1245)

    def test_ul3_relief_spawn_and_motion(self):
        from arena.world import World, STOP
        world = World("ul3", relief=True)
        self.assertEqual(world.spawns, spawns("ul3", relief=True))
        self.assertEqual(world.data.ncon, 24)
        for _ in range(500):
            world.step([STOP]*6)
        for car, (x,y,_,_) in zip(world.carts, world.spawns):
            np.testing.assert_allclose(world.data.qpos[car.qpos_adr:car.qpos_adr+2], (x,y), atol=.00001)
        for _ in range(800):
            world.step([(1.,0.,0.,True,False)]*6)
        for car in world.carts:
            self.assertLess(abs(world.data.qpos[car.qpos_adr+1]), 1.9)
        self.assertFalse(any(w.number for w in world.data.warning))

    def test_ul1_diagonals(self):
        model = build("ul1", "")
        data = mj.MjData(model)
        mj.mj_forward(model,data)
        for x, y, z in ((.52,-.34,.42), (.90,-.06,.42), (1.266,.22,.42), (.875,-.33,0.), (0,0,0.)):
            for s in (-1,1):
                self.assertAlmostEqual(1-distance(model,data,(s*x,s*y,1)), z, places=5)

    @unittest.skipUnless((PROJECT/".cache"/(REVISION+".zip")).is_file(), "UC reference not cached")
    def test_uc_static_geometry(self):
        model = build("uc", "")
        self.assertEqual(model.nhfield, 2)
        self.assertEqual(model.ngeom, 56895)
        self.assertNotIn(b"rmuc2027_dock_", model.names)
        self.assertNotIn(b"rmuc2027_side_closure", model.names)
        groups = np.zeros(6, dtype=np.uint8)
        groups[3] = 1
        model.geom_rgba[:,3] = 1
        data = mj.MjData(model)
        mj.mj_forward(model,data)
        for x,y,z,_ in spawns("uc"):
            self.assertAlmostEqual(4-distance(model, data, (x,y,4), groups=groups), z, places=4)
        # Vertical baseline sampled independently from the official UC STEP.
        q = PROJECT/"docs"/"verification"/"v04"/"uc-points.json"
        samples = json.loads(q.read_text())["points"]
        self.assertEqual(len(samples),14)
        for point in samples:
            x,y=point['x_m'],point['y_m']
            height=4-distance(model,data,(x,y,4),groups=groups)
            self.assertAlmostEqual(height,point['step_z_mm']/1000,delta=1e-6,msg=(x,y))
        # Unrelated geometry must not move with either deck.
        for x,y,z in ((7.52,6.5,.03583),):
            self.assertAlmostEqual(4-distance(model, data, (x,y,4), groups=groups), z, places=4)


if __name__ == "__main__":
    unittest.main()
