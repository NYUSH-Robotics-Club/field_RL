"""End-to-end CAD tests. Build all sources and install packages in temporary roots."""
import base64
import hashlib
import json
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from arena import cad_package
from arena.session import Room
from arena.world import World


ROOT = Path(__file__).resolve().parents[1]
CORNERS = ('FR', 'FL', 'RL', 'RR')


def serve_browser_fixture(field='ul1', profile='sample'):
    """A fresh keyed room and a separate developer package for test_flash_ui.mjs."""
    import asyncio
    from aiohttp.test_utils import TestServer
    from server import application
    from tools.import_cad_robot import convert

    async def run():
        with tempfile.TemporaryDirectory() as folder:
            tmp = Path(folder)
            package = convert(write_fixture(tmp), dict(id='browser', name='测试底盘'), ROOT/'web/comfort.wasm')
            source = cad_package.register(*package, root=tmp/'developer')
            with patch.object(cad_package, 'ROOT', tmp/'server'):
                app = application(Room(field, tmp/'room', profile=profile), key='flash-check')
                async with TestServer(app) as server:
                    print(json.dumps([str(server.make_url('/?key=flash-check')), str(source)]), flush=True)
                    await asyncio.to_thread(sys.stdin.read, 1)

    asyncio.run(run())


def write_fixture(folder: Path) -> Path:
    """A nested CAD assembly with shared geometry, no dependency on the importer."""
    vertices = np.array([[-1, -1, -1], [1, -1, -1], [1, 1, -1], [-1, 1, -1],
                         [-1, -1, 1], [1, -1, 1], [1, 1, 1], [-1, 1, 1]], dtype='<f4')
    indices = np.array([0, 2, 1, 0, 3, 2, 4, 5, 6, 4, 6, 7, 0, 1, 5, 0, 5, 4,
                        3, 7, 6, 3, 6, 2, 0, 4, 7, 0, 7, 3, 1, 2, 6, 1, 6, 5], dtype='<u2')
    blob = vertices.tobytes() + indices.tobytes()
    nodes = [dict(name='assembly', translation=[0.1, -0.2, 0.3], children=[])]

    def part(name, pos, half):
        nodes[0]['children'].append(len(nodes))
        nodes.append(dict(name=name, mesh=0, translation=pos, scale=half))

    part('CHASSIS', [0, 0, .16], [.22, .12, .045])
    for i, corner in enumerate(CORNERS):
        x, y = .19 * (1 if i < 2 else -1), .19 * (1 if i in (1, 2) else -1)
        part('WHEEL_' + corner, [x, y, .06], [.06, .02, .06])
        part('CARRIER_' + corner, [x, y, .15], [.02, .02, .025])
    for i, side in enumerate(('FRONT', 'RIGHT', 'REAR', 'LEFT')):
        x, y = [(1, 0), (0, -1), (-1, 0), (0, 1)][i]
        part('ARMOR_' + side, [.23*x, .13*y, .16], [.01, .065, .03] if x else [.065, .01, .03])
    part('CAMERA_MAIN', [.13, 0, .23], [.025, .02, .025])
    part('LIDAR_ODIN1', [0, 0, .23], [.02, .02, .025])
    doc = dict(asset=dict(version='2.0'), scene=0, scenes=[dict(nodes=[0])], nodes=nodes,
               meshes=[dict(primitives=[dict(attributes={'POSITION': 0}, indices=1)])],
               accessors=[dict(bufferView=0, type='VEC3', componentType=5126, count=8,
                               min=[-1]*3, max=[1]*3),
                          dict(bufferView=1, type='SCALAR', componentType=5123, count=36)],
               buffers=[dict(byteLength=len(blob))],
               bufferViews=[dict(buffer=0, byteLength=vertices.nbytes),
                            dict(buffer=0, byteLength=indices.nbytes, byteOffset=vertices.nbytes)])
    raw = json.dumps(doc).encode()
    raw += b' ' * (-len(raw) % 4)
    source = folder / 'demo.glb'
    source.write_bytes(struct.pack('<4sIII4s', b'glTF', 2, 28+len(raw)+len(blob), len(raw), b'JSON')
                       + raw + struct.pack('<I4s', len(blob), b'BIN\0') + blob)
    return source


class CadImport(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.folder = Path(directory.name)
        self.source = write_fixture(self.folder)
        self.root = self.folder/'custom'
        self.enterContext(patch.object(cad_package, 'ROOT', self.root))

    def install(self, options, source=None):
        manifest = self.folder/'robot.manifest.json'
        manifest.write_text(json.dumps(options), encoding='utf8')
        proc = subprocess.run([sys.executable, str(ROOT/'tools/import_cad_robot.py'),
                               str(source or self.source), '--manifest', str(manifest),
                               '--output-root', str(self.root)], cwd=ROOT, capture_output=True,
                              text=True, timeout=30)
        self.assertEqual(proc.returncode, 0, proc.stderr)
        path = self.root/options['id']
        self.assertTrue(path.is_dir())
        self.assertEqual(cad_package.ids(), [path.name])
        return path

    def drive(self, robot_id):
        from arena.world import STOP
        world = World('ul1', profile='custom:' + robot_id)
        car = world.frame()['cars'][0]
        self.assertLess(car['v'], .01)
        self.assertLess(max(map(abs, car['drive']['travel'])), .01)
        for _ in range(500):
            world.step([(1., 0., 0., True, False), STOP])
        after = world.frame()['cars'][0]
        self.assertGreater(after['v'], .5)
        self.assertGreater(np.linalg.norm(np.subtract(after['p'][:2], car['p'][:2])), .35)
        self.assertGreater(np.linalg.norm(after['drive']['angle']), 1)
        self.assertFalse(any(w.number for w in world.data.warning))
        self.assertTrue(np.isfinite(world.data.qpos).all())
        return world

    def test_assembly_controller_world_and_room(self):
        from arena.flash import check_drive

        path = self.install(dict(id='test-01', name='巡检车', drive='mecanum', mass_kg=15.3,
                                 suspension=dict(travel_m=.035, spring_n_per_m=3400, damping_ns_per_m=125),
                                 controller=str(ROOT/'profiles/demo.rmcar.json')))
        report = json.loads((path/'validation.json').read_bytes())
        self.assertTrue(report['passed'] and report['inertia_positive_definite'])
        self.assertLess(report['mass_balance_error_kg'], 1e-8)
        self.assertEqual(report['ground_error_m'], [0]*4)
        self.assertGreater(min(report['wheel_body_aabb_gap_m']), 0)
        self.assertGreater(report['body_clearance_m'], .1)
        spec, glb, controller = cad_package.read_package('test-01')
        for name in ('model.glb', 'controller.rmcar.json'):
            self.assertEqual(hashlib.sha256((path/name).read_bytes()).hexdigest(), spec['sha256'][name])
        self.assertAlmostEqual(spec['mass_kg'], 15.3)
        self.assertGreater(np.linalg.eigvalsh(spec['inertia_kg_m2']).min(), 0)
        self.assertEqual([w['corner'] for w in spec['wheels']], list(CORNERS))
        self.assertEqual(len(spec['armor']), 4)
        self.assertEqual(spec['sensors'].keys(), {'CAMERA_MAIN', 'LIDAR_ODIN1'})
        np.testing.assert_allclose(spec['sensors']['CAMERA_MAIN']['pos_m'], [.13, 0, .23], atol=1e-8)
        n, = struct.unpack_from('<I', glb, 12)
        nodes = json.loads(glb[20:20+n])['nodes']
        self.assertEqual([node['name'] for node in nodes], list(cad_package.NODES))
        for i in range(4):
            for j in [i+1, i+5]:
                self.assertEqual(nodes[j]['translation'], spec['wheels'][i]['hub_m'])
        self.assertEqual(controller['vehicle'], spec['vehicle'])
        wasm = base64.b64decode(controller['wasm'])
        self.assertEqual(check_drive(spec['vehicle'], wasm)['combinations'], 128)
        world = self.drive('test-01')
        self.assertAlmostEqual(world.model.body_subtreemass[world.carts[0].body_id], 15.3)
        self.assertEqual(world.packages['custom:test-01'][1], controller)
        room = Room('ul1', self.folder/'records', seat_profiles=['sample', 'custom:test-01'])
        room.load()
        self.assertIsNone(room.fault)
        state = json.loads(room.packet)
        self.assertEqual(state['flash']['1']['controller'], hashlib.sha256(wasm).hexdigest())
        self.assertEqual(room.flash.snapshot[2][1][1], wasm)
        self.assertEqual(state['cars'][1]['profile'], 'custom:test-01')
        self.assertNotIn('0', state['flash'])

        # Browser serialization erases integral float spellings in JSON.
        from_js = json.loads(json.dumps([spec, controller]),
                             parse_float=lambda s: int(float(s)) if float(s).is_integer() else float(s))
        self.assertEqual(cad_package.register(from_js[0], glb, from_js[1]), path)
        # A browser can also be the first uploader. The stored bytes and a
        # subsequent Python CLI upload must preserve the controller digest.
        remote = self.folder/'browser'
        uploaded = cad_package.register(from_js[0], glb, from_js[1], root=remote)
        self.assertEqual((uploaded/'controller.rmcar.json').read_bytes(), (path/'controller.rmcar.json').read_bytes())
        self.assertEqual(cad_package.register(spec, glb, controller, root=remote), uploaded)

    def test_gltf_external_and_embedded_binary_name_regex_and_box_selectors(self):
        from tools.import_cad_robot import convert
        blob = self.source.read_bytes()
        n, = struct.unpack_from('<I', blob, 12)
        doc, payload = json.loads(blob[20:20+n]), blob[28+n:]
        for node in doc['nodes']:
            node['name'] = {'CHASSIS': '车架-2', 'WHEEL_FR': 'A1', 'WHEEL_FL': 'A2'}.get(
                node['name'], node['name'])
        options = dict(id='mapped', drive='omni', mass_kg=14., density_kg_m3={'CHASSIS': 1500},
                       roles={'CHASSIS': '车架-2', 'WHEEL_FR': {'regex': 'A[1]'},
                              'WHEEL_FL': {'bbox_m': [[.27, -.025, .34], [.31, .01, .38]]}})
        src = self.folder/'scene.gltf'
        (self.folder/'parts.bin').write_bytes(payload)
        for uri in ('parts.bin', 'data:application/octet-stream;base64,' + base64.b64encode(payload).decode()):
            doc['buffers'][0]['uri'] = uri
            src.write_text(json.dumps(doc), encoding='utf8')
            model, glb, _ = convert(src, options)
            cad_package.validate_package(model, glb)
            np.testing.assert_allclose(model['wheels'][0]['hub_m'], [.19, -.19, .06])
        cad_package.register(model, glb)
        self.drive('mapped')
        doc['buffers'][0]['uri'] = '../outside.bin'
        src.write_text(json.dumps(doc), encoding='utf8')
        with self.assertRaisesRegex(ValueError, '同目录'):
            convert(src, options)

    def test_manifest_example_matches_sentry_metadata(self):
        source = ROOT/'local-models/sentry.glb'
        options = json.loads((ROOT/'profiles/cad-import-example.json').read_bytes())
        original = json.loads((ROOT/'local-models/sentry-model.json').read_bytes())
        self.install(options, source)
        model = cad_package.load(options['id'])
        self.assertEqual(model['drive'], 'mixed_swerve')
        self.assertAlmostEqual(model['mass_kg'], original['chassis']['mass_kg'])
        for new, old in zip(model['wheels'], original['wheels']):
            self.assertEqual(new['corner'], old['corner'])
            self.assertEqual(new['radius_m'], old['radius_m'])
            np.testing.assert_allclose(new['spin_axis'], old['spin_axis'])
            np.testing.assert_allclose(new['hub_m'][:2], old['hub_m'][:2], atol=.003)
        self.drive(options['id'])

    def test_reject_bad_geometry_untrusted_glb_and_unsafe_ids(self):
        from tools.import_cad_robot import convert
        for options in [dict(id='../escape'), dict(unknown=True), dict(radii_m={'FR': .16}),
                        dict(roles={'CHASSIS': 'missing'}), dict(drive='invalid'),
                        dict(steer_corners=['FL', 'FL']), dict(spin_axes={'FR': [0, 0, 0]})]:
            with self.subTest(options=options), self.assertRaises(ValueError):
                convert(self.source, options)
        spec, glb, _ = convert(self.source, {})
        for changes in [dict(mass_kg=1), dict(com_m=[.8, .3, 0]),
                        dict(inertia_kg_m2=np.diag([1, 1, 4]).tolist()),
                        dict(chassis={**spec['chassis'], 'mass_kg': float('nan')}),
                        dict(suspension={**spec['suspension'], 'preload_m': .1})]:
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                cad_package.register({**spec, **changes}, glb)
        # Even a client that recomputes SHA cannot inject external resources.
        altered = glb.replace(b'"asset":', b'"files":', 1)
        bad = dict(spec, sha256={**spec['sha256'], 'model.glb': cad_package.digest(altered)})
        with self.assertRaises(ValueError):
            cad_package.register(bad, altered)
        self.assertFalse(self.root.exists())
        path = cad_package.register(spec, glb)
        self.assertEqual(path, cad_package.register(spec, glb))
        with self.assertRaisesRegex(ValueError, '占用'):
            cad_package.register(*convert(self.source, {'mass_kg': 15}))
        (path/'model.glb').write_bytes(altered)
        with self.assertRaisesRegex(ValueError, '校验'):
            cad_package.load('demo')
        self.assertEqual(cad_package.ids(), [])

    def test_step_assembly_or_helpful_dependency_diagnostic(self):
        from tools.import_cad_robot import convert
        source = self.folder/'test.stp'
        try:
            from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox
            from OCP.gp import gp_Trsf, gp_Vec, gp_Pnt
            from OCP.STEPCAFControl import STEPCAFControl_Writer
            from OCP.TCollection import TCollection_ExtendedString as String
            from OCP.TDataStd import TDataStd_Name
            from OCP.TDocStd import TDocStd_Document
            from OCP.TopLoc import TopLoc_Location
            from OCP.XCAFDoc import XCAFDoc_DocumentTool
        except ImportError:
            with self.assertRaisesRegex(ValueError, 'cadquery-ocp-novtk'):
                convert(source, {})
            return
        doc = TDocStd_Document(String('XCAF'))
        shapes = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
        assembly = shapes.NewShape()
        for name, x, y, z, dx, dy, dz in [('CHASSIS', 0, 0, 160, 440, 240, 90),
                                          ('WHEEL_FR', 190, -190, 60, 120, 40, 120),
                                          ('WHEEL_FL', 190, 190, 60, 120, 40, 120),
                                          ('WHEEL_RL', -190, 190, 60, 120, 40, 120),
                                          ('WHEEL_RR', -190, -190, 60, 120, 40, 120)]:
            box = BRepPrimAPI_MakeBox(gp_Pnt(-dx/2, -dy/2, -dz/2), dx, dy, dz)
            label = shapes.AddShape(box.Shape(), False)
            TDataStd_Name.Set_s(label, String(name))
            transform = gp_Trsf()
            transform.SetTranslation(gp_Vec(x, y, z))
            shapes.AddComponent(assembly, label, TopLoc_Location(transform))
        shapes.UpdateAssemblies()
        writer = STEPCAFControl_Writer()
        writer.SetNameMode(True)
        self.assertTrue(writer.Transfer(doc))
        writer.Write(str(source))
        spec, glb, _ = convert(source, dict(density_kg_m3={'default': 1000}))
        cad_package.validate_package(spec, glb)
        expected = 1000 * .44 * .24 * .09
        self.assertAlmostEqual(spec['chassis']['mass_kg'], expected)
        self.assertAlmostEqual(spec['chassis']['inertia_kg_m2'][2][2], expected*(.44**2+.24**2)/12)


if __name__ == '__main__':
    unittest.main()
