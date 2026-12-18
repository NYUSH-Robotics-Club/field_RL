"""Keyed, ephemeral rooms only. Live controller output is also tested in test_flash_ui.mjs."""
import asyncio
import base64
import json
import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

from aiohttp.test_utils import TestClient, TestServer
import numpy as np

from arena import cad_package
from arena.flash import HISTORY, check_drive, prepare
from arena.session import Room
from arena.world import STOP
from server import application
from tests.test_cad_import_pipeline import write_fixture
from tests.test_controller_browser import fixture
from tools.rmsim_cli import build


ROOT = Path(__file__).resolve().parents[1]
CLI = ROOT / 'tools/rmsim_cli.py'
DEMO = ROOT / 'profiles/demo.rmcar.json'
KEY = 'temporary-room-key'


class Live(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.folder = Path(self.enterContext(tempfile.TemporaryDirectory()))
        self.enterContext(patch.object(cad_package, 'ROOT', self.folder/'remote'))
        self.enterContext(patch.dict(os.environ, RMSIM_DEBUG_DIR=str(self.folder/'debug')))
        self.room = Room('ul1', self.folder/'replays')
        self.client = TestClient(TestServer(application(self.room, key=KEY)))
        await self.client.start_server()
        self.addAsyncCleanup(self.client.close)
        self.url = str(self.client.make_url('/'))
        async with asyncio.timeout(10):
            while not (await self.get('/api/flash/status')).ok:
                await asyncio.sleep(.02)

    def get(self, path):
        return self.client.get(path, params={'key': KEY})

    async def post(self, data, *, status=200, endpoint='/api/flash'):
        response = await self.client.post(endpoint, params={'key': KEY}, data=json.dumps(data),
                                          headers={'Content-Type': 'application/json'})
        self.assertEqual(response.status, status, await response.text())
        return await response.json()

    async def cli(self, *args, success=True):
        proc = await asyncio.create_subprocess_exec(sys.executable, str(CLI), *map(str, args),
                    cwd=ROOT, stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.PIPE)
        stdout, stderr = await asyncio.wait_for(proc.communicate(), timeout=60)
        self.assertEqual(proc.returncode == 0, success, stderr.decode())
        return (stdout if success else stderr).decode().strip()

    async def test_cli_workflow_physics_ws_and_revisions(self):
        out = self.folder/'test.rmcar.json'
        self.assertEqual(await self.cli('build', DEMO, '--output', out), str(out))
        report = json.loads(await self.cli('check', out))
        self.assertEqual((report['combinations'], report['failed']), (128, 0))
        no_key = await self.cli('flash', out, '--url', self.url, success=False)
        self.assertIn('403', no_key)
        args = ['--url', self.url+'#key='+KEY, '--seat', '0']
        ws = await self.client.ws_connect('/ws?key='+KEY)
        self.addAsyncCleanup(ws.close)
        await ws.send_json(dict(type='seat', i=0))

        async def frame(predicate):
            async with asyncio.timeout(8):
                while True:
                    data = await ws.receive_json()
                    self.assertNotEqual(data['type'], 'error', data)
                    if data['type'] == 'state' and predicate(data):
                        return data

        old = await frame(lambda s: s['cars'][0]['driver'])
        first = json.loads(await self.cli('flash', out, *args, '--run-check'))
        self.assertEqual(first['check']['status'], 'passed')
        self.assertEqual(first['diff']['chassis_mass_kg'], [14, 12])
        one = await frame(lambda s: s['flash'].get('0', {}).get('revision') == first['revision'])
        self.assertNotIn('wasm', json.dumps(one))
        self.assertEqual(one['roundId'], old['roundId'])
        self.assertEqual(one['cars'][0]['driver'], old['cars'][0]['driver'])
        path = '/api/flash/controller/0?revision=' + str(first['revision'])
        self.assertEqual((await self.client.get(path)).status, 403)
        self.assertEqual(await (await self.get(path)).read(), base64.b64decode(build(out)['wasm']))
        tuned = json.loads(await self.cli('tune', '--url', self.url+'?key='+KEY,
                                          '--mass', '20', '--spring', '4400', '--damping', '155',
                                          '--max-linear', '.25', '--max-angular', '.9'))
        self.assertEqual(tuned['controller'], first['controller'])
        self.assertEqual(tuned['rollback_depth'], 2)
        self.assertEqual((await self.get(path)).status, 404)
        status = json.loads(await self.cli('status', '--url', self.url, '--key', KEY))
        self.assertEqual(status['seats'][1]['revision'], 0)
        self.assertEqual(status['seats'][0]['tuning']['chassis_mass_kg'], 20)
        self.assertEqual(self.room.world.model.body('cart_0').mass[0], 20)
        self.assertEqual(self.room.world.model.body('cart_1').mass[0], 14)
        for expected in (first['tuning'], None):
            result = json.loads(await self.cli('rollback', *args))
            if expected:
                self.assertEqual(result['tuning'], expected)
            else:
                self.assertIsNone(result['controller'])
                self.assertEqual(result['tuning']['chassis_mass_kg'], 14)
        await self.cli('unlock', *args)
        await self.post(dict(seat=0), status=400, endpoint='/api/flash/rollback')

    async def test_authorization_schema_and_failed_check_are_atomic(self):
        for path in ['/api/flash/status', '/api/robots', '/local-models/custom/demo/model.glb']:
            self.assertEqual((await self.client.get(path)).status, 403)
        for path in ['/api/flash', '/api/flash/rollback']:
            self.assertEqual((await self.client.post(path, json={})).status, 403)
            r = await self.client.post(path+'?key='+KEY, headers={'Origin': 'https://elsewhere.invalid'}, json={})
            self.assertEqual(r.status, 403)
        endpoint = '/api/flash?key='+KEY
        self.assertEqual((await self.client.post(endpoint, data=b'{}')).status, 415)
        duplicate = b'{"seat":1,"seat":0,"tune":{"chassis_mass_kg":20}}'
        response = await self.client.post(endpoint, data=duplicate, headers={'Content-Type':'application/json'})
        self.assertEqual(response.status, 400)
        await self.post({'seat': 0, 'unexpected': 'x'*200}, endpoint='/api/flash/rollback', status=413)
        bundle = json.loads(DEMO.read_bytes())
        unsafe = dict(bundle, wasm=base64.b64encode(fixture(values=(3, 0, 0))).decode())
        for data in [None, [], {}, dict(seat=2, bundle=bundle), dict(seat=True, bundle=bundle),
                     dict(seat=0, bundle=bundle, run_check='true'), dict(seat=0, tune={'pid':45}),
                     dict(seat=0, tune={'chassis_mass_kg':float('nan')}),
                     dict(seat=0, vehicle=bundle['vehicle'], tune={'spring_n_per_m':4000}),
                     dict(seat=0, bundle=dict(bundle, wasm='A'*360000)), dict(seat=0, bundle=dict(bundle, wasm='!')),
                     dict(seat=0, bundle=dict(bundle, wasm=base64.b64encode(b'\0asm\1\0\0\0bad').decode())),
                     dict(seat=0, bundle=dict(bundle, path='avoid')), dict(seat=0, bundle=unsafe, run_check=True)]:
            await self.post(data, status=400)
        status = await (await self.get('/api/flash/status')).json()
        self.assertFalse(any(s['revision'] or s['rollback_depth'] for s in status['seats']))
        self.assertIsNone(self.room.fault)

    async def test_delayed_flash_cannot_overwrite_rollback(self):
        self.client.session.headers.update({'X-Debugger-Id': 'slow-test', 'X-Debugger-Token': 'x'*32})
        await self.post(dict(seat=0, tune=dict(chassis_mass_kg=18)))
        started = asyncio.Event()
        release = asyncio.Event()

        async def slow():
            yield b'{"seat":0,'
            started.set()
            await release.wait()
            yield b'"tune":{"chassis_mass_kg":20}}'

        async def submit():
            return await self.client.post('/api/flash?key='+KEY, data=slow(),
                                          headers={'Content-Type': 'application/json'})

        async with asyncio.timeout(8):
            job = asyncio.create_task(submit())
            await started.wait()
            try:
                rolled = await self.post(dict(seat=0), endpoint='/api/flash/rollback')
                self.assertEqual(rolled['tuning']['chassis_mass_kg'], 14)
            finally:
                release.set()
            self.assertEqual((await job).status, 400)
            self.assertEqual(self.room.world.tuning(0)['chassis_mass_kg'], 14)

    async def test_cad_cli_registration_paths_switch_and_rollback(self):
        source = write_fixture(self.folder)
        local = self.folder/'out'
        folder = Path(await self.cli('import-cad', source, '--output-root', local, '--controller', DEMO))
        args = ['--url', self.url+'#'+KEY, '--seat', '1']
        await self.cli('tune', '--url', self.url+'#'+KEY, '--seat', '0', '--mass', '16')
        registered = json.loads(await self.cli('flash', folder, *args, '--run-check'))
        self.assertEqual(registered['profile'], 'custom:demo')
        self.assertTrue(registered['cad'] and registered['controller'])
        catalog = (await (await self.get('/api/robots')).json())['robots']
        self.assertIn('custom:demo', [r['profile'] for r in catalog])
        glb = '/local-models/custom/demo/model.glb'
        self.assertEqual((await self.client.get(glb)).status, 403)
        self.assertEqual(await (await self.get(glb)).read(), (folder/'model.glb').read_bytes())
        (cad_package.ROOT/'link').symlink_to(folder, target_is_directory=True)
        for name in ('link/model.glb', 'demo/model.json', 'demo/controller.rmcar.json',
                     '..%2F..%2Fweb/model.glb', 'demo/../model.glb', 'demo/model.glb.bak'):
            r = await self.get('/local-models/custom/'+name)
            self.assertEqual(r.status, 404, name)
        await self.cli('tune', *args, '--damping', '150')
        self.assertEqual(self.room.world.tuning(1)['damping_ns_per_m'], 150)
        await self.cli('rollback', *args)
        await self.cli('rollback', *args)
        self.assertEqual(self.room.world.seat_profiles, ('sample', 'sample'))
        self.assertEqual(self.room.profile, 'sample')
        self.assertFalse(self.room.world.mixed)
        self.assertEqual(self.room.world.tuning(0)['chassis_mass_kg'], 16)
        await self.cli('flash', 'custom:demo', *args)
        self.assertEqual(self.room.world.seat_profiles, ('sample', 'custom:demo'))

    async def test_watch_rechecks_changed_file_and_keeps_last_good(self):
        path = self.folder/'watched.rmcar.json'
        path.write_bytes(DEMO.read_bytes())
        process = await asyncio.create_subprocess_exec(sys.executable, str(CLI), 'watch', str(path),
                    '--url', self.url, '--key', KEY, stdout=asyncio.subprocess.PIPE,
                    stderr=asyncio.subprocess.PIPE)
        try:
            async def line(stream):
                return (await asyncio.wait_for(stream.readline(), timeout=12)).decode()
            initial = json.loads(await line(process.stdout))['flash']
            path.write_text('{')
            self.assertIn('error', await line(process.stderr))
            self.assertEqual(self.room.flash.snapshot[0]['seats'][0]['revision'], initial['revision'])
            path.write_bytes((ROOT/'profiles/ethercat.rmcar.json').read_bytes())
            updated = json.loads(await line(process.stdout))['flash']
            self.assertNotEqual(updated['controller'], initial['controller'])
            self.assertEqual(updated['revision'], initial['revision']+1)
        finally:
            if process.returncode is None:
                process.terminate()
            await process.wait()


class Bench(unittest.TestCase):
    def setUp(self):
        self.folder = Path(self.enterContext(tempfile.TemporaryDirectory()))
        self.enterContext(patch.object(cad_package, 'ROOT', self.folder/'custom'))

    def test_custom_mixed_fleet_and_sensor_mount(self):
        from arena.lidar import Scanner
        from arena.world import World
        from tools.import_cad_robot import convert
        package = convert(write_fixture(self.folder), dict(id='mixed-test', drive='mixed_swerve'))
        cad_package.register(*package)
        team = ['custom:mixed-test', 'sentry', 'cross']
        world = World('ul3', profile='mixed', seat_profiles=team*2)
        self.assertEqual(world.match.seats[0].stats.role, 'infantry')
        sensor = Scanner(world, 'odin1')
        np.testing.assert_allclose(sensor.offset, [0., 0., .23], atol=1e-6)
        np.testing.assert_allclose(world.model.camera('cart_0_camera').pos, [.13, 0., .23], atol=1e-6)
        for _ in range(100):
            world.step([(0., 1., 0., True, False)]+[STOP]*5)
        steering = world.frame()['cars'][0]['drive']['steer']
        self.assertGreater(abs(steering[1]), .5)
        world.apply_tuning(0, dict(world.tuning(0), damping_ns_per_m=160))
        self.assertEqual(world.frame()['cars'][0]['drive']['steer'], steering)
        self.assertFalse(any(w.number for w in world.data.warning))

    def test_cpp_and_c_drive_entry(self):
        c = self.folder/'bench.c'
        c.write_text('#include "drive.h"\nMotion update(const Input *in) {\n'
                     ' return (Motion){in->brake?0.f:in->forward*.6f,0,0};\n}\n')
        for source in [ROOT/'profiles/control/comfort.cpp', c, ROOT/'web/team.wasm']:
            result = build(source)
            self.assertEqual(check_drive(result['vehicle'], base64.b64decode(result['wasm']))['failed'], 0)

    def test_live_response_without_reset_and_bounded_undo(self):
        room = Room('ul1', self.folder)
        room.load()
        world = room.world
        room.flash.apply(room, prepare(dict(seat=0, bundle=build(DEMO))))
        moves = [(1., 0., 0., True, False)]*2
        for _ in range(460):
            world.step(moves)
        self.assertAlmostEqual(world.frame()['cars'][0]['v'], 1.5, delta=.04)
        self.assertAlmostEqual(world.frame()['cars'][1]['v'], .9, delta=.04)
        q = world.data.qpos.copy()
        before = world.tick
        room.flash.apply(room, prepare(dict(seat=0, tune=dict(max_linear_mps=.2, chassis_mass_kg=18,
                                                              spring_n_per_m=4000, damping_ns_per_m=130))))
        np.testing.assert_array_equal(world.data.qpos, q)
        self.assertEqual(world.tick, before)
        for _ in range(380):
            world.step(moves)
        self.assertAlmostEqual(world.frame()['cars'][0]['v'], .2, delta=.04)
        self.assertAlmostEqual(world.frame()['cars'][1]['v'], .9, delta=.04)
        for i in range(HISTORY + 3):
            room.flash.apply(room, prepare(dict(seat=1, tune=dict(damping_ns_per_m=90+i))))
        self.assertEqual(len(room.flash.history[1]), HISTORY)
        self.assertEqual(len(room.flash.history[0]), 2)
        room.start_record()
        with self.assertRaises(ValueError):
            room.flash.apply(room, prepare(dict(seat=0), rollback=True))

    def test_recover_fault_and_reject_stale_update(self):
        room = Room('ul1', self.folder)
        room.load()
        room.flash.apply(room, prepare(dict(seat=0, tune=dict(chassis_mass_kg=18))))
        room.fault = 'invalid state'
        room.paused = True
        room.world.data.qpos[0] = float('nan')
        room.flash.apply(room, prepare(dict(seat=0), rollback=True))
        self.assertIsNone(room.fault)
        self.assertTrue(room.paused)
        self.assertEqual(room.world.tuning(0)['chassis_mass_kg'], 14)
        self.assertTrue(np.isfinite(room.world.data.qpos).all())
        patch = prepare(dict(seat=0, tune=dict(chassis_mass_kg=18)))
        with self.assertRaisesRegex(ValueError, '更新'):
            room.flash.apply(room, dict(patch, expected=1))
        self.assertEqual(len(room.flash.history[0]), 0)

    def test_reject_wrong_wasm_types_before_instantiation(self):
        from arena.drive_abi import validate_abi
        code = fixture()
        validate_abi(code)
        for bad in [code.replace(bytes([0x7d])*6, bytes([0x7f])*6),
                    code + bytes([8, 1, 0]), code[:32], code+bytes([0, 128])*3]:
            with self.assertRaises(ValueError):
                validate_abi(bad)

    def test_articulated_CAD_tuning_and_rollback(self):
        room = Room('ul1', self.folder, seat_profiles=['sentry', 'cross'])
        room.load()
        for i in range(2):
            original = room.world.tuning(i)
            self.assertEqual(len(room.flash.snapshot[0]['seats'][i]['cad']), 64)
            tune = dict(chassis_mass_kg=8, spring_n_per_m=4200, damping_ns_per_m=120, max_linear_mps=.6)
            room.flash.apply(room, prepare(dict(seat=i, tune=tune)))
            self.assertEqual(room.world.model.body_mass[room.world.carts[i].body_id], 8)
            room.flash.apply(room, prepare(dict(seat=i), rollback=True))
            self.assertEqual(room.world.tuning(i), original)
            self.assertFalse(room.world.vehicles)
        for _ in range(50):
            room.world.step([STOP, STOP])
        self.assertFalse(any(w.number for w in room.world.data.warning))


if __name__ == '__main__':
    unittest.main()
