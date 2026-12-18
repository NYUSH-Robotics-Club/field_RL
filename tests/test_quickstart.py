"""One-shot and save/watch exercises on a fresh keyed loopback server, no installed CAD."""
import asyncio
import hashlib
import json
import os
from pathlib import Path
import signal
import socket
import sys
import tempfile
import unittest

from aiohttp import ClientSession

ROOT = Path(__file__).resolve().parents[1]
CLI = ROOT/'tools/rmsim_cli.py'


class Quickstart(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.tmp = Path(self.enterContext(tempfile.TemporaryDirectory()))
        self.env = dict(os.environ, RMSIM_KEY='test-secret', RMSIM_DEBUG_DIR=str(self.tmp/'auth'),
                        RMSIM_CUSTOM_ROOT=str(self.tmp/'custom'), RMSIM_RECORDINGS=str(self.tmp/'records'))
        with socket.socket() as sock:
            sock.bind(('127.0.0.1', 0))
            self.port = sock.getsockname()[1]
        self.url = f'http://127.0.0.1:{self.port}'
        self.client = await self.enterAsyncContext(ClientSession())

    async def stop_server(self, pid):
        os.kill(pid, signal.SIGTERM)
        async with asyncio.timeout(12):
            while True:
                try:
                    _, writer = await asyncio.open_connection('127.0.0.1', self.port)
                except ConnectionRefusedError:
                    return
                writer.close()
                await writer.wait_closed()
                await asyncio.sleep(.05)

    async def run_cli(self, *args, error=None, watch=False):
        process = await asyncio.create_subprocess_exec(sys.executable, str(CLI), *map(str, args),
                    '--url', self.url, cwd=ROOT, env=self.env,
                    stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.PIPE)
        if watch:
            self.addAsyncCleanup(self.stop_watch, process)
            return process
        out, err = await asyncio.wait_for(process.communicate(), timeout=60)
        self.assertNotIn(self.env['RMSIM_KEY'].encode(), out + err)
        if error:
            self.assertNotEqual(process.returncode, 0)
            self.assertIn(error, err.decode())
            return
        self.assertEqual(process.returncode, 0, err.decode())
        report = json.loads(out)
        if report.get('server_pid'):
            self.addAsyncCleanup(self.stop_server, report['server_pid'])
        return report

    async def stop_watch(self, process):
        if process.returncode is None:
            process.terminate()
            await asyncio.wait_for(process.wait(), timeout=10)

    async def drive(self, report, room):
        """Fetch the newly published module and exercise the flashed physics in this room."""
        flash = report['flash']
        self.assertEqual(report['check']['combinations'], 128)
        self.assertEqual(flash['check']['failed'], 0)
        query = dict(key=self.env['RMSIM_KEY'], room=room)
        async with self.client.get(self.url + '/api/flash/controller/0',
                                   params=dict(query, revision=flash['revision'])) as response:
            self.assertEqual(response.status, 200)
            wasm = await response.read()
            self.assertEqual(wasm[:4], b'\0asm')
            self.assertEqual(hashlib.sha256(wasm).hexdigest(), flash['controller'])
        async with self.client.ws_connect(self.url + '/ws', params=query) as ws, asyncio.timeout(12):
            await ws.send_json(dict(type='seat', i=0))
            while True:
                frame = await ws.receive_json()
                self.assertNotEqual(frame['type'], 'error', frame)
                if frame['type'] != 'state' or not frame['cars'][0]['driver']:
                    continue
                self.assertEqual(frame['flash']['0']['controller'], flash['controller'])
                self.assertEqual(frame['seatProfiles'][0], flash['profile'])
                await ws.send_json(dict(type='input', f=.5, boost=True))
                if frame['cars'][0]['v'] > .15:
                    return

    async def test_cpp_auto_start_and_named_room_cad_bundle(self):
        original = await self.run_cli('quickstart', 'profiles/control/comfort.cpp', '--auto-start',
                                      '--debugger', 'mechanics', '--vehicle', 'profiles/import-example.json')
        self.assertIsInstance(original['server_pid'], int)
        self.assertEqual(original['flash']['tuning']['chassis_mass_kg'], 12)
        self.assertEqual(original['lock']['model_key'], 'profile:sample')
        await self.drive(original, 'default')
        await self.run_cli('quickstart', 'profiles/demo.rmcar.json', '--debugger', 'second', error='409')
        await self.run_cli('unlock', '--debugger', 'mechanics')
        result = await self.run_cli('quickstart', '--vehicle', 'profiles/sample.json', '--debugger', 'second')
        self.assertEqual(result['flash']['tuning']['chassis_mass_kg'], 14)
        self.assertIsNone(result['server_pid'])
        created = await self.run_cli('rooms', 'create', 'design', '--seat-profiles', 'sample', 'heavy')
        self.assertEqual(created['id'], 'design')
        self.assertEqual((await self.run_cli('rooms'))['count'], 2)
        report = await self.run_cli('quickstart', '--cad', 'local-models/sentry.glb',
                                    '--manifest', 'profiles/cad-import-example.json',
                                    '--controller', 'profiles/demo.rmcar.json',
                                    '--room', 'design', '--auto-start', '--debugger', 'mechanics')
        self.assertIsNone(report['server_pid'])
        self.assertTrue(report['validation']['passed'])
        self.assertEqual(report['lock']['model_key'], 'custom:sentry-demo')
        self.assertEqual(report['url'], self.url+'/?room=design')
        self.assertTrue((self.tmp/'custom/sentry-demo/validation.json').exists())
        await self.drive(report, 'design')
        self.assertEqual((await self.run_cli('status'))['seats'][0]['profile'], 'sample')
        await self.run_cli('unlock', 'custom:sentry-demo', '--debugger', 'mechanics')
        self.assertTrue((await self.run_cli('rooms', 'delete', 'design'))['ok'])

    async def test_task_watch_recompile_reject_invalid_and_revise_geometry(self):
        task = next(t for t in json.loads((ROOT/'.vscode/tasks.json').read_bytes())['tasks']
                    if t['label'] == 'RM-Sim: One-Click Real→Sim & Live Tune (Watch)')
        source, manifest = self.tmp/'drive.cpp', self.tmp/'cad.json'
        source.write_bytes((ROOT/'profiles/control/comfort.cpp').read_bytes())
        manifest.write_bytes((ROOT/'profiles/cad-import-example.json').read_bytes())
        args = task['args'][2:].copy()
        args.remove('--open')
        self.assertEqual(args.pop(args.index('--url')+1), 'http://127.0.0.1:18765')
        args.remove('--url')
        args[args.index('profiles/control/comfort.cpp')] = source
        args[args.index('--manifest')+1] = manifest
        process = await self.run_cli(*args, watch=True)

        async def result():
            line = await asyncio.wait_for(process.stdout.readline(), timeout=60)
            if not line:
                self.fail((await process.stderr.read()).decode())
            return json.loads(line)

        start = await result()
        self.addAsyncCleanup(self.stop_server, start['server_pid'])
        self.assertEqual(start['lock']['model_key'], 'custom:sentry-live')
        await self.drive(start, 'default')
        name = start['lock']['debugger_id']
        await self.run_cli('tune', '--debugger', 'other', '--mass', '14', error=name)
        tuned = await self.run_cli('tune', '--debugger', name, '--damping', '135')
        self.assertEqual(tuned['tuning']['damping_ns_per_m'], 135)
        original = source.read_text()
        source.write_text(original.replace('if(in.brake) return {};', 'if(!in.brake) return {3.f,0,0};'))
        self.assertIn('128', (await asyncio.wait_for(process.stderr.readline(), timeout=20)).decode())
        self.assertEqual((await self.run_cli('status'))['seats'][0]['revision'], tuned['revision'])
        source.write_text(original.replace('.7f', '.5f'))
        second = await result()
        self.assertEqual(start['cad_revision'], second['cad_revision'])
        self.assertNotEqual(start['flash']['controller'], second['flash']['controller'])
        self.assertEqual(second['flash']['profile'], 'custom:sentry-live')
        settings = json.loads(manifest.read_bytes())
        settings['mass_kg'] += .5
        manifest.write_text(json.dumps(settings))
        changed = await result()
        self.assertRegex(changed['flash']['profile'], '^custom:sentry-live-[0-9a-f]{10}$')
        self.assertNotEqual(changed['cad_revision'], second['cad_revision'])
        # VS Code closes the terminal with SIGHUP on macOS and Linux.
        process.send_signal(getattr(signal, 'SIGHUP', signal.SIGTERM))
        await asyncio.wait_for(process.wait(), timeout=10)
        self.assertEqual(process.returncode, 0)
        self.assertEqual((await self.run_cli('locks'))['locks'], [])


if __name__ == '__main__':
    unittest.main()
