import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from arena.camera_config import DEFAULT_PATH, load_camera_config


class CameraPresetTests(unittest.TestCase):
    def test_file_precedence_reload_and_profile_isolation(self):
        with TemporaryDirectory() as folder:
            file = Path(folder, 'preset.json')
            values = json.loads(DEFAULT_PATH.read_text())
            self.assertFalse(values['metadata']['calibrated'])
            values['mounts']['cross']['translation_m'][1] = .02
            values['fps'] = 42
            file.write_text(json.dumps(values))
            with patch.dict(os.environ, RM_CAMERA_CONFIG=str(file)):
                cross = load_camera_config(profile='cross', overrides={'intrinsics': {'fy': 300}})
                self.assertEqual(cross['mount']['translation_m'][1], .02)
                self.assertEqual(cross['intrinsics']['fy'], 300)
                self.assertEqual(cross['fps'], 42)
                self.assertEqual(cross['source'], str(file.resolve()))
                self.assertEqual(load_camera_config(DEFAULT_PATH)['source'], str(DEFAULT_PATH))
                values['fps'] = 60
                file.write_text(json.dumps(values))
                sentry = load_camera_config({'distortion': {'p1': -.01}})
                self.assertEqual(sentry['fps'], 60)
                self.assertEqual(sentry['mount']['translation_m'][1], 0)
                self.assertEqual(sentry['intrinsics'], values['intrinsics'])
                self.assertEqual(sentry['distortion']['p1'], -.01)
                self.assertEqual(load_camera_config(file)['distortion'], values['distortion'])

    def test_bad_profiles_and_invalid_overrides(self):
        with self.assertRaises(ValueError):
            load_camera_config(DEFAULT_PATH, 'missing')
        for change in ({'width': False}, {'latency_ms': -1}, {'noise': {'pixel_std': -1}},
                       {'fps': 0}, {'distortion': {'k1': float('nan')}}, {'intrinsics': {'fx': 0}},
                       {'mounts': {'sentry': {'translation_m': [0, 0]}}}, {'intrinsic': {}}):
            with self.subTest(change=change), self.assertRaises(ValueError):
                load_camera_config(DEFAULT_PATH, overrides=change)
