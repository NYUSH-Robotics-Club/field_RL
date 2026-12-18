"""Live RGB tests. Only this fixture uses cart state to pose and score scenes."""
from contextlib import closing
import json
from math import cos, pi, radians, sin
import os
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import mujoco as mj
import numpy as np

from arena import terrain
from arena.armor_vision import DEFAULT_DETECTOR_CONFIG, ArmorClassifier, load_detector_config
from arena.camera_config import DEFAULT_PATH
from arena.world import World

PROFILES = ('sentry', 'cross')
LANE = ((0., -3., 0., pi/2), (0., 3., 0., -pi/2))


def scene(profile, spawns=LANE):
    field = SimpleNamespace(build=terrain.build, spawns=lambda field: spawns)
    return World('ul3', field, profile=profile)


def place(world, seat, distance, lateral=0.):
    """Set longitudinal camera-to-face separation. Return the CAD face centre."""
    target = world.carts[1-seat]
    data = world.data
    camera = world.model.camera(world.carts[seat].camera_name).id
    xy = [lateral, data.cam_xpos[camera, 1] + (1-2*seat)*distance]
    face = target.armor_world(data)[0]['face']
    data.qpos[target.qpos_adr:target.qpos_adr+2] += xy - face[:2]
    mj.mj_forward(world.model, data)
    return target.armor_world(data)[0]['face']


class MarkerTests(unittest.TestCase):
    def test_mixed_markers_and_camera_mounts(self):
        from arena.sentry_engage import VisionEngagementPolicy
        seats = ('cross', 'sample', 'sentry', 'sentry', 'heavy', 'cross')
        with patch('arena.sentry.sentry_markers', return_value=''), \
                patch('arena.cross.cross_markers', return_value=''):
            baseline = World('ul3', profile='mixed', seat_profiles=seats)
        w = World('ul3', profile='mixed', seat_profiles=seats)
        m = w.model
        self.assertEqual(mj.mj_getTotalmass(m), mj.mj_getTotalmass(baseline.model))
        self.assertEqual(w.data.ncon, baseline.data.ncon)
        np.testing.assert_array_equal(w.data.M, baseline.data.M)
        mounts = {'cross': [0.01, 0., 0.], 'sentry': [0., 0.02, 0.]}
        config = {'mounts': {k: {'translation_m': v} for k, v in mounts.items()}}
        with closing(VisionEngagementPolicy(camera_config=config)) as policy:
            for i, profile in enumerate(seats):
                if profile not in PROFILES:
                    continue
                with self.subTest(seat=i, profile=profile):
                    marker = m.body(f'cart_{i}_markers')
                    mask = m.geom_bodyid == marker.id
                    self.assertEqual(marker.mass[0], 0)
                    np.testing.assert_array_equal(m.geom_contype[mask], 0)
                    np.testing.assert_array_equal(m.geom_conaffinity[mask], 0)
                    for index in range(4):
                        for side in ('left', 'right'):
                            bar = m.geom(f'cart_{i}_marker{index}_{side}')
                            self.assertEqual(bar.bodyid[0], marker.id)
                            expected = ([1., .04, .04, 1.], [.04, .32, 1., 1.])[w.teams[i]]
                            np.testing.assert_allclose(bar.rgba, expected)
                    vision = policy._ensure_vision(w, i)
                    self.assertEqual(vision.profile, profile)
                    np.testing.assert_array_equal(vision.mount_t, mounts[profile])
                    vision.update(w.data, 0.)
                    self.assertEqual(vision.frame_count, 1)

    def test_visual_only_and_panel_indexing(self):
        for profile in PROFILES:
            with self.subTest(profile=profile):
                with patch(f'arena.{profile}.{profile}_markers', return_value=''):
                    baseline = scene(profile)
                w = scene(profile)
                m, d = w.model, w.data
                self.assertEqual(d.ncon, baseline.data.ncon)
                self.assertEqual(mj.mj_getTotalmass(m), mj.mj_getTotalmass(baseline.model))
                np.testing.assert_array_equal(d.M, baseline.data.M)
                for seat, cart in enumerate(w.carts):
                    parent = m.body(f'cart_{seat}')
                    before = baseline.model.body(f'cart_{seat}')
                    np.testing.assert_array_equal(parent.inertia, before.inertia)
                    np.testing.assert_array_equal(parent.mass, before.mass)
                    child = m.body(f'cart_{seat}_markers')
                    self.assertEqual(child.parentid[0], parent.id)
                    self.assertEqual(child.mass[0], 0.)
                    np.testing.assert_array_equal(child.inertia, 0.)
                    mask = m.geom_bodyid == child.id
                    self.assertGreaterEqual(mask.sum(), 16)
                    self.assertTrue(np.all(m.geom_matid[mask] >= 0))
                    np.testing.assert_array_equal(m.mat_rgba[m.geom_matid[mask], 3], 0.)
                    for attr in (m.geom_contype, m.geom_conaffinity, m.geom_group):
                        np.testing.assert_array_equal(attr[mask], 0)
                    plates = cart.armor_world(d)
                    self.assertEqual(len(plates), 4)
                    for index, plate in enumerate(plates):
                        if profile == 'cross':
                            self.assertEqual(plate['geom'], m.body_geomadr[parent.id]+1+index)
                            self.assertEqual(plate['geom'], m.geom(f'cart_{seat}_panel{index}').id)
                        prefix = f'cart_{seat}_marker{index}_'
                        a, b = (m.geom(prefix + part) for part in ('left', 'right'))
                        for bar in (a, b):
                            self.assertEqual(bar.bodyid[0], child.id)
                            expected = ([1., .04, .04, 1.], [.04, .32, 1., 1.])[w.teams[seat]]
                            np.testing.assert_allclose(bar.rgba, expected)
                            np.testing.assert_allclose(2*bar.size[1:], [.009, .055])
                            rot = d.geom_xmat[bar.id].reshape(3, 3)
                            np.testing.assert_allclose(rot[:, 0], plate['normal'], atol=1e-8)
                            np.testing.assert_allclose(rot[:, 2], plate['up'], atol=1e-8)
                        left, right = d.geom_xpos[a.id], d.geom_xpos[b.id]
                        self.assertAlmostEqual(np.linalg.norm(right-left), .135)
                        np.testing.assert_allclose((left+right)/2, plate['face']+.0047*plate['normal'],
                                                   atol=1e-8)
                        np.testing.assert_allclose(d.geom(prefix+'glyph').xpos, (left+right)/2)
                        np.testing.assert_allclose(m.geom(prefix+'glyph').rgba, 1.)
                        np.testing.assert_allclose(m.geom(prefix+'back').size[1:]*2, [.128, .058])


class OpticalTests(unittest.TestCase):
    def test_six_metre_capture_survives_deferred_readback(self):
        for seat in (0, 1):
            w = scene('sentry')
            self.assertFalse(w.model.light_castshadow.any())
            self.assertEqual(w.model.vis.quality.shadowsize, 0)
            with closing(w.carts[seat].armor_vision(w.teams[seat])) as camera:
                self.assertEqual((camera.width, camera.height, camera.fps), (800, 600, 30))
                camera.defer_render = True
                face = place(w, seat, 6.).copy()
                camera.update(w.data, 0.)
                place(w, seat, 3., .2)
                self.assertTrue(camera.render_due(.01))
                camera.finish_capture()
                self.assertFalse(camera.update(w.data, .032).valid)
                track = camera.update(w.data, .033)
                self.assertTrue(track.valid)
                self.assertLessEqual(np.linalg.norm(track.pos_world - face), .02)
                self.assertEqual(camera.frame_count, 1)

    def test_static_both_colours(self):
        for profile in PROFILES:
            for seat in (0, 1):
                w = scene(profile)
                with closing(w.carts[seat].armor_vision(w.teams[seat])) as vision:
                    for distance in (1.5, 3., 4.5, 6.):
                        with self.subTest(profile=profile, seat=seat, distance=distance):
                            face = place(w, seat, distance)
                            vision.reset()
                            self.assertFalse(vision.update(w.data, 0.).valid)
                            track = vision.update(w.data, vision.latency_s)
                            self.assertTrue(track.valid)
                            self.assertEqual(track.raw_detections, 1)
                            self.assertLess(np.linalg.norm(track.pos_world-face), .25)
                            if distance == 6.:
                                self.assertLessEqual(np.linalg.norm(track.pos_world-face), .02)

    def test_oblique_plate_scale(self):
        for profile in PROFILES:
            w = scene(profile)
            offset = w.carts[1].qpos_adr + 3
            with closing(w.carts[0].armor_vision(0, camera_config={'latency_ms': 0})) as vision:
                for yaw in (-35, 35):
                    half = radians(yaw-90)/2
                    w.data.qpos[offset:offset+4] = [cos(half), 0., 0., sin(half)]
                    mj.mj_forward(w.model, w.data)
                    for distance in (1.5, 3., 4.5):
                        with self.subTest(profile=profile, yaw=yaw, distance=distance):
                            face = place(w, 0, distance)
                            vision.reset()
                            track = vision.update(w.data, 0.)
                            self.assertTrue(track.valid)
                            self.assertLess(np.linalg.norm(track.pos_world-face), .25)

    def test_motion_latency_and_prediction(self):
        for profile in PROFILES:
            for seat in (0, 1):
                w = scene(profile)
                speed = .75*(1-2*seat)
                options = {'fps': 30, 'latency_ms': 75}
                with self.subTest(profile=profile, seat=seat), closing(
                        w.carts[seat].armor_vision(w.teams[seat], camera_config=options)) as vision:
                    for i in range(31):
                        now = i/30
                        face = place(w, seat, 3., speed*(now-.5))
                        track = vision.update(w.data, now)
                        if i < 3:
                            self.assertFalse(track.valid)
                            self.assertEqual(track.raw_detections, 0)
                            self.assertIsNone(vision.predict(now))
                        else:
                            self.assertTrue(track.valid)
                            self.assertAlmostEqual(track.age_s, .1)
                        if i == 2:
                            self.assertFalse(vision.update(w.data, .07499).valid)
                            first = vision.update(w.data, .075)
                            self.assertTrue(first.valid)
                            self.assertEqual(first.frame_count, 3)
                            self.assertAlmostEqual(first.age_s, .075)
                            self.assertLess(np.linalg.norm(first.pos_world - face + [speed*now, 0, 0]), .08)
                    self.assertEqual(track.frame_count, 31)
                    self.assertLess(np.linalg.norm(track.pos_world-face), .08)
                    self.assertLess(np.linalg.norm(np.array(track.vel_world) - [speed, 0, 0]), .15)
                    future, velocity = vision.predict(now, dt_ahead=.2)
                    np.testing.assert_allclose(velocity, track.vel_world)
                    np.testing.assert_allclose(future, track.pos_world + .2*velocity)
                    self.assertLess(np.linalg.norm(future - face - [speed*.2, 0, 0]), .10)
                    self.assertIsNone(vision.predict(now+1.))

    def test_ul3_barrier_occludes_real_image(self):
        # Move the whole baseline sideways from the clear lane to the red
        # platform and its 0.4 m barrier. Relative poses stay the same.
        for profile in PROFILES:
            w = scene(profile, ((.75, -1.5, 0., pi), (-4.35, -1.5, 0., 0.)))
            with self.subTest(profile=profile), closing(
                    w.carts[0].armor_vision(0, camera_config={'latency_ms': 0})) as vision:
                self.assertEqual(vision.update(w.data, 0.).raw_detections, 1)
                for cart in w.carts:
                    w.data.qpos[cart.qpos_adr+1] = .65
                mj.mj_forward(w.model, w.data)
                blocked = vision.update(w.data, .05)
                self.assertEqual(blocked.raw_detections, 0)
                self.assertTrue(blocked.valid)  # coasting on the previous observation
                self.assertFalse(vision.update(w.data, .6).valid)

    def test_file_overrides_and_weights_reload(self):
        original = load_detector_config()['weights_resolved']
        for profile in PROFILES:
            with self.subTest(profile=profile), TemporaryDirectory() as folder:
                w = scene(profile)
                face = place(w, 0, 3., .35)
                fovy = w.model.cam_fovy.copy()
                camera, config, weights = (Path(folder, name) for name in ('lens.json', 'det.json', 'net.npz'))
                params = json.loads(DEFAULT_PATH.read_text())
                params.update(fps=20, latency_ms=0, intrinsics=dict(fx=1600, fy=1820, cx=628, cy=581),
                              distortion=dict(k1=-.18, k2=.025, p1=.001, p2=-.002, k3=.001),
                              noise=dict(pixel_std=.1, range_std_m=.001))
                params['mounts'][profile] = dict(translation_m=[.055, .017, -.12], rpy_deg=[1, -2, 3])
                camera.write_text(json.dumps(params))
                det = json.loads(DEFAULT_DETECTOR_CONFIG.read_text())
                det['weights_path'] = str(weights)
                det['kalman']['min_confirm_frames'] = 2
                config.write_text(json.dumps(det))
                with np.load(original) as net:
                    blank = {key: np.zeros_like(net[key]) for key in net}
                blank['b2'][:] = -10.
                np.savez(weights, **blank)
                with patch.dict(os.environ, RM_CAMERA_CONFIG=str(camera), RM_ARMOR_CONFIG=str(config),
                                RM_ARMOR_MODEL=str(original)), closing(w.carts[0].armor_vision(0)) as vision:
                    self.assertEqual(vision.status()['camera_config'], str(camera.resolve()))
                    self.assertEqual(vision.status()['detector_config'], str(config.resolve()))
                    self.assertEqual(vision.status()['weights_path'], original)
                    self.assertEqual(vision.fps, 20)
                    self.assertFalse(vision.update(w.data, 0.).valid)
                    self.assertEqual(vision.update(w.data, .049).frame_count, 1)
                    track = vision.update(w.data, .05)
                    self.assertTrue(track.valid)
                    self.assertLess(np.linalg.norm(track.pos_world-face), .15)
                    vision.classifier.load(weights)
                    self.assertEqual(vision.update(w.data, .1).raw_detections, 0)
                with closing(w.carts[0].armor_vision(0, camera_config=camera, detector_config=config,
                                                     weights_path=weights)) as vision:
                    self.assertEqual(vision.update(w.data, 0.).raw_detections, 0)
                    vision.classifier.load(original)
                    self.assertEqual(vision.update(w.data, .05).raw_detections, 1)
                np.testing.assert_array_equal(w.model.cam_fovy, fovy)

    def test_no_fallback_for_missing_or_incompatible_weights(self):
        with TemporaryDirectory() as folder:
            with self.assertRaises(FileNotFoundError):
                ArmorClassifier(Path(folder, 'missing.npz'))
        with self.assertRaises(ValueError):
            ArmorClassifier(load_detector_config()['weights_resolved'], patch_size=1)
