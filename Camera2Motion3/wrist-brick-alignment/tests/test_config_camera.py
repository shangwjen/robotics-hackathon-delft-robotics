"""Calibration / TCP files, saved frames, replay."""
import os
import tempfile
import unittest

import numpy as np

from helpers import ROOT, sim_frame, write_json
from wba import camera, config


class ConfigFiles(unittest.TestCase):
    def setUp(self):
        self.d = tempfile.mkdtemp()

    def p(self, name):
        return os.path.join(self.d, name)

    def test_missing_calibration(self):
        with self.assertRaises(config.ConfigError):
            config.load_calibration(self.p('nope.json'))

    def test_wrong_mount(self):
        write_json(self.p('c.json'), {'mount': 'fixed', 'posx': [0, 0, 0, 0, 0, 0]})
        with self.assertRaises(config.ConfigError):
            config.load_calibration(self.p('c.json'))

    def test_not_rigid(self):
        write_json(self.p('c.json'), {'mount': 'eye_in_hand', 'T': [[2, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]})
        with self.assertRaises(config.ConfigError):
            config.load_calibration(self.p('c.json'))

    def test_metres_instead_of_mm(self):
        # 0.06 would be fine numerically; a translation in the thousands means wrong units
        write_json(self.p('c.json'), {'mount': 'eye_in_hand', 'posx': [0, -75000, 60000, 0, -90, 0]})
        with self.assertRaises(config.ConfigError):
            config.load_calibration(self.p('c.json'))

    def test_example_files_load(self):
        c = config.load_calibration(os.path.join(ROOT, 'config', 'calib_wrist.example.json'))
        t = config.load_tcp(os.path.join(ROOT, 'config', 'tcp.example.json'))
        self.assertTrue(c['info']['example'] and t['info']['example'])

    def test_cam2robot_format_loads(self):
        # the VIsion Plugin's Calibration.save() layout
        T = np.eye(4)
        T[:3, 3] = [10, 20, 30]
        write_json(self.p('c.json'), {'mount': 'eye_in_hand', 'T': T.tolist(), 'method': 'points', 'residual_mm': 1.2,
                                      'residual_deg': None, 'n_samples': 8, 'created': 'x', 'note': '', 'posx': [10, 20, 30, 0, 0, 0]})
        c = config.load_calibration(self.p('c.json'))
        self.assertEqual(c['info']['residual_mm'], 1.2)


class Frames(unittest.TestCase):
    def test_npz_round_trip_with_pose(self):
        xyz, amp, conf, sc, _ = sim_frame()
        f = camera.Frame(xyz, amp, conf, 'live', meta={'camera': 'O3R222'})
        path = os.path.join(tempfile.mkdtemp(), 'f.npz')
        f.save_npz(path, sc['flange_posx'])
        g = camera.load_npz(path)
        self.assertEqual(g.source, 'replay')
        self.assertEqual(g.label, 'RECORDED FRAME')
        np.testing.assert_allclose(g.xyz, xyz)
        np.testing.assert_array_equal(g.confidence, conf)
        self.assertEqual(g.meta['recorded_flange_posx'], sc['flange_posx'])
        self.assertEqual(g.meta['recorded_source'], 'live')

    def test_mm_file_is_converted(self):
        xyz, amp, conf, _, _ = sim_frame()
        path = os.path.join(tempfile.mkdtemp(), 'mm.npz')
        np.savez(path, xyz=xyz * 1000.0)            # minimal file: xyz only, in mm
        g = camera.load_npz(path)
        np.testing.assert_allclose(g.xyz, xyz, atol=1e-9)
        self.assertIn('mm', g.meta['xyz_unit_in_file'])

    def test_replay_source_steps(self):
        src = camera.ReplaySource(os.path.join(ROOT, 'data', 'samples'))
        n = src.status()['count']
        self.assertGreaterEqual(n, 5)
        first = src.status()['file']
        src.step(1)
        self.assertNotEqual(src.status()['file'], first)
        src.step(n - 1)
        self.assertEqual(src.status()['file'], first)

    def test_replay_missing_path(self):
        src = camera.ReplaySource('/no/such/place')
        self.assertIsNone(src.latest())
        self.assertIn('no .npz', src.status()['error'])

    def test_live_without_ifm3dpy_reports_error(self):
        src = camera.O3RSource('127.0.0.1', 'port2')
        st = src.status()
        self.assertFalse(st['connected'])
        self.assertTrue(st['error'])
        src.close()

    def test_capture_is_a_frozen_copy(self):
        src = camera.SimSource()
        f = src.latest()
        cap = camera.new_capture(f)
        f.xyz[:] = 0
        self.assertGreater(np.abs(cap.frame.xyz).sum(), 0)


if __name__ == '__main__':
    unittest.main()
