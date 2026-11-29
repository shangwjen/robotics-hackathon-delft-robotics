"""2D + 3D fusion: registration with the ifm camera models and refinement from 2D edges."""
import math
import os
import tempfile
import unittest

import numpy as np

from helpers import SETTINGS, sim_frame
from wba import camera, detect, fusion, server
from wba import transforms as tf


def scene_and_2d(sc):
    xyz, amp, conf, s, _ = sim_frame(sc)
    src = camera.SimSource(sc)
    T_bc, poses = src.truth()
    img, cal = fusion.sim_render_2d(T_bc, poses, s['table_z'], (200.0, 100.0, 80.0))
    r = detect.detect(xyz, amp, conf, SETTINGS['brick'], SETTINGS['detection'])
    return r, img, cal, tf.inv_T(T_bc) @ poses[0]


def yaw_err(T, T_true):
    D = tf.inv_T(T_true) @ T
    return abs((math.degrees(math.atan2(D[1, 0], D[0, 0])) + 90) % 180 - 90)


class Fusion(unittest.TestCase):
    def test_models_and_extrinsic_round_trip(self):
        cal, T = fusion.sim_calib()
        np.testing.assert_allclose(fusion.ext_to_T(fusion.T_to_ext(T)), T, atol=1e-9)
        # optical axis projects to the principal point
        u, v = fusion.intrinsic_projection(2, cal['params'], np.array([[0, 0, 1.0]]))
        self.assertAlmostEqual(u[0], cal['params'][2] - 0.5, places=6)
        # Bouguet without distortion is a pinhole
        p = [500, 500, 320, 200, 0, 0, 0, 0, 0, 0]
        u, v = fusion.intrinsic_projection(0, p, np.array([[0.1, -0.05, 1.0]]))
        self.assertAlmostEqual(u[0], 500 * 0.1 + 320 - 0.5)
        self.assertAlmostEqual(v[0], -500 * 0.05 + 200 - 0.5)

    def test_refine_recovers_perturbed_3d(self):
        for sc, dpose in (({}, (3.0, 8.0, -5.0)),
                          ({'bricks': [{'x': 575.0, 'y': -330.0, 'yaw_deg': -35.0}]}, (-4.0, -6.0, 9.0))):
            r, img, cal, T_true = scene_and_2d(sc)
            T3 = r.candidates[0].cam_T_brick @ tf.to_T(tf.rot_z(dpose[0]), [dpose[1], dpose[2], 0])
            out = fusion.refine(img, T3, SETTINGS['brick'], cal, np.eye(4))
            Tr = np.array(out['cam_T_brick_refined'])
            with self.subTest(sc=sc):
                self.assertTrue(out['good_fit'])
                self.assertTrue(out['use_refined'])
                self.assertLess(out['edge_fit_refined_px'], out['edge_fit_3d_px'])
                self.assertLess(np.linalg.norm(Tr[:3, 3] - T_true[:3, 3]), 2.0)
                self.assertLess(yaw_err(Tr, T_true), 0.5)

    def test_wrong_registration_is_not_used(self):
        r, img, cal, _ = scene_and_2d({})
        bad = {**cal, 'ext': {**cal['ext'], 'transY': cal['ext']['transY'] + 0.12}}      # 12 cm off
        out = fusion.refine(img, r.candidates[0].cam_T_brick, SETTINGS['brick'], bad, np.eye(4))
        self.assertFalse(out['use_refined'])

    def test_no_calibration(self):
        r, img, cal, _ = scene_and_2d({})
        self.assertIn('error', fusion.refine(img, r.candidates[0].cam_T_brick, SETTINGS['brick'], None, np.eye(4)))

    def test_server_sim_and_saved_replay(self):
        s = {k: v for k, v in SETTINGS.items() if not k.startswith('_')}
        tmp = tempfile.mkdtemp()
        s = {**s, 'results_dir': tmp, 'captures_dir': tmp, 'yolo': {**s.get('yolo', {}), 'enabled': False}}
        app = server.App(s, 'sim')
        cap = app.capture()
        app.detect(cap.id)
        app.select(cap.id, 0)
        res = app.correct(cap.id)
        fu = res['fusion']
        self.assertEqual(fu['status'], 'refined', fu)
        self.assertLess(fu['shift_mm'], 3.0)
        self.assertLess(res['camera_only']['sim_check']['tcp_after_stage2_xy_error_mm'], 3.0)
        # saved frame keeps the 2D image + calibration; replay fuses again
        sv = app.save(cap.id, 470, 'sim check')
        path = sv['saved']
        self.assertAlmostEqual(sv['log']['height_minus_tape_mm'], 0.0, delta=3.0)
        self.assertEqual(sv['log']['fusion_status'], 'refined')
        self.assertTrue(os.path.exists(os.path.join(tmp, 'captures.csv')))
        app.save(cap.id)                                  # second row, no tape height
        rows = app.capture_log()
        self.assertEqual(len(rows), 2)
        self.assertEqual(rows[0]['note'], 'sim check')
        with open(os.path.join(tmp, 'captures.csv')) as fh:
            self.assertEqual(len(fh.read().strip().splitlines()), 3)
        f = camera.load_npz(path)
        self.assertIn('rgb_snapshot', f.meta)
        self.assertEqual(f.meta['rgb_snapshot']['calib']['model_id'], 2)
        app.set_source('replay', replay=path)
        c2 = app.capture()
        app.detect(c2.id)
        app.select(c2.id, 0)
        self.assertEqual(app.correct(c2.id)['fusion']['status'], 'refined')


if __name__ == '__main__':
    unittest.main()
