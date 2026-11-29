"""Regression on a real O3R222 capture (2026-11-29, VPU port4 3D + port2 2D, camera 630 mm above a
bubble-wrapped table by tape, one 200 x 100 x 80 brick). Saved by a version with the wrong extrinsic
rotation order: loading must repair it."""
import os
import unittest

import cv2
import numpy as np

from helpers import ROOT, SETTINGS
from wba import camera, campose, detect, fusion

PATH = os.path.join(ROOT, 'data', 'samples', 'real_o3r222_brick_tape630mm.npz')


class RealCapture(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.f = camera.load_npz(PATH)
        cls.r = detect.detect(cls.f.xyz, cls.f.amplitude, cls.f.confidence, SETTINGS['brick'], SETTINGS['detection'])

    def test_repaired_head_frame(self):
        self.assertIn('repaired', self.f.meta)
        dc = camera.depth_check(self.f)
        self.assertTrue(dc['agree'])
        np.testing.assert_allclose(dc['optical_centre_in_xyz_frame_mm'], [15.0, 0.0, 8.4], atol=1.0)
        R = camera.optical_axes(self.f.xyz, self.f.valid_mask())
        self.assertGreater(R[2, 2], 0.99)                 # viewing direction = head +Z

    def test_brick_and_camera_height(self):
        c = self.r.candidates[0]
        self.assertAlmostEqual(c.length_mm, 200, delta=8)
        self.assertAlmostEqual(c.width_mm, 100, delta=8)
        ok = self.f.valid_mask()
        m = ok & (self.f.radial > 1e-3)
        o, _ = camera.optical_centre(self.f.xyz[m] * 1000, self.f.radial[m] * 1000)
        out = campose.correction(c, self.r.table, SETTINGS['brick'], None, None, SETTINGS,
                                 optics={'R': camera.optical_axes(self.f.xyz, ok), 'o': o})
        cam = out['camera']
        self.assertLess(cam['view_axis_from_straight_down_deg'], 5.0)
        # measured: 569 mm above the brick top; tape said 630 - 80 = 550 (tape reference point unknown)
        self.assertAlmostEqual(cam['height_above_brick_top_mm'], 569, delta=8)
        self.assertIn('brick top minus', out['brick']['table_source'])     # bubble wrap reads ~10 mm far

    def test_2d_registration(self):
        rgb = self.f.meta['rgb_snapshot']
        img = cv2.imdecode(np.frombuffer(rgb['jpeg'], np.uint8), cv2.IMREAD_COLOR)
        out = fusion.refine(img, self.r.candidates[0].cam_T_brick, SETTINGS['brick'], rgb['calib'], np.eye(4),
                            SETTINGS['fusion'])
        self.assertEqual(out['registration_order'], 'xyz')
        self.assertLess(out['edge_fit_3d_px'], 3.5)        # 3D lands on the brick in the 2D image
        self.assertTrue(out['use_refined'])
        self.assertLess(out['shift_mm'], 10)


if __name__ == '__main__':
    unittest.main()
