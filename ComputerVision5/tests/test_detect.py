"""Detection on simulated O3R222 frames with known ground truth."""
import math
import unittest

import numpy as np

from helpers import SETTINGS, calib, sim_frame, tf, yaw_err
from wba import detect

B, D = SETTINGS['brick'], SETTINGS['detection']


def run(scene=None, **kw):
    xyz, amp, conf, sc, poses = sim_frame(scene, **kw)
    return detect.detect(xyz, amp, conf, B, D), sc, poses


def to_base(cand, sc):
    T_bc = tf.posx_to_T(sc['flange_posx']) @ calib()['T_flange_cam']
    return T_bc @ cand.cam_T_brick


class Detect(unittest.TestCase):
    def test_single_brick_measurements(self):
        r, sc, poses = run()
        self.assertTrue(r.table_visible)
        self.assertEqual(len(r.candidates), 1)
        c = r.candidates[0]
        self.assertEqual(c.status, 'ok', c.warnings)
        self.assertAlmostEqual(c.length_mm, 200, delta=6)
        self.assertAlmostEqual(c.width_mm, 100, delta=6)
        self.assertAlmostEqual(c.height_above_table_mm, 80, delta=3)
        self.assertLess(c.tilt_deg, 1.5)
        Tb = to_base(c, sc)
        self.assertLess(np.linalg.norm(Tb[:3, 3] - poses[0][:3, 3]), 3.0)
        yaw = math.degrees(math.atan2(Tb[1, 0], Tb[0, 0]))
        self.assertLess(yaw_err(yaw, 12.0), 1.0)

    def test_yaw_range(self):
        for yaw in (-60.0, -5.0, 33.0, 80.0):
            r, sc, poses = run({'bricks': [{'x': 560.0, 'y': -338.0, 'yaw_deg': yaw}]})
            c = r.candidates[0]
            Tb = to_base(c, sc)
            self.assertLess(yaw_err(math.degrees(math.atan2(Tb[1, 0], Tb[0, 0])), yaw), 1.0, yaw)

    def test_two_separate_bricks(self):
        r, sc, poses = run({'bricks': [{'x': 560.0, 'y': -338.0, 'yaw_deg': 12.0}, {'x': 545.0, 'y': -540.0, 'yaw_deg': -25.0}]})
        ok = [c for c in r.candidates if c.status == 'ok']
        self.assertEqual(len(ok), 2)
        found = sorted(to_base(c, sc)[1, 3] for c in ok)
        self.assertAlmostEqual(found[0], -540, delta=4)
        self.assertAlmostEqual(found[1], -338, delta=4)

    def test_cut_off_brick_is_flagged_incomplete(self):
        r, _, _ = run({'bricks': [{'x': 730.0, 'y': -280.0, 'yaw_deg': 0.0}]})
        self.assertTrue(r.candidates)
        c = r.candidates[0]
        self.assertTrue(c.touches_border)
        self.assertNotEqual(c.status, 'ok')
        self.assertIn('incomplete', [w[1] for w in c.warnings])

    def test_tilted_brick_is_flagged(self):
        r, _, _ = run({'bricks': [{'x': 560.0, 'y': -338.0, 'yaw_deg': 30.0, 'tilt_deg': 14.0, 'tilt_axis_deg': 30.0}]})
        c = r.candidates[0]
        self.assertAlmostEqual(c.tilt_deg, 14.0, delta=1.5)
        self.assertIn('tilt', [w[1] for w in c.warnings])

    def test_touching_bricks_flagged_as_size(self):
        r, _, _ = run({'bricks': [{'x': 560.0, 'y': -338.0, 'yaw_deg': 0.0}, {'x': 560.0, 'y': -237.0, 'yaw_deg': 0.0}]})
        codes = [w[1] for c in r.candidates for w in c.warnings]
        self.assertIn('size', codes)

    def test_empty_table_no_candidates(self):
        r, _, _ = run({'bricks': []})
        self.assertEqual(r.candidates, [])
        self.assertIn('no_candidates', [w[1] for w in r.image_warnings])

    def test_all_depth_invalid(self):
        xyz, amp, conf, _, _ = sim_frame()
        r = detect.detect(xyz, amp, np.ones_like(conf), B, D)
        self.assertEqual(r.candidates, [])
        self.assertEqual(r.image_warnings[0][1], 'no_depth')

    def test_nan_depth_is_handled(self):
        xyz, amp, conf, _, _ = sim_frame()
        xyz = xyz.copy()
        xyz[::2] = np.nan
        r = detect.detect(xyz, amp, conf, B, D)        # must not crash
        self.assertIsInstance(r.candidates, list)

    def test_holes_in_brick_depth_flag_insufficient_depth(self):
        xyz, amp, conf, sc, _ = sim_frame()
        r0 = detect.detect(xyz, amp, conf, B, D)
        c0 = r0.candidates[0]
        conf = conf.copy()
        # knock out 60 % of the pixels inside the brick outline (e.g. a black, absorbing surface)
        import cv2
        m = np.zeros(conf.shape, np.uint8)
        cv2.fillPoly(m, [np.round(np.array(c0.outline_px)).astype(np.int32)], 1)
        rng = np.random.default_rng(3)
        kill = (m > 0) & (rng.random(conf.shape) < 0.6)
        conf[kill] = 1
        r = detect.detect(xyz, amp, conf, B, D)
        codes = [w[1] for c in r.candidates for w in c.warnings] + [w[1] for w in r.image_warnings]
        self.assertTrue(any(k in codes for k in ('insufficient_depth', 'no_candidates', 'size', 'unclear_edges')), codes)
        self.assertFalse(any(c.status == 'ok' and c.area_px > 0.8 * c0.area_px for c in r.candidates))

    def test_close_up(self):
        r, sc, poses = run({'flange_posx': [560.0, -300.0, 720.0, 0.0, 180.0, 0.0],
                            'bricks': [{'x': 565.0, 'y': -335.0, 'yaw_deg': -8.0}]})
        c = r.candidates[0]
        self.assertEqual(c.status, 'ok', c.warnings)
        self.assertLess(np.linalg.norm(to_base(c, sc)[:3, 3] - poses[0][:3, 3]), 3.0)

    def test_millimetre_input(self):
        xyz, amp, conf, _, _ = sim_frame()
        r = detect.detect(xyz * 1000, amp, conf, B, D, unit='mm')
        self.assertEqual(r.candidates[0].status, 'ok')


if __name__ == '__main__':
    unittest.main()
