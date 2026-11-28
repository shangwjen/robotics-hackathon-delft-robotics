import unittest
import numpy as np
from perception import analyze, synthetic_frame

class PerceptionTests(unittest.TestCase):
    def test_two_visible_bricks(self):
        f=synthetic_frame(); result=analyze(f['xyz'],f['amplitude'],f['confidence'])
        self.assertEqual(len(result['candidates']),2)
        for b in result['candidates']:
            self.assertAlmostEqual(b['center_camera_m'][2],.92,places=2)
            self.assertLess(b['plane_rms_mm'],1)
            self.assertEqual(len(b['outline_px']),4)
    def test_missing_depth_produces_no_candidate(self):
        f=synthetic_frame(); f['confidence'][:]=1
        with self.assertRaises(ValueError): analyze(f['xyz'],f['amplitude'],f['confidence'])
    def test_misaligned_data_rejected(self):
        f=synthetic_frame()
        with self.assertRaises(ValueError): analyze(f['xyz'],f['amplitude'][:20],f['confidence'])
    def test_mixed_pixels_discarded(self):
        f=synthetic_frame(); f['confidence'][45:95,35:135]=16384
        result=analyze(f['xyz'],f['amplitude'],f['confidence'])
        self.assertLess(len(result['candidates']),2)
if __name__=='__main__': unittest.main()
