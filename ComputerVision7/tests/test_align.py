"""Coordinate conversion and correction maths, including the refusals."""
import math
import unittest

import numpy as np

from helpers import SETTINGS, calib, sim_frame, tcp, tf
from wba import align, detect


def cand_from_base(T_base_brick, flange_posx, calib_posx=None, status='ok'):
    """A synthetic detection: the camera-frame pose that corresponds to a known base pose."""
    T_bc = tf.posx_to_T(flange_posx) @ calib(calib_posx)['T_flange_cam']
    return {'cam_T_brick': tf.inv_T(T_bc) @ T_base_brick, 'status': status, 'warnings': []}


FLANGE = [550.0, -350.0, 830.0, 0.0, 180.0, 0.0]


class Refusals(unittest.TestCase):
    def setUp(self):
        self.c = cand_from_base(tf.to_T(tf.rot_z(10), [560, -340, 380]), FLANGE)

    def test_missing_calibration(self):
        with self.assertRaises(align.Refused) as e:
            align.correction(self.c, None, tcp(), FLANGE, SETTINGS)
        self.assertIn('calibration', str(e.exception))

    def test_missing_pose(self):
        with self.assertRaises(align.Refused) as e:
            align.correction(self.c, calib(), tcp(), None, SETTINGS)
        self.assertIn('flange pose', str(e.exception))

    def test_missing_tcp(self):
        with self.assertRaises(align.Refused):
            align.correction(self.c, calib(), None, FLANGE, SETTINGS)

    def test_bad_pose(self):
        for bad in ([1, 2, 3], [1, 2, 3, 4, 5, float('nan')], 'abc'):
            with self.assertRaises(align.Refused):
                align.correction(self.c, calib(), tcp(), bad, SETTINGS)

    def test_all_reasons_listed(self):
        with self.assertRaises(align.Refused) as e:
            align.correction(self.c, None, None, None, SETTINGS)
        self.assertEqual(len(e.exception.reasons), 3)


class Correction(unittest.TestCase):
    def test_zero_when_tcp_already_on_brick(self):
        # TCP (150 mm below the flange, pointing down) exactly on the brick top centre, aligned
        T_tcp = tf.posx_to_T(FLANGE) @ tf.to_T(None, [0, 0, 150])
        T_brick = tf.to_T(T_tcp[:3, :3] @ tf.rot_y(180), T_tcp[:3, 3])       # z up, x along tool x
        r = align.correction(cand_from_base(T_brick, FLANGE), calib(), tcp(), FLANGE, SETTINGS)
        self.assertLess(r['delta_base']['distance_mm'], 1e-6)
        self.assertLess(r['delta_base']['rotation_deg'], 1e-6)
        self.assertTrue(r['suitable'], r['flags'])
        self.assertFalse(r['motion_command_sent'])

    def test_offset_and_yaw(self):
        # brick 12 mm in x, -7 mm in y, rotated 15 deg, 40 mm below the current TCP
        T_tcp = tf.posx_to_T(FLANGE) @ tf.to_T(None, [0, 0, 150])
        p = T_tcp[:3, 3] + [12, -7, -40]
        T_brick = tf.to_T(tf.rot_z(15) @ tf.rot_z(180), p)      # brick x along base -x rotated 15
        r = align.correction(cand_from_base(T_brick, FLANGE), calib(), tcp(), FLANGE, SETTINGS)
        np.testing.assert_allclose(r['delta_base']['translation_mm'], [12, -7, -40], atol=0.01)
        np.testing.assert_allclose(r['delta_base']['sideways_mm'], [12, -7, 0], atol=0.01)
        self.assertAlmostEqual(r['delta_base']['approach_along_normal_mm'], 40, places=2)
        self.assertAlmostEqual(r['delta_base']['rotation_deg'], 15, places=2)
        self.assertAlmostEqual(abs(r['delta_tool']['yaw_about_tool_z_deg']), 15, places=2)
        np.testing.assert_allclose(r['tcp_target']['position_mm'], p, atol=0.01)
        # flange target = TCP target moved back 150 mm along the tool axis (pointing down) -> 150 mm higher
        np.testing.assert_allclose(r['flange_target']['position_mm'], p + [0, 0, 150], atol=0.01)

    def test_yaw_mod_180_picks_smaller_turn(self):
        T_tcp = tf.posx_to_T(FLANGE) @ tf.to_T(None, [0, 0, 150])
        for yaw in (170.0, -170.0, 95.0):
            T_brick = tf.to_T(tf.rot_z(yaw), T_tcp[:3, 3])
            r = align.correction(cand_from_base(T_brick, FLANGE), calib(), tcp(), FLANGE, SETTINGS)
            self.assertLessEqual(r['delta_base']['rotation_deg'], 90.0 + 1e-6)

    def test_standoff(self):
        s = {**SETTINGS, 'correction': {**SETTINGS['correction'], 'standoff_mm': 50.0}}
        T_tcp = tf.posx_to_T(FLANGE) @ tf.to_T(None, [0, 0, 150])
        T_brick = tf.to_T(tf.rot_z(180), T_tcp[:3, 3] - [0, 0, 100])
        r = align.correction(cand_from_base(T_brick, FLANGE), calib(), tcp(), FLANGE, s)
        self.assertAlmostEqual(r['delta_base']['approach_along_normal_mm'], 50, places=3)

    def test_flags(self):
        T_tcp = tf.posx_to_T(FLANGE) @ tf.to_T(None, [0, 0, 150])
        T_brick = tf.to_T(tf.rot_z(180), T_tcp[:3, 3] + [90, 0, -50])
        r = align.correction(cand_from_base(T_brick, FLANGE, status='uncertain'), calib(residual=None, example=True),
                             tcp(example=True), FLANGE, SETTINGS, {'pose_delay_s': 500})
        txt = ' | '.join(r['flags'])
        self.assertFalse(r['suitable'])
        for key in ('uncertain', 'EXAMPLE file, not a measured', 'TCP is the EXAMPLE', 'no residual',
                    'sideways offset 90', 'after the capture'):
            self.assertIn(key, txt)

    def test_tilted_brick_in_base_flagged(self):
        T_tcp = tf.posx_to_T(FLANGE) @ tf.to_T(None, [0, 0, 150])
        T_brick = tf.to_T(tf.rot_x(20) @ tf.rot_z(180), T_tcp[:3, 3] - [0, 0, 30])
        r = align.correction(cand_from_base(T_brick, FLANGE), calib(), tcp(), FLANGE, SETTINGS)
        self.assertTrue(any('from level' in f for f in r['flags']))
        self.assertAlmostEqual(r['delta_tool']['tilt_change_deg'], 20, places=2)

    def test_end_to_end_sim_accuracy(self):
        xyz, amp, conf, sc, poses = sim_frame({'flange_posx': [555.0, -330.0, 750.0, 0.0, 180.0, 0.0],
                                               'bricks': [{'x': 562.0, 'y': -340.0, 'yaw_deg': 7.0}]})
        r = detect.detect(xyz, amp, conf, SETTINGS['brick'], SETTINGS['detection'])
        out = align.correction(r.candidates[0], calib(), tcp(), sc['flange_posx'], SETTINGS)
        np.testing.assert_allclose(out['tcp_target']['position_mm'], poses[0][:3, 3], atol=3.0)
        self.assertLess(abs(abs(out['delta_tool']['yaw_about_tool_z_deg']) - 7.0), 1.0)
        self.assertTrue(out['suitable'], out['flags'])

    def test_wrong_calibration_changes_result(self):
        # a calibration that is 10 mm off moves the result ~10 mm: the transform really uses it
        xyz, amp, conf, sc, poses = sim_frame()
        c = detect.detect(xyz, amp, conf, SETTINGS['brick'], SETTINGS['detection']).candidates[0]
        good = align.correction(c, calib(), tcp(), sc['flange_posx'], SETTINGS)
        p = list(sc['T_flange_cam_posx'])
        p[0] += 10
        bad = align.correction(c, calib(p), tcp(), sc['flange_posx'], SETTINGS)
        d = np.linalg.norm(np.subtract(good['brick_base']['position_mm'], bad['brick_base']['position_mm']))
        self.assertAlmostEqual(d, 10.0, delta=0.5)


if __name__ == '__main__':
    unittest.main()
