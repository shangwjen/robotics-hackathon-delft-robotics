"""Staged movement proposals (rotate only, rotate + XY) and MoveIt pose output."""
import math
import unittest

import numpy as np

from helpers import SETTINGS, calib, tcp, tf
from wba import align

FLANGE = [550.0, -350.0, 830.0, 0.0, 180.0, 0.0]


def cand_from_base(T_base_brick, flange_posx, calib_posx=None):
    T_bc = tf.posx_to_T(flange_posx) @ calib(calib_posx)['T_flange_cam']
    return {'cam_T_brick': tf.inv_T(T_bc) @ T_base_brick, 'status': 'ok', 'warnings': []}


def pose_T(mp):
    p, o = mp['pose']['position'], mp['pose']['orientation']
    return tf.to_T(tf.quat_to_R([o['x'], o['y'], o['z'], o['w']]), [p['x'] * 1000, p['y'] * 1000, p['z'] * 1000])


class Stages(unittest.TestCase):
    def run_case(self, tool):
        T_tcp = tf.posx_to_T(FLANGE) @ tool['T_flange_tcp']
        p = T_tcp[:3, 3] + [14, -9, -120]                           # brick 120 mm below the TCP, offset in XY
        T_brick = tf.to_T(tf.rot_z(20) @ T_tcp[:3, :3] @ tf.rot_y(180), p)   # turned 20 deg about vertical
        r = align.correction(cand_from_base(T_brick, FLANGE), calib(), tool, FLANGE, SETTINGS)
        return r, T_tcp, p

    def test_stage1_rotates_in_place(self):
        r, T_tcp, _ = self.run_case(tcp())
        s1 = r['stages'][0]
        self.assertEqual(s1['stage'], '1_rotate')
        np.testing.assert_allclose(s1['delta']['translation_mm'], [0, 0, 0], atol=1e-6)
        self.assertAlmostEqual(abs(s1['delta']['rotation_about_tool_z_deg']), 20, places=2)
        T1 = tf.posx_to_T(s1['tcp_posx'])
        # tool z (cup direction) unchanged: pure turn about the tool axis
        np.testing.assert_allclose(T1[:3, 2], T_tcp[:3, 2], atol=1e-4)

    def test_stage2_moves_xy_only(self):
        r, T_tcp, p = self.run_case(tcp())
        s2 = r['stages'][1]
        np.testing.assert_allclose(s2['delta']['translation_mm'], [14, -9, 0], atol=0.01)
        T2 = tf.posx_to_T(s2['tcp_posx'])
        np.testing.assert_allclose(T2[:3, 3], [p[0], p[1], T_tcp[2, 3]], atol=0.01)

    def test_flange_vs_tcp_with_offset_tool(self):
        # an L-shaped tool like the real bracket: rotating about the TCP moves the flange on an arc
        tool = {'T_flange_tcp': tf.posx_to_T([62.7, -8.3, 56.1, 0.0, 90.0, -180.0]), 'info': {'example': False}}
        flange = [500.0, -300.0, 600.0, 0.0, 90.0, 0.0]
        T_tcp = tf.posx_to_T(flange) @ tool['T_flange_tcp']
        T_brick = tf.to_T(tf.rot_z(15) @ T_tcp[:3, :3] @ tf.rot_y(180), T_tcp[:3, 3] + [5, 5, -100])
        r = align.correction(cand_from_base(T_brick, flange), calib(), tool, flange, SETTINGS)
        for s in r['stages']:
            F = pose_T(s['moveit_flange'])
            np.testing.assert_allclose(F @ tool['T_flange_tcp'], tf.posx_to_T(s['tcp_posx']), atol=0.05)
            np.testing.assert_allclose(pose_T(s['moveit_tcp']), tf.posx_to_T(s['tcp_posx']), atol=0.05)
            self.assertEqual(s['moveit_flange']['header']['frame_id'], 'base_link')
        F1 = tf.posx_to_T(r['stages'][0]['flange_posx'])
        self.assertGreater(np.linalg.norm(F1[:3, 3] - tf.posx_to_T(flange)[:3, 3]), 1.0)   # flange moved

    def test_stage_limits(self):
        T_tcp = tf.posx_to_T(FLANGE) @ tf.to_T(None, [0, 0, 150])
        T_brick = tf.to_T(tf.rot_z(80) @ T_tcp[:3, :3] @ tf.rot_y(180), T_tcp[:3, 3] + [90, 0, -100])
        r = align.correction(cand_from_base(T_brick, FLANGE), calib(), tcp(), FLANGE, SETTINGS)
        self.assertTrue(r['stages'][0]['limits'])
        self.assertTrue(r['stages'][1]['limits'])
        self.assertFalse(r['stages'][1]['ok_to_review'])


class Quaternions(unittest.TestCase):
    def test_round_trip(self):
        for p in ([0, 0, 0, 10, 20, 30], [0, 0, 0, 0, 180, 0], [0, 0, 0, -170, 95, 160], [0, 0, 0, 90, 90, -90]):
            R = tf.posx_to_T(p)[:3, :3]
            np.testing.assert_allclose(tf.quat_to_R(tf.R_to_quat(R)), R, atol=1e-9)

    def test_parse_tf_echo(self):
        txt = """At time 1732820000.123
- Translation: [0.550, -0.350, 0.830]
- Rotation: in Quaternion [0.000, 1.000, 0.000, 0.000]
- Rotation: in RPY (radian) [3.142, -0.000, 0.000]"""
        p = tf.parse_tf_echo(txt)
        np.testing.assert_allclose(tf.posx_to_T(p), tf.posx_to_T([550, -350, 830, 0, 180, 0]), atol=1e-6)
        with self.assertRaises(ValueError):
            tf.parse_tf_echo('nothing here')


if __name__ == '__main__':
    unittest.main()
