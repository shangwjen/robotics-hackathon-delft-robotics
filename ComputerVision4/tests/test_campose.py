"""Camera-only correction: no flange pose used; checked against the simulator's ground truth."""
import math
import unittest

import numpy as np

from helpers import SETTINGS
from wba import campose, server
from wba import transforms as tf


def run_scene(**scene):
    s = {k: v for k, v in SETTINGS.items() if not k.startswith('_')}
    s = {**s, 'results_dir': '/tmp/wba_test_results', 'yolo': {**s.get('yolo', {}), 'enabled': False}}
    app = server.App(s, 'sim')
    app.set_source('sim', scene=scene)
    cap = app.capture()
    app.detect(cap.id)
    app.select(cap.id, 0)
    return app.correct(cap.id)


class CameraOnly(unittest.TestCase):
    def test_scenes_match_truth(self):
        scenes = [
            {},                                                                     # default: 12 deg, small offset
            {'bricks': [{'x': 590.0, 'y': -320.0, 'yaw_deg': -30.0}]},
            {'bricks': [{'x': 530.0, 'y': -370.0, 'yaw_deg': 75.0}], 'flange_posx': [550.0, -350.0, 780.0, 40.0, 180.0, 10.0]},
            {'bricks': [{'x': 560.0, 'y': -350.0, 'yaw_deg': 5.0}], 'flange_posx': [540.0, -345.0, 830.0, 0.0, 174.0, 0.0]},
        ]
        for sc in scenes:
            r = run_scene(**sc)
            co = r['camera_only']
            chk = co['sim_check']
            with self.subTest(scene=sc):
                self.assertEqual(co['refused'], [])
                self.assertFalse(co['motion_command_sent'])
                self.assertLess(chk['tcp_after_stage2_xy_error_mm'], 3.0)
                self.assertLess(chk['tool_yaw_error_after_stage2_deg'], 1.5)
                self.assertLess(abs(chk['tcp_height_change_mm']), 1.0)
                self.assertAlmostEqual(co['camera']['height_above_table_mm'], chk['camera_height_true_mm'], delta=4.0)
                self.assertEqual(len(co['view3d']['points_mm'][0]), 3)
                # stage 1 keeps the TCP in place
                self.assertLess(np.linalg.norm(co['stages'][0]['relative_tcp_move']['translation_mm']), 0.5)
                # base check against the true pose (entered by the simulator)
                self.assertLess(abs(co['base_partial']['check_vs_entered_pose']['flange_z_diff_mm']), 5.0)

    def test_fold180(self):
        self.assertEqual(campose._fold180(170.0), -10.0)
        self.assertEqual(campose._fold180(-95.0), 85.0)
        self.assertEqual(campose._fold180(90.0), 90.0)

    def test_without_mounting_still_gives_camera_pose(self):
        cand = {'cam_T_brick': tf.to_T(tf.rot_y(-90) @ tf.rot_z(0), [500.0, 0, 0]).tolist(), 'status': 'ok',
                'length_mm': 200.0, 'width_mm': 100.0}
        table = {'is_table': True, 'normal_cam': [-1.0, 0, 0], 'point_cam_mm': [580.0, 0, 0]}
        out = campose.correction(cand, table, SETTINGS['brick'], None, None, SETTINGS)
        self.assertEqual(out['stages'], [])
        self.assertTrue(out['refused'])
        self.assertAlmostEqual(out['camera']['height_above_table_mm'], 580.0, delta=0.5)
        self.assertAlmostEqual(out['camera']['view_axis_from_straight_down_deg'], 0.0, delta=0.1)


if __name__ == '__main__':
    unittest.main()
