"""YOLO cross-check logic with given boxes (no ultralytics needed), and the 'YOLO off' path."""
import copy
import os
import tempfile
import unittest

import numpy as np

from helpers import SETTINGS, sim_frame
from wba import detect, yolo

B, D = SETTINGS['brick'], SETTINGS['detection']
Y = {**SETTINGS['yolo'], 'affects_status': True}      # cross-check logic with a trusted model


def detection():
    xyz, amp, conf, _, _ = sim_frame({'bricks': [{'x': 560.0, 'y': -338.0, 'yaw_deg': 12.0},
                                                 {'x': 545.0, 'y': -540.0, 'yaw_deg': -25.0}]})
    return detect.detect(xyz, amp, conf, B, D)


def box(poly, conf=0.9):
    return {'poly_px': [list(map(float, p)) for p in poly], 'conf': conf, 'class': 'brick'}


class CrossCheck(unittest.TestCase):
    def test_agreeing_boxes_keep_ok(self):
        r = detection()
        boxes = [box(c.outline_px) for c in r.candidates]
        s = yolo.cross_check(r, boxes, Y)
        self.assertTrue(all(c.status == 'ok' for c in r.candidates))
        self.assertTrue(all(m['agrees'] for m in s['matches']))
        self.assertEqual(s['yolo_only'], [])

    def test_untrusted_model_does_not_downgrade(self):
        r = detection()
        yolo.cross_check(r, [box(r.candidates[0].outline_px)], {**Y, 'affects_status': False})
        self.assertEqual(sorted(c.status for c in r.candidates), ['ok', 'ok'])
        self.assertIn('not_seen_by_yolo', [w[1] for c in r.candidates for w in c.warnings])

    def test_missing_yolo_box_downgrades(self):
        r = detection()
        keep = r.candidates[0].outline_px
        yolo.cross_check(r, [box(keep)], Y)
        st = sorted(c.status for c in r.candidates)
        self.assertEqual(st, ['ok', 'uncertain'])
        codes = [w[1] for c in r.candidates for w in c.warnings]
        self.assertIn('not_seen_by_yolo', codes)
        self.assertEqual(r.candidates[0].status, 'ok')          # re-ranked: ok first

    def test_shifted_box_is_partial(self):
        r = detection()
        c = r.candidates[0]
        P = np.array(c.outline_px, float)
        for dx in range(2, 60):                               # shift until the overlap is "partial"
            iou = yolo._poly_iou(c.outline_px, P + [dx, 0])
            if 0.25 < iou < 0.45:
                P = P + [dx, 0]
                break
        yolo.cross_check(r, [box(P)] + [box(x.outline_px) for x in r.candidates[1:]], Y)
        codes = [w[1] for x in r.candidates for w in x.warnings]
        self.assertIn('yolo_partial', codes)

    def test_rotated_box_flags_angle(self):
        r = detection()
        c = r.candidates[0]
        P = np.array(c.outline_px, float)
        m = P.mean(0)
        a = np.radians(20)
        R = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
        yolo.cross_check(r, [box((P - m) @ R.T + m)] + [box(x.outline_px) for x in r.candidates[1:]], Y)
        codes = [w[1] for x in r.candidates for w in x.warnings]
        self.assertTrue('yolo_angle' in codes or 'yolo_partial' in codes)

    def test_yolo_only_brick_reported(self):
        r = detection()
        boxes = [box(c.outline_px) for c in r.candidates] + [box([[5, 5], [40, 5], [40, 25], [5, 25]], 0.8)]
        s = yolo.cross_check(r, boxes, Y)
        self.assertEqual(s['yolo_only'], [2])
        self.assertIn('yolo_only', [w[1] for w in r.image_warnings])

    def test_low_conf_extra_box_ignored(self):
        r = detection()
        boxes = [box(c.outline_px) for c in r.candidates] + [box([[5, 5], [40, 5], [40, 25], [5, 25]], 0.2)]
        self.assertEqual(yolo.cross_check(r, boxes, Y)['yolo_only'], [])

    def test_no_model_is_off_not_error(self):
        d = yolo.YoloDetector(os.path.join(tempfile.mkdtemp(), 'none.pt'))
        self.assertFalse(d.available)
        self.assertIn('no YOLO model', d.status()['error'])
        self.assertEqual(d.predict(np.zeros((172, 224, 3), np.uint8)), [])

    def test_yolo_image_shape(self):
        xyz, amp, conf, _, _ = sim_frame()
        img = yolo.yolo_image(amp, xyz, (conf & 1) == 0)
        self.assertEqual(img.shape, (172, 224, 3))
        self.assertEqual(img.dtype, np.uint8)


if __name__ == '__main__':
    unittest.main()
