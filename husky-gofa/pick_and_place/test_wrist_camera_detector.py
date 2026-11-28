import math
import unittest

import cv2
import numpy as np
import PyKDL

from wrist_camera_detector import fit_brick, gray_brick_quads, project_pixel


class WristCameraDetectorTest(unittest.TestCase):
    def setUp(self):
        self.intrinsics = [500.0, 0.0, 320.0, 0.0, 500.0, 240.0, 0.0, 0.0, 1.0]
        self.distortion = np.zeros(5)
        self.camera_to_table = PyKDL.Frame(
            PyKDL.Rotation.RPY(math.pi, 0.0, 0.0),
            PyKDL.Vector(0.0, 0.0, 1.0),
        )

    def test_pixel_ray_intersects_known_brick_top(self):
        self.assertAlmostEqual(
            project_pixel(320.0, 240.0, self.intrinsics, self.distortion,
                          self.camera_to_table)[0],
            0.0,
        )
        self.assertAlmostEqual(
            project_pixel(370.0, 240.0, self.intrinsics, self.distortion,
                          self.camera_to_table)[0],
            0.092,
        )

    def test_projected_brick_footprint_matches_known_dimensions(self):
        corners = np.array([
            (266, 267), (374, 267), (374, 213), (266, 213),
        ])
        brick = fit_brick(corners, self.intrinsics, self.distortion,
                          self.camera_to_table)
        self.assertIsNotNone(brick)
        self.assertAlmostEqual(brick[0], 0.0, places=2)
        self.assertAlmostEqual(brick[1], 0.0, places=2)

    def test_gray_quadrilateral_is_detected(self):
        image = np.zeros((480, 640, 3), dtype=np.uint8)
        image[:] = (255, 0, 0)
        cv2.rectangle(image, (250, 210), (390, 270), (145, 145, 145), -1)
        quads = gray_brick_quads(image)
        self.assertEqual(len(quads), 1)


if __name__ == "__main__":
    unittest.main()
