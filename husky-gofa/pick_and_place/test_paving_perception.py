import math
import unittest

import cv2
import numpy as np
import PyKDL

from layout import Layout
from paving_perception import observe, projected_polygons


class PavingPerceptionTest(unittest.TestCase):
    def setUp(self):
        self.layout = Layout()
        self.intrinsics = np.array([[500., 0., 320.], [0., 500., 240.], [0., 0., 1.]])
        self.distortion = np.zeros(5)
        self.rotation = PyKDL.Rotation.RotX(math.pi)

    def draw(self, image, camera, footprint, height, color):
        contour = next(projected_polygons([footprint], height, camera.Inverse(), self.intrinsics,
                                           self.distortion, image.shape))
        self.assertIsNotNone(contour)
        cv2.fillConvexPoly(image, contour, color)

    def test_bed_and_brick_are_distinguished_from_unobserved_slots(self):
        brick = self.layout.slots["R00C03"]
        empty = self.layout.slots["R00C01"]
        camera = PyKDL.Frame(self.rotation, PyKDL.Vector(.40, .14, .8))
        pixels = np.full((480, 640, 3), 55, dtype=np.uint8)
        self.draw(pixels, camera, brick.footprint(), self.layout.height, (175, 175, 175))
        result = observe(pixels, camera, self.intrinsics, self.distortion, self.layout)
        self.assertEqual(result["slots"][brick.id]["status"], "occupied")
        self.assertEqual(result["slots"][empty.id]["status"], "empty")
        self.assertNotIn("R25C01", result["slots"])

    def test_pallet_observation_uses_layer_height(self):
        x, y = self.layout.pallet_center
        camera = PyKDL.Frame(self.rotation, PyKDL.Vector(x, y, .75))
        pixels = np.zeros((480, 640, 3), dtype=np.uint8)
        footprint = [(x-.1, y-.05), (x+.1, y-.05), (x+.1, y+.05), (x-.1, y+.05)]
        self.draw(pixels, camera, footprint, self.layout.pallet_top + 2*self.layout.height,
                  (170, 170, 170))
        result = observe(pixels, camera, self.intrinsics, self.distortion, self.layout)
        self.assertEqual(len(result["pallet"]), 1)
        self.assertEqual(result["pallet"][0]["layer"], 1)
        self.assertEqual(result["pallet"][0]["brick_type"], "rectangle")


if __name__ == "__main__":
    unittest.main()
