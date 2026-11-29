import unittest

import numpy as np

from helpers import tf


class Transforms(unittest.TestCase):
    def test_posx_round_trip(self):
        for p in ([100, -200, 300, 10, 20, 30], [0, 0, 0, 0, 180, 0], [5, 6, 7, -170, 95, 160]):
            T = tf.posx_to_T(p)
            self.assertTrue(tf.is_rigid(T))
            np.testing.assert_allclose(tf.posx_to_T(tf.T_to_posx(T, p[5])), T, atol=1e-9)

    def test_inverse(self):
        T = tf.posx_to_T([10, 20, 30, 40, 50, 60])
        np.testing.assert_allclose(T @ tf.inv_T(T), np.eye(4), atol=1e-12)

    def test_rotvec(self):
        np.testing.assert_allclose(tf.rotvec(tf.rot_z(30)), [0, 0, 30], atol=1e-9)
        np.testing.assert_allclose(tf.rotvec(tf.rot_x(-45)), [-45, 0, 0], atol=1e-9)
        self.assertAlmostEqual(tf.angle_deg(tf.rot_y(180)), 180.0, places=6)
        self.assertAlmostEqual(tf.angle_deg(np.eye(3)), 0.0)

    def test_as_T_rejects_bad_shape(self):
        with self.assertRaises(ValueError):
            tf.as_T([1, 2, 3, 4])


if __name__ == '__main__':
    unittest.main()
