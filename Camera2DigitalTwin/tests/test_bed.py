import unittest

import numpy as np

from camera2digitaltwin.bed import depth_edge_point, fit_bed_plane


class DepthBeddingTests(unittest.TestCase):
    def scene(self):
        angle = np.radians(25)
        x_axis = np.array([0., -1., 0.])
        y_axis = np.array([np.sin(angle), 0., np.cos(angle)])
        normal = np.cross(x_axis, y_axis)
        v, u = np.indices((96, 120))
        center = np.array([1.2, 0., -0.15])
        xyz = center + (u[..., None] - 60) * 0.005 * x_axis + (48 - v[..., None]) * 0.005 * y_axis
        return xyz, x_axis, y_axis, normal

    def test_selects_bedding_below_the_dominant_brick_tops(self):
        bedding, _, _, normal = self.scene()
        observed = bedding.copy()
        observed[:, 24:] += 0.08 * normal
        observed[12:17, 3:20] += np.array([0.27, 0.14, 0.09])
        rng = np.random.default_rng(4)
        observed += rng.normal(0, 0.0007, observed.shape)
        plane = fit_bed_plane(observed, np.ones(observed.shape[:2], bool), [0, 0, 1, 1], 0.08)
        np.testing.assert_allclose(plane.normal, normal, atol=0.003)
        np.testing.assert_allclose(plane.heights(bedding[20, 12]), 0., atol=0.002)
        self.assertAlmostEqual(plane.inlier_fraction, 0.20, delta=0.025)

    def test_edge_point_changes_translation_with_the_plane_and_heading_fixed(self):
        xyz, x_axis, y_axis, normal = self.scene()
        valid = np.ones(xyz.shape[:2], bool)
        plane = fit_bed_plane(xyz, valid, [0, 0, 1, 1], 0.08)
        edge = depth_edge_point(xyz, valid, plane, [12.5, 27.25], 0.0)
        np.testing.assert_allclose(edge, xyz[27, 12] + 0.0025 * x_axis - 0.00125 * y_axis, atol=1e-8)
        target = [-0.13, 0.0]
        rotation, offset = plane.plan_pose(edge, target, x_axis)
        new_edge = depth_edge_point(xyz, valid, plane, [44, 75], 0.0)
        new_rotation, new_offset = plane.plan_pose(new_edge, target, x_axis)
        np.testing.assert_allclose(rotation, np.column_stack((x_axis, y_axis, normal)), atol=1e-8)
        np.testing.assert_array_equal(new_rotation, rotation)
        np.testing.assert_allclose(edge @ rotation + offset, [*target, 0.0], atol=1e-8)
        np.testing.assert_allclose(new_edge @ new_rotation + new_offset, [*target, 0.0], atol=1e-8)
        self.assertFalse(np.allclose(offset, new_offset))

    def test_valid_points_outside_depth_roi_do_not_supply_a_plane(self):
        xyz, *_ = self.scene()
        valid = np.indices(xyz.shape[:2])[1] >= 60
        with self.assertRaisesRegex(ValueError, "Too few valid"):
            fit_bed_plane(xyz, valid, [0, 0, 0.5, 1], 0.08)

    def test_bed_normal_faces_the_camera_with_a_shifted_user_origin(self):
        xyz, _, _, normal = self.scene()
        shifted = xyz + 2.0 * normal
        plane = fit_bed_plane(shifted, np.ones(xyz.shape[:2], bool), [0, 0, 1, 1], 0.08)
        np.testing.assert_allclose(plane.normal, normal, atol=1e-8)
        self.assertAlmostEqual(plane.heights(shifted[37, 42] + 0.08 * normal), 0.08)
