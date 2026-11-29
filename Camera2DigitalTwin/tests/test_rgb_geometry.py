import copy
import unittest

import cv2
import numpy as np

from camera2digitaltwin.bed import BedPlane
from camera2digitaltwin.rgb_geometry import fit_rgb_bed_projection, load_rgb_geometry


def fixture():
    depth_to_rgb = np.eye(4)
    depth_to_rgb[:3, :3] = cv2.Rodrigues(np.array([0.0, 0.06, -0.04]))[0]
    depth_to_rgb[:3, 3] = [0.04, -0.02, 0.01]
    return {
        "image_size_px": [1280, 800],
        "camera_matrix": [[850, 0, 640], [0, 845, 400], [0, 0, 1]],
        "distortion": [-0.02, 0.001, 0, 0, 0],
        "depth_to_rgb": depth_to_rgb.tolist(),
    }


class RgbCalibrationTests(unittest.TestCase):
    def test_maps_the_full_bed_using_only_a_rotated_marker_and_metric_depth(self):
        angle = np.radians(20)
        rotation = np.array([[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]])
        marker = np.array([[0, .18], [.18, .18], [.18, 0], [0, 0]]) @ rotation.T - [.23, .02]
        marker_xyz = np.column_stack((marker, np.full(4, 0.4)))
        bed_xyz = np.array([[0, 0, 0.4], [.5, 0, 0.4], [.5, .5, 0.4], [0, .5, 0.4]])
        axes = np.eye(3)[:, :2]

        def pixels(xyz):
            x, y, _ = xyz.T
            return np.column_stack(((1000 * x + 70 * y + 420) / (1 + .1 * x + .3 * y),
                                    (110 * x - 950 * y + 650) / (1 + .1 * x + .3 * y)))

        geometry = fit_rgb_bed_projection(marker_xyz, pixels(marker_xyz), bed_xyz, axes, (1280, 800))
        np.testing.assert_allclose(geometry.project(bed_xyz), pixels(bed_xyz), atol=.01)
        plane = BedPlane(np.array([0.0, 0.0, 0.4]), np.array([0.0, 0.0, 1.0]), 0, 1)
        np.testing.assert_allclose(geometry.edge_point(pixels(marker_xyz)[3], plane, 0), marker_xyz[3], atol=1e-6)

    def test_rgb_edge_ray_intersects_the_independently_measured_bed(self):
        geometry = load_rgb_geometry(fixture())
        # Camera is above a marker that sits 12 mm above the bed and away from its origin.
        bed_to_rgb = cv2.Rodrigues(np.array([0.45, -0.08, 0.12]))[0] @ np.diag([1., -1., -1.])
        rgb_offset = np.array([-0.06, 0.11, 1.5])
        anchor = np.array([[-0.29, 0.26, 0.012], [-0.05, 0.26, 0.012],
                           [-0.05, 0.02, 0.012], [-0.29, 0.02, 0.012]])
        depth_rotation = geometry.depth_to_rgb[:3, :3]
        depth_offset = geometry.depth_to_rgb[:3, 3]
        anchor_depth = (anchor @ bed_to_rgb.T + rgb_offset - depth_offset) @ depth_rotation
        pixels = geometry.project(anchor_depth)
        normal = bed_to_rgb[:, 2] @ depth_rotation
        bed_center = (rgb_offset - depth_offset) @ depth_rotation
        plane = BedPlane(bed_center, normal, 0, 1)
        edge = geometry.edge_point(pixels[3], plane, 0.012)
        np.testing.assert_allclose(edge, anchor_depth[3] - normal * 0.012, atol=1e-6)

    def test_rejects_mirrored_calibration_and_projects_only_forward_points(self):
        geometry = load_rgb_geometry(fixture())
        mirrored = copy.deepcopy(fixture())
        mirrored["depth_to_rgb"] = np.diag([-1., 1., 1., 1.]).tolist()
        with self.assertRaisesRegex(ValueError, "proper rigid rotation"):
            load_rgb_geometry(mirrored)
        self.assertTrue(np.isnan(geometry.project([[0, 0, -1], [0, 0, np.nan]])).all())

