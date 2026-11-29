"""Projection and registration for independently mounted RGB and depth heads."""

from dataclasses import dataclass

import cv2
import numpy as np

from .reference import corners_on_plan


@dataclass(frozen=True)
class RgbGeometry:
    image_size_px: tuple[int, int]
    camera_matrix: np.ndarray
    distortion: np.ndarray
    depth_to_rgb: np.ndarray

    def project(self, camera_points):
        """Project depth-user XYZ (metres) to RGB pixels. Invalid/behind-camera points are NaN."""
        points = np.asarray(camera_points, dtype=np.float64)
        if points.ndim != 2 or points.shape[1] != 3:
            raise ValueError("RGB projection expects N×3 depth XYZ points")
        rotation, offset = self.depth_to_rgb[:3, :3], self.depth_to_rgb[:3, 3]
        rgb_points = points @ rotation.T + offset
        visible = np.isfinite(rgb_points).all(axis=1) & (rgb_points[:, 2] > 0.001)
        output = np.full((len(points), 2), np.nan)
        if visible.any():
            pixels, _ = cv2.projectPoints(rgb_points[visible], np.zeros(3), np.zeros(3),
                                         self.camera_matrix, self.distortion)
            output[visible] = pixels.reshape(-1, 2)
        return output

    def edge_point(self, pixel, plane, marker_height):
        """Intersect one unprojected RGB pixel with the measured bed, in depth-user XYZ."""
        pixel = np.asarray(pixel, dtype=np.float64).reshape(1, 1, 2)
        x, y = cv2.undistortPoints(pixel, self.camera_matrix, self.distortion).ravel()
        rotation, offset = self.depth_to_rgb[:3, :3], self.depth_to_rgb[:3, 3]
        origin = -offset @ rotation
        ray = np.array([x, y, 1.0]) @ rotation
        return plane.intersect(origin, ray, marker_height)


def map_plane(points, matrix):
    mapped = points @ matrix[:, :2].T + matrix[:, 2]
    return np.divide(mapped[:, :2], mapped[:, 2:], out=np.full((len(points), 2), np.nan),
                     where=np.abs(mapped[:, 2:]) > 1e-9)


def plane_homography(source, destination, region):
    source, destination = np.float32(source), np.float32(destination)
    if (not np.isfinite(source).all() or not np.isfinite(destination).all()
            or not cv2.isContourConvex(source) or not cv2.isContourConvex(destination)):
        raise ValueError("The marker corners need to form a clear quadrilateral.")
    matrix = cv2.getPerspectiveTransform(source, destination)
    if not np.isfinite(matrix).all() or np.linalg.matrix_rank(matrix) != 3:
        raise ValueError("Could not project the plan from the marker corners.")
    denominators = region @ matrix[2, :2] + matrix[2, 2]
    if np.any(np.abs(denominators) < 1e-9) or np.any(denominators * denominators[0] < 0):
        raise ValueError("The marker viewing angle makes the plan projection unstable.")
    return matrix


def rgb_marker_outline(anchor, marker_pixels, bed_size):
    """Map the plan drawing through the coplanar printed square in the RGB image."""
    if abs(anchor["height_m"]) > 0.002:
        raise ValueError("Place the RGB marker flat on the bedding to project the plan outline.")
    width, depth = bed_size
    bed = np.array([[0, 0], [width, 0], [width, depth], [0, depth]])
    return plane_homography(corners_on_plan(anchor, anchor["size_m"]), marker_pixels, bed)


@dataclass(frozen=True)
class RgbBedProjection:
    """A planar map from depth-user XYZ to RGB for the fixed bedding surface."""

    image_size_px: tuple[int, int]
    axes: np.ndarray
    to_rgb: np.ndarray
    from_rgb: np.ndarray

    def project(self, points):
        return map_plane(points @ self.axes, self.to_rgb)

    def edge_point(self, pixel, plane, marker_height):
        if abs(marker_height) > 0.002:
            raise ValueError("Automatic RGB alignment needs the marker level with the bedding.")
        xy = map_plane(np.asarray(pixel, dtype=float).reshape(1, 2), self.from_rgb)[0]
        if not np.isfinite(xy).all():
            raise ValueError("The RGB marker could not be mapped onto the bedding.")
        return plane.center + (xy - plane.center @ self.axes) @ self.axes.T


def fit_rgb_bed_projection(marker_xyz, rgb_corners, bed_xyz, axes, image_size):
    """Use four shared marker corners to map depth-measured bed coordinates into RGB."""
    marker_xy = marker_xyz @ axes
    sides = np.linalg.norm(marker_xy - np.roll(marker_xy, 1, axis=0), axis=1)
    if sides.min() < 0.02 or sides.max() > 1.35 * sides.min():
        raise ValueError("The depth samples do not form a square marker. Keep the print flat on the bedding.")
    matrix = plane_homography(marker_xy, rgb_corners, bed_xyz @ axes)
    return RgbBedProjection(image_size, axes, matrix, np.linalg.inv(matrix))


def load_rgb_geometry(config):
    """Validate a pinhole calibration at the actual RGB stream resolution.

    `depth_to_rgb` is a row-major JSON 4×4 matrix acting on column vectors from
    ifm depth-user XYZ metres to OpenCV RGB optical coordinates (right, down, forward).
    Rotation and translation must describe the actual two mounted heads.
    """
    if config is None:
        return None
    if not isinstance(config, dict):
        raise ValueError("rgb_calibration must be an object")
    try:
        size = tuple(config["image_size_px"])
        matrix = np.asarray(config["camera_matrix"], dtype=np.float64)
        transform = np.asarray(config["depth_to_rgb"], dtype=np.float64)
        distortion = np.asarray(config.get("distortion", [0, 0, 0, 0, 0]), dtype=np.float64).reshape(-1)
    except (KeyError, TypeError, ValueError) as error:
        raise ValueError(f"Invalid rgb_calibration: {error}") from error
    if len(size) != 2 or any(type(value) is not int or value < 1 for value in size):
        raise ValueError("rgb_calibration.image_size_px must be [width, height] in pixels")
    if (matrix.shape != (3, 3) or not np.isfinite(matrix).all() or min(matrix[0, 0], matrix[1, 1]) <= 0
            or not np.allclose(matrix[2], [0, 0, 1]) or not np.isclose(matrix[1, 0], 0)
            or not np.isclose(matrix[0, 1], 0)):
        raise ValueError("rgb_calibration.camera_matrix must be a zero-skew OpenCV intrinsic matrix")
    if len(distortion) not in (4, 5, 8, 12, 14) or not np.isfinite(distortion).all():
        raise ValueError("rgb_calibration.distortion must contain 4, 5, 8, 12, or 14 OpenCV pinhole coefficients")
    if transform.shape != (4, 4) or not np.isfinite(transform).all() or not np.allclose(transform[3], [0, 0, 0, 1]):
        raise ValueError("rgb_calibration.depth_to_rgb must be a homogeneous 4×4 matrix")
    rotation = transform[:3, :3]
    if not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-5) or not np.isclose(np.linalg.det(rotation), 1):
        raise ValueError("rgb_calibration.depth_to_rgb must contain a proper rigid rotation")
    return RgbGeometry(size, matrix, distortion, transform)
