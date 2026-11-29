"""Fit the bedding from metric XYZ and locate an edge point on that plane."""

from dataclasses import dataclass

import numpy as np


PLANE_TOLERANCE_M = 0.008


@dataclass(frozen=True)
class BedPlane:
    center: np.ndarray
    normal: np.ndarray
    rms_m: float
    inlier_fraction: float

    def heights(self, points):
        return (points - self.center) @ self.normal

    def intersect(self, origin, ray, height=0.0):
        slope = float(ray @ self.normal)
        if abs(slope) < 1e-5:
            raise ValueError("The marker's viewing ray is parallel to the bed plane.")
        distance = (height - self.heights(origin)) / slope
        if distance <= 0 or not np.isfinite(distance):
            raise ValueError("The marker's viewing ray does not reach the bed in front of the camera.")
        return origin + distance * ray - height * self.normal

    def plan_pose(self, anchor_point, anchor_xy, x_direction):
        x_axis = np.asarray(x_direction, dtype=float)
        x_axis = x_axis - (x_axis @ self.normal) * self.normal
        length = np.linalg.norm(x_axis)
        if length < 1e-3 * np.linalg.norm(x_direction):
            raise ValueError("bed_x_axis_xyz must point along the bed, away from its normal.")
        x_axis /= length
        rotation = np.column_stack((x_axis, np.cross(self.normal, x_axis), self.normal))
        on_bed = anchor_point - self.heights(anchor_point) * self.normal
        return rotation, np.array([*anchor_xy, 0.0]) - on_bed @ rotation


def fit_surface(points, pixels, *, min_points=24, min_spread_m=0.012):
    if len(points) < min_points:
        raise ValueError("Too few valid bedding points inside bed_roi.")
    center = points.mean(axis=0)
    centered = points - center
    spread, axes = np.linalg.eigh(centered.T @ centered / len(points))
    if spread[1] < min_spread_m ** 2:
        raise ValueError("Bedding points need to cover an area in both directions.")
    normal = axes[:, 0]
    # Image X runs right and image Y down, so their cross product points away
    # from the viewer. This works even when the XYZ user origin is translated.
    tangents, _, rank, _ = np.linalg.lstsq(pixels - pixels.mean(axis=0), centered, rcond=None)
    if rank < 2:
        raise ValueError("Bedding points need to span the depth image in both directions.")
    if np.cross(tangents[0], tangents[1]) @ normal > 0:
        normal = -normal
    return center, normal


def fit_bed_plane(xyz, valid, roi, brick_height):
    """Fit a dominant plane within the configured depth ROI, independently of marker images."""
    height, width = valid.shape
    x0, y0, x1, y1 = roi
    rows = slice(int(y0 * height), int(np.ceil(y1 * height)))
    cols = slice(int(x0 * width), int(np.ceil(x1 * width)))
    ys, xs = np.nonzero(valid[rows, cols])
    if len(xs) > 2400:
        picked = np.linspace(0, len(xs) - 1, 2400, dtype=int)
        ys, xs = ys[picked], xs[picked]
    points = xyz[rows, cols][ys, xs]
    if len(points) < 24:
        raise ValueError("Too few valid bedding points inside bed_roi.")
    pixels = np.column_stack((xs, ys))

    rng = np.random.default_rng(17)
    triples = points[rng.integers(len(points), size=(128, 3))]
    normals = np.cross(triples[:, 1] - triples[:, 0], triples[:, 2] - triples[:, 0])
    lengths = np.linalg.norm(normals, axis=1)
    distinct = lengths > 1e-5
    if not distinct.any():
        raise ValueError("Bedding points need to cover an area in both directions.")
    normals = normals[distinct] / lengths[distinct, None]
    distances = points @ normals.T - np.einsum("ij,ij->i", triples[distinct, 0], normals)
    supported = np.abs(distances) < PLANE_TOLERANCE_M
    best = supported[:, supported.sum(axis=0).argmax()]
    if best.sum() < max(24, 0.25 * len(points)):
        raise ValueError("No well-supported bedding plane inside bed_roi.")
    center, normal = fit_surface(points[best], pixels[best])
    heights = (points - center) @ normal

    # If the dominant surface is the top of the bricks, look for real bedding returns below it.
    lower = np.abs(heights + brick_height) < 2 * PLANE_TOLERANCE_M
    if lower.sum() >= max(24, 0.05 * len(points)):
        try:
            lower_center, lower_normal = fit_surface(points[lower], pixels[lower])
        except ValueError:
            pass
        else:
            if lower_normal @ normal >= 0.99:
                center, normal = lower_center, lower_normal

    inliers = np.abs((points - center) @ normal) < PLANE_TOLERANCE_M
    center, normal = fit_surface(points[inliers], pixels[inliers])
    rms = float(np.sqrt(np.mean(((points[inliers] - center) @ normal) ** 2)))
    return BedPlane(center, normal, rms, float(inliers.mean()))


def depth_edge_point(xyz, valid, plane, pixel, marker_height):
    """Interpolate depth around a single corner using samples near the fitted surface."""
    u, v = pixel
    height, width = valid.shape
    if not (0 <= u < width and 0 <= v < height):
        raise ValueError("The marker's lower-left corner is outside the depth image.")
    x0, y0 = max(0, int(u) - 8), max(0, int(v) - 8)
    x1, y1 = min(width, int(u) + 9), min(height, int(v) + 9)
    neighborhood = xyz[y0:y1, x0:x1]
    near = valid[y0:y1, x0:x1] & (np.abs(plane.heights(neighborhood) - marker_height) < 0.015)
    yy, xx = np.where(near)
    if len(xx) < 12:
        raise ValueError("Insufficient bedding depth near the marker's lower-left corner.")
    design = np.column_stack((xx + x0 - u, yy + y0 - v, np.ones(len(xx))))
    coefficients, _, rank, _ = np.linalg.lstsq(design, neighborhood[near], rcond=None)
    if rank != 3:
        raise ValueError("Insufficient bedding depth around the marker's lower-left corner.")
    point = coefficients[2]
    return point - plane.heights(point) * plane.normal
