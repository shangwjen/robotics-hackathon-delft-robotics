"""Project known-height brick tops into the fixed paving layout frame."""

import json
import math
from pathlib import Path

import cv2
import numpy as np


def transform(points, matrix):
    return cv2.perspectiveTransform(np.asarray(points, dtype=np.float64)[None], matrix)[0]


class Calibration:
    def __init__(self, path):
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        self.frame_id = data["frame_id"]
        self.image_size = tuple(data["image_size_px"])
        self.top_z = float(data["brick_top_z_m"])
        pixels = np.asarray(data["image_points_px"], dtype=np.float32)
        ground = np.asarray(data["top_plane_points_xy_m"], dtype=np.float32)
        if (len(self.image_size) != 2 or any(type(size) is not int or size < 2 for size in self.image_size)
                or not math.isfinite(self.top_z) or self.top_z <= 0
                or any(points.shape != (4, 2) or not np.isfinite(points).all()
                       or not cv2.isContourConvex(points) or abs(cv2.contourArea(points)) < 1e-8
                       for points in (pixels, ground))
                or np.any(pixels < 0) or np.any(pixels >= self.image_size)):
            raise ValueError("calibration requires four corresponding convex corners inside the image")
        self.image_region = pixels
        self.layout_region = ground
        self.to_layout = cv2.getPerspectiveTransform(pixels, ground)
        self.to_image = np.linalg.inv(self.to_layout)

    def validate_image(self, image):
        if tuple(image.shape[1::-1]) != self.image_size:
            raise ValueError(f"calibration expects image size {self.image_size}, got {image.shape[1::-1]}")

    def covers(self, quad):
        return all(cv2.pointPolygonTest(self.image_region, tuple(map(float, point)), True) >= -0.5
                   for point in quad)

    def target_pixels(self, footprint):
        if all(cv2.pointPolygonTest(self.layout_region, point, True) >= -1e-6 for point in footprint):
            return transform(footprint, self.to_image)
        return None


def fit_pose(quad, calibration, layout, size_tolerance):
    if not calibration.covers(quad):
        return None
    footprint = transform(quad, calibration.to_layout).astype(np.float32)
    (x, y), (width, depth), angle = cv2.minAreaRect(footprint)
    short, long = sorted((width, depth))
    if short <= 0 or cv2.contourArea(footprint) < 0.82 * short * long:
        return None

    def dimension_error(item):
        _, (length, breadth, _) = item
        return max(abs(long / length - 1), abs(short / breadth - 1))

    kind, size = min(layout.nominal.items(), key=dimension_error)
    error = dimension_error((kind, size))
    if error > size_tolerance:
        return None
    period = math.pi / 2 if kind == "square" else math.pi
    yaw = math.radians(angle + (90 if depth > width else 0)) % period
    return {"brick_type": kind, "center_xy_m": [x, y], "size_xy_m": [long, short],
            "yaw_deg": math.degrees(yaw), "dimension_error": error}
