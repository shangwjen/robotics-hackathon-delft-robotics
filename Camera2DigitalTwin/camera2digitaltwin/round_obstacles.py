"""Find round depth features in the calibrated bed frame."""

import cv2
import numpy as np

from .observe import MIN_BED_TOLERANCE_M


def circle_fit(points):
    """Require a nearly complete circular outline in metric XY coordinates."""
    hull = cv2.convexHull(np.ascontiguousarray(points, dtype=np.float32))
    if len(hull) < 7:
        return None
    center, radius = cv2.minEnclosingCircle(hull)
    if radius < 0.035:
        return None
    _, size, _ = cv2.minAreaRect(hull)
    short, long = sorted(size)
    area = cv2.contourArea(hull)
    # A square fills its bounding rectangle and about 64% of its enclosing circle.
    if short < 0.80 * long or not 0.74 * np.pi * radius**2 <= area <= 0.90 * short * long:
        return None
    offsets = hull.reshape(-1, 2) - center
    angles = np.sort(np.arctan2(offsets[:, 1], offsets[:, 0]))
    if np.diff(angles, append=angles[0] + 2 * np.pi).max() > np.pi / 2:
        return None
    return center, radius


def find_round_obstacles(xyz, valid, slots, size_m, tolerance):
    """Return circular features touching the layout and their measured depth pixels."""
    xy, z = xyz[..., :2], xyz[..., 2]
    width, depth = size_m
    near_bed = ((xy >= -0.025) & (xy <= [width + 0.025, depth + 0.025])).all(axis=-1)
    bounds = np.asarray([slot["bounds_m"] for slot in slots])
    threshold = max(MIN_BED_TOLERANCE_M + 0.005, tolerance)
    obstacle_pixels = np.zeros(valid.shape, dtype=bool)
    found = []
    for kind, beyond_bed in (("raised", z > threshold), ("opening", z < -threshold)):
        foreground = valid & beyond_bed
        if not (foreground & near_bed).any():
            continue
        _, labels = cv2.connectedComponents(foreground.astype(np.uint8), connectivity=8)
        counts = np.bincount(labels.ravel())
        for label in np.unique(labels[foreground & near_bed]):
            if counts[label] < 12:
                continue
            region = labels == label
            fit = circle_fit(xy[region])
            if fit is None:
                continue
            center, radius = fit
            nearest = np.clip(center, bounds[:, :2], bounds[:, 2:])
            overlaps = np.linalg.norm(nearest - center, axis=1) < radius
            affected = [slot["id"] for slot, hit in zip(slots, overlaps) if hit]
            if affected:
                obstacle_pixels |= region
                found.append({"kind": kind, "center_xy_m": list(center), "radius_m": radius,
                              "height_mm": round(float(1000 * np.median(z[region]))), "slot_ids": affected})
    found.sort(key=lambda obstacle: (obstacle["center_xy_m"][1], obstacle["center_xy_m"][0]))
    return found, obstacle_pixels
