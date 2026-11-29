"""Verify visible side faces of a brick-sized box in bed coordinates."""

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class SideFace:
    axis: int
    normal: np.ndarray
    center_distance: float
    along_center: float
    coverage: float
    upper_height: float
    mask: np.ndarray

    @property
    def tangent(self):
        return np.array([-self.normal[1], self.normal[0]])


def _side_face(xyz, valid, box, height, axis, end, search, max_angle):
    along = 1 - axis
    lower, upper = box[along], box[along + 2]
    mid = (lower + upper) / 2
    edge = box[axis + end * 2]
    x, y, z = xyz[..., axis], xyz[..., along], xyz[..., 2]
    region = (valid & (np.abs(x - edge) <= search) & (y >= lower - search) & (y <= upper + search)
              & (z > 0.012) & (z < height - 0.007))
    if region.sum() < 8:
        return None
    design = np.column_stack((np.ones(region.sum()), y[region] - mid, z[region] - height / 2))
    coef, _, rank, _ = np.linalg.lstsq(design, x[region], rcond=None)
    inliers = np.abs(x[region] - design @ coef) <= 0.007
    if rank < 3 or inliers.sum() < max(8, 0.65 * len(inliers)):
        return None
    coef, _, rank, _ = np.linalg.lstsq(design[inliers], x[region][inliers], rcond=None)
    center, slope, lean = coef
    if (rank < 3 or abs(slope) > np.tan(np.deg2rad(max_angle)) or abs(lean) > 0.22
            or abs(center - edge) > search):
        return None
    residual = np.abs(x - center - slope * (y - mid) - lean * (z - height / 2))
    mask = region & (residual <= 0.008)
    if mask.sum() < 8:
        return None
    if np.ptp(z[mask]) < 0.026:
        return None
    normal = np.zeros(2)
    normal[axis], normal[along] = 1.0, -slope
    normal /= np.linalg.norm(normal)
    tangent = np.array([-normal[1], normal[0]])
    along_min, along_max = np.percentile(xyz[mask, :2] @ tangent, [2, 98])
    coverage = min(1.0, (along_max - along_min + 0.008) / (upper - lower))
    if coverage < 0.6:
        return None
    # A wall or a taller object can pass through an edge of the proposed box.
    # Check the continuation of the fitted plane instead of scoring its cropped patch alone.
    nearby = (valid & (residual <= 0.008) & (y > lower - 0.08) & (y < upper + 0.08)
              & (z > 0.012) & (z < height + 0.08))
    extension = nearby & ((y < lower - search) | (y > upper + search) | (z > height + 0.016))
    if extension.sum() > max(3, 0.15 * mask.sum()):
        return None
    on_side = np.empty(2)
    on_side[axis], on_side[along] = center, mid
    half_width = (box[axis + 2] - box[axis]) / 2
    return SideFace(axis, normal, float(on_side @ normal + (1 - 2 * end) * half_width),
                    float((along_min + along_max) / 2), coverage, float(z[mask].max()), mask)


@dataclass(frozen=True)
class SideMatch:
    center: np.ndarray
    yaw: float
    faces: list[SideFace]

    @property
    def mask(self):
        return np.logical_or.reduce([face.mask for face in self.faces])


def match_sides(xyz, valid, bounds, height, *, search=0.018, max_angle=12):
    """Recover a center using two side planes, or one nearly complete side and top returns."""
    box = np.asarray(bounds)
    xy, z = xyz[..., :2], xyz[..., 2]
    along_box = ((xy >= box[:2] - search) & (xy <= box[2:] + search)).all(axis=-1)
    if np.count_nonzero(valid & along_box & (z > 0.012) & (z < height - 0.007)) < 8:
        return None
    faces = [_side_face(xyz, valid, box, height, axis, end, search, max_angle)
             for axis in range(2) for end in range(2)]
    faces = [face for face in faces if face is not None]
    if not faces:
        return None
    top = valid & along_box & (np.abs(z - height) <= 0.012)
    if len({face.axis for face in faces}) == 2:
        if (not top.any() and any(face.upper_height < height - 0.021 for face in faces)):
            return None
        normals = np.asarray([face.normal for face in faces])
        distances = np.asarray([face.center_distance for face in faces])
        center, _, _, _ = np.linalg.lstsq(normals, distances, rcond=None)
        if np.max(np.abs(normals @ center - distances)) > 0.009:
            return None
    else:
        face = max(faces, key=lambda item: item.coverage)
        if face.coverage < 0.80:
            return None
        center = face.normal * face.center_distance + face.tangent * face.along_center
        # A side along a joint is visible to both slot searches. Require actual top
        # returns inside this box, beyond either side's boundary tolerance.
        axes = np.column_stack((face.normal, face.tangent))
        half = (box[2:] - box[:2])[[face.axis, 1 - face.axis]] / 2
        interior = np.abs((xy[top] - center) @ axes) < half - 0.010
        if np.count_nonzero(interior.all(axis=1)) < 3:
            return None
        faces = [face]
    angles = [np.arctan2(face.normal[1], face.normal[0]) - face.axis * np.pi / 2 for face in faces]
    if np.ptp(angles) > np.deg2rad(12) or np.max(np.abs(center - (box[:2] + box[2:]) / 2)) > search:
        return None
    return SideMatch(center, float(np.mean(angles)), faces)
