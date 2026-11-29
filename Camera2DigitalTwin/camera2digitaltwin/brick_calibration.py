"""Register the plan to depth using the measured tops of selected pavers."""

from dataclasses import dataclass

import cv2
import numpy as np

from .bed import BedPlane, fit_surface
from .observe import measure_slot


@dataclass(frozen=True)
class BrickSeed:
    slot: dict
    pixel: tuple[int, int]
    points: np.ndarray
    pixels: np.ndarray
    normal: np.ndarray


def selected_seed(xyz, valid, slot, point):
    height, width = valid.shape
    col = min(int(point[0] * width), width - 1)
    row = min(int(point[1] * height), height - 1)
    y0, y1 = max(0, row - 2), min(height, row + 3)
    x0, x1 = max(0, col - 2), min(width, col + 3)
    ys, xs = np.nonzero(valid[y0:y1, x0:x1])
    if not len(ys):
        raise ValueError(f"{slot['id']} has no usable depth near the click. Pick a point on the brick top.")
    ys, xs = ys + y0, xs + x0
    nearest = np.argmin((ys - row) ** 2 + (xs - col) ** 2)
    row, col = int(ys[nearest]), int(xs[nearest])
    region = valid & (np.linalg.norm(xyz - xyz[row, col], axis=-1) < 0.042)
    ys, xs = np.nonzero(region)
    points, pixels = xyz[region], np.column_stack((xs, ys))
    try:
        center, normal = fit_surface(points, pixels, min_points=9, min_spread_m=0.007)
        inliers = np.abs((points - center) @ normal) <= 0.009
        _, normal = fit_surface(points[inliers], pixels[inliers], min_points=9, min_spread_m=0.007)
    except ValueError as error:
        raise ValueError(f"{slot['id']} needs a flat patch with more valid depth. Click near the center of its top.") from error
    return BrickSeed(slot, (row, col), points[inliers], pixels[inliers], normal)


def top_regions(xyz, valid, seeds, center, normal):
    on_top = valid & (np.abs((xyz - center) @ normal) <= 0.012)
    _, labels = cv2.connectedComponents(on_top.astype(np.uint8), connectivity=8)
    selected = [int(labels[seed.pixel]) for seed in seeds]
    for seed, label in zip(seeds, selected):
        if not label:
            raise ValueError(f"The depth at {seed.slot['id']} disagrees with the other brick tops. Check the selected points.")
    return [labels == label for label in selected]


def footprint(xyz, region, basis):
    points = xyz[region] @ basis
    center, sides, angle = cv2.minAreaRect(np.ascontiguousarray(points, dtype=np.float32))
    # The rectangle measures pixel centers. Restore one sample interval at its edges.
    along_rows = np.diff(xyz, axis=0)[region[1:] & region[:-1]]
    along_cols = np.diff(xyz, axis=1)[region[:, 1:] & region[:, :-1]]
    gaps = np.linalg.norm(np.concatenate((along_rows, along_cols)), axis=1)
    pitch = min(0.025, float(np.median(gaps))) if len(gaps) else 0.0
    dimensions = np.asarray(sides) + pitch
    theta = np.deg2rad(angle) + (np.pi / 2 if sides[1] > sides[0] else 0)
    return np.asarray(center), np.sort(dimensions), np.array([np.cos(theta), np.sin(theta)])


def align_centers(plane, basis, measured, planned):
    observed = measured - measured.mean(axis=0)
    target = planned - planned.mean(axis=0)
    u, _, vt = np.linalg.svd(observed.T @ target)
    proper = u @ np.diag([1, np.linalg.det(u @ vt)]) @ vt
    center = basis @ measured.mean(axis=0)
    return plane.plan_pose(center, planned.mean(axis=0), basis @ proper[:, 0])


def calibrate_from_tops(xyz, valid, references, x_hint, height_tolerance):
    """Fit the common top, check brick-sized components, then register the fixed-scale layout."""
    seeds = [selected_seed(xyz, valid, slot, point) for slot, point in references]
    if len({seed.pixel for seed in seeds}) != len(seeds):
        raise ValueError("Use a different physical brick for each selected slot.")
    height = seeds[0].slot["height_m"]
    if any(abs(seed.slot["height_m"] - height) > 0.001 for seed in seeds):
        raise ValueError("Select reference bricks of the same height.")
    patches = np.concatenate([seed.points for seed in seeds])
    pixels = np.concatenate([seed.pixels for seed in seeds])
    center, normal = fit_surface(patches, pixels, min_points=9, min_spread_m=0.007)
    seed_centers = np.asarray([seed.points.mean(axis=0) for seed in seeds])
    local_up = np.mean([seed.normal for seed in seeds], axis=0)
    if (np.ptp(seed_centers @ local_up) > 0.030 * np.linalg.norm(local_up)
            or np.max(np.abs((seed_centers - center) @ normal)) > 0.012
            or any(seed.normal @ normal < np.cos(np.deg2rad(12)) for seed in seeds)):
        raise ValueError("The selected brick tops do not share one level plane. Check the clicks and brick placement.")

    # Segment the full coplanar component so cropping cannot turn a table into a brick-sized patch.
    regions = top_regions(xyz, valid, seeds, center, normal)
    groups = [[j for j, other in enumerate(seeds) if region[other.pixel]] for region in regions]
    union = np.logical_or.reduce(regions)
    rows, cols = np.nonzero(union)
    top_points = xyz[union]
    try:
        center, normal = fit_surface(top_points, np.column_stack((cols, rows)), min_points=9, min_spread_m=0.007)
    except ValueError as error:
        raise ValueError("The selected tops have too little connected depth to fit the plane.") from error
    rms = float(np.sqrt(np.mean(((top_points - center) @ normal) ** 2)))
    if rms > 0.009:
        raise ValueError("The selected surfaces are too uneven to set the bedding plane.")
    plane = BedPlane(center - height * normal, normal, rms, 1.0)
    basis_hint = x_hint if len(seeds) == 1 else np.eye(3)[np.argmin(np.abs(normal))]
    basis = plane.plan_pose(plane.center, (0, 0), basis_hint)[0][:, :2]
    bounds = np.asarray([seed.slot["bounds_m"] for seed in seeds])
    planned = (bounds[:, :2] + bounds[:, 2:]) / 2
    nominal = bounds[:, 2:] - bounds[:, :2]
    measured, sizes, directions = [], [], []
    for index, (seed, region, group) in enumerate(zip(seeds, regions, groups)):
        if len(group) > 1:
            # Register a shared top by its selected centers, then verify its combined footprint.
            measured.append(xyz[seed.pixel] @ basis)
            sizes.append(None)
            continue
        face_center, sides, long_direction = footprint(xyz, region, basis)
        expected = np.sort(nominal[index])
        if np.any(np.abs(sides - expected) > np.maximum(0.018, expected * 0.22)):
            raise ValueError(f"{seed.slot['id']} measured {sides[1]*1000:.0f} × {sides[0]*1000:.0f} mm. "
                             "Pick the top of a matching brick with a visible outline.")
        measured.append(face_center)
        sizes.append(sides)
        directions.append(long_direction)

    measured = np.asarray(measured)
    if len(seeds) > 1:
        rotation, offset = align_centers(plane, basis, measured, planned)
    else:
        long_direction = directions[0]
        orthogonal = np.array([-long_direction[1], long_direction[0]])
        if abs(nominal[0, 0] - nominal[0, 1]) < 0.005:
            axis = max((long_direction, orthogonal), key=lambda direction: abs(direction[0]))
        else:
            axis = long_direction if nominal[0, 0] > nominal[0, 1] else orthogonal
        rotation, offset = plane.plan_pose(basis @ measured[0], planned[0], basis @ (axis if axis[0] >= 0 else -axis))

    error = np.linalg.norm(((measured @ basis.T) @ rotation + offset)[:, :2] - planned, axis=1)
    if error.max() > 0.023:
        raise ValueError("The selected brick centers do not match the plan spacing. Check the slot-to-brick pairs.")
    points = xyz[valid] @ rotation + offset
    for index, (seed, group) in enumerate(zip(seeds, groups)):
        if len(group) > 1 and index == group[0]:
            xy = (xyz[regions[index]] @ rotation + offset)[:, :2]
            contained = np.zeros(len(xy), dtype=bool)
            for part in bounds[group]:
                contained |= ((xy >= part[:2] - 0.017) & (xy <= part[2:] + 0.017)).all(axis=1)
            if contained.mean() < 0.88:
                raise ValueError("A common top extends outside the selected brick outlines. Select all touching bricks or use separate references.")
        if measure_slot(points, seed.slot, height_tolerance)["state"] != "placed":
            raise ValueError(f"{seed.slot['id']} has too little usable depth across its planned footprint. Check the click and camera view.")

    details = {"slot_ids": [seed.slot["id"] for seed in seeds], "height_mm": round(1000 * height, 1),
               "top_rms_mm": round(1000 * rms, 1), "max_center_error_mm": round(1000 * float(error.max()), 1),
               "bricks": [{"slot_id": seed.slot["id"], "samples": int(region.sum()),
                           "size_mm": None if size is None else [round(1000 * float(value), 1) for value in size[::-1]]}
                          for seed, region, size in zip(seeds, regions, sizes)]}
    return plane, rotation, offset, details
