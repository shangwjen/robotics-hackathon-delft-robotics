"""Register the plan to depth using the measured tops and sides of selected pavers."""

from dataclasses import dataclass

import cv2
import numpy as np

from .bed import BedPlane, fit_bed_plane, fit_surface
from .brick_faces import match_sides
from .observe import measure_slot


@dataclass(frozen=True)
class BrickSeed:
    slot: dict
    pixel: tuple[int, int]
    points: np.ndarray
    pixels: np.ndarray
    normal: np.ndarray


def reference_pixel(valid, slot, point):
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
    return int(ys[nearest]), int(xs[nearest])


def selected_seed(xyz, valid, slot, point):
    row, col = reference_pixel(valid, slot, point)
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


def inside_bounds(xy, bounds, margin=0.0):
    return ((xy >= bounds[:2] - margin) & (xy <= bounds[2:] + margin)).all(axis=-1)


def visible_bedding(xyz, valid, local, plan, plane, top_centers, height, tolerance):
    """Check the offset top plane against lower returns around the planned bed."""
    box = np.array([0, 0, *plan["size_m"]])
    mask = valid & inside_bounds(local[..., :2], box, margin=0.065) & (np.abs(local[..., 2]) <= min(tolerance, 0.016))
    rows, cols = np.nonzero(mask)
    points = xyz[mask]
    try:
        center, normal = fit_surface(points, np.column_stack((cols, rows)), min_points=16, min_spread_m=0.025)
    except ValueError:
        return None, 0
    rms = float(np.sqrt(np.mean(((points - center) @ normal) ** 2)))
    separation = (top_centers - center) @ normal
    if (normal @ plane.normal < np.cos(np.deg2rad(7)) or rms > 0.009
            or np.max(np.abs(separation - height)) > min(tolerance, 0.016)):
        return None, 0
    return BedPlane(center, normal, rms, 1.0), len(points)


def calibrate_from_tops(xyz, valid, references, x_hint, height_tolerance, *, plan):
    """Register selected footprints and check their surrounding geometry in the fixed-scale layout."""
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

    # Keep whole components for shape checks. Only selected footprints contribute to the top refit.
    regions = top_regions(xyz, valid, seeds, center, normal)
    groups = [[j for j, other in enumerate(seeds) if region[other.pixel]] for region in regions]
    plane = BedPlane(center - height * normal, normal, 0.0, 1.0)
    basis_hint = x_hint if len(seeds) == 1 else np.eye(3)[np.argmin(np.abs(normal))]
    basis = plane.plan_pose(plane.center, (0, 0), basis_hint)[0][:, :2]
    bounds = np.asarray([seed.slot["bounds_m"] for seed in seeds])
    planned = (bounds[:, :2] + bounds[:, 2:]) / 2
    nominal = bounds[:, 2:] - bounds[:, :2]
    measured, sizes, directions = [], [], []
    for index, (seed, region, group) in enumerate(zip(seeds, regions, groups)):
        expected = np.sort(nominal[index])
        if len(group) == 1:
            face_center, sides, long_direction = footprint(xyz, region, basis)
            if np.all(np.abs(sides - expected) <= np.maximum(0.018, expected * 0.22)):
                measured.append(face_center)
                sizes.append(sides)
                directions.append(long_direction)
                continue
        if len(seeds) == 1:
            raise ValueError(f"{seed.slot['id']} measured {sides[1]*1000:.0f} × {sides[0]*1000:.0f} mm. "
                             "Pick the top of a matching brick with a visible outline.")
        measured.append(xyz[seed.pixel] @ basis)
        sizes.append(None)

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

    local = xyz @ rotation + offset
    # Visible perpendicular sides can give better centers than hand-clicked positions on a merged top.
    used_sides = []
    refined_centers = measured.copy()
    for index, (box, size) in enumerate(zip(bounds, sizes)):
        if size is not None:
            continue
        match = match_sides(local, valid, box, height, search=0.023)
        if match is None or len({face.axis for face in match.faces}) != 2:
            continue
        side_mask = match.mask
        if not any(np.count_nonzero(side_mask & mask) >= 0.25 * min(side_mask.sum(), mask.sum()) for mask in used_sides):
            refined_centers[index] = ((np.r_[match.center, 0] - offset) @ rotation.T) @ basis
            used_sides.append(side_mask)
    if used_sides:
        proposed_rotation, proposed_offset = align_centers(plane, basis, refined_centers, planned)
        proposed_centers = ((refined_centers @ basis.T) @ proposed_rotation + proposed_offset)[:, :2]
        original_centers = ((measured @ basis.T) @ proposed_rotation + proposed_offset)[:, :2]
        if (np.linalg.norm(proposed_centers - planned, axis=1).max() <= 0.016
                and np.linalg.norm(original_centers - planned, axis=1).max() <= 0.023):
            rotation, offset, measured = proposed_rotation, proposed_offset, refined_centers
            local = xyz @ rotation + offset

    error = np.linalg.norm(((measured @ basis.T) @ rotation + offset)[:, :2] - planned, axis=1)
    if error.max() > 0.023:
        raise ValueError("The selected brick centers do not match the plan spacing. Check the slot-to-brick pairs.")
    plan_bounds = np.array([slot["bounds_m"] for slot in plan["slots"]])
    cropped = []
    for index, (region, group, box) in enumerate(zip(regions, groups, bounds)):
        if sizes[index] is None and index == group[0]:
            xy = local[region, :2]
            contained = np.logical_or.reduce([inside_bounds(xy, part, margin=0.017) for part in plan_bounds])
            if contained.mean() < 0.88:
                raise ValueError("The selected surface extends beyond the planned laying zone. Click the actual brick tops.")
        cropped.append(region & inside_bounds(local[..., :2], box))
    selected_top = np.logical_or.reduce(cropped)
    rows, cols = np.nonzero(selected_top)
    top_points = xyz[selected_top]
    try:
        center, normal = fit_surface(top_points, np.column_stack((cols, rows)), min_points=9, min_spread_m=0.007)
    except ValueError as error:
        raise ValueError("The selected footprints have too little connected top depth to fit the plane.") from error
    rms = float(np.sqrt(np.mean(((top_points - center) @ normal) ** 2)))
    if (rms > 0.009 or normal @ plane.normal < np.cos(np.deg2rad(7))
            or np.max(np.abs((seed_centers - center) @ normal)) > 0.012):
        raise ValueError("The depth in the selected footprints is too uneven to set the bedding plane.")
    plane = BedPlane(center - height * normal, normal, rms, 1.0)
    origin = -offset @ rotation.T
    rotation, offset = plane.plan_pose(origin, (0, 0), rotation[:, 0])
    local = xyz @ rotation + offset
    bed, bed_samples = visible_bedding(xyz, valid, local, plan, plane, seed_centers, height, height_tolerance)
    if bed is not None:
        plane = bed
        rotation, offset = plane.plan_pose(origin, (0, 0), rotation[:, 0])
    seed_normal = np.cross(basis[:, 0], basis[:, 1])
    centers_xyz = measured @ basis.T + np.outer(seed_centers @ seed_normal, seed_normal)
    error = np.linalg.norm((centers_xyz @ rotation + offset)[:, :2] - planned, axis=1)
    if error.max() > 0.023:
        raise ValueError("The fitted bedding shifts the reference centers away from their planned slots.")
    points = xyz[valid] @ rotation + offset
    for seed in seeds:
        if measure_slot(points, seed.slot, height_tolerance)["state"] != "placed":
            raise ValueError(f"{seed.slot['id']} has too little usable depth across its planned footprint. Check the click and camera view.")

    details = {"slot_ids": [seed.slot["id"] for seed in seeds], "height_mm": round(1000 * height, 1),
               "fit_method": "Brick tops and measured bedding" if bed is not None else "Brick tops",
               "top_rms_mm": round(1000 * rms, 1), "max_center_error_mm": round(1000 * float(error.max()), 1),
               "bedding_samples": bed_samples,
               "bricks": [{"slot_id": seed.slot["id"], "samples": int(region.sum()),
                           "size_mm": None if size is None else [round(1000 * float(value), 1) for value in size[::-1]]}
                          for seed, region, size in zip(seeds, cropped, sizes)]}
    if bed is not None:
        details["bed_rms_mm"] = round(1000 * bed.rms_m, 1)
    return plane, rotation, offset, details


def calibrate_from_bricks(xyz, valid, references, x_hint, height_tolerance, *, plan):
    """Prefer complete tops; fall back to side measurements anchored by nearby bedding."""
    try:
        return calibrate_from_tops(xyz, valid, references, x_hint, height_tolerance, plan=plan)
    except ValueError as top_error:
        try:
            return _calibrate_from_sides(xyz, valid, references, x_hint, height_tolerance)
        except ValueError as side_error:
            raise ValueError(f"{top_error} Side fit: {side_error}") from top_error


def _calibrate_from_sides(xyz, valid, references, x_hint, height_tolerance):
    slots = [slot for slot, _ in references]
    pixels = [reference_pixel(valid, slot, point) for slot, point in references]
    if len(set(pixels)) != len(pixels):
        raise ValueError("Use a different physical brick for each selected slot.")
    height = slots[0]["height_m"]
    if any(abs(slot["height_m"] - height) > 0.001 for slot in slots):
        raise ValueError("Select reference bricks of the same height.")
    clicks = np.asarray([xyz[pixel] for pixel in pixels])
    neighborhood = valid & np.logical_or.reduce([np.linalg.norm(xyz - point, axis=-1) < 0.32 for point in clicks])
    try:
        bed = fit_bed_plane(xyz, neighborhood, (0.0, 0.0, 1.0, 1.0), height)
    except ValueError as error:
        raise ValueError("Expose some bedding near the selected bricks to help fit their sides.") from error
    click_errors = bed.heights(clicks) - height
    if np.max(np.abs(click_errors)) > 0.025:
        raise ValueError("The clicked tops are not at the expected height above the nearby bedding.")
    bounds = np.array([slot["bounds_m"] for slot in slots])
    planned = (bounds[:, :2] + bounds[:, 2:]) / 2
    if len(slots) == 1:
        rotation, offset = bed.plan_pose(clicks[0], planned[0], x_hint)
    else:
        basis = bed.plan_pose(bed.center, (0, 0), np.eye(3)[np.argmin(np.abs(bed.normal))])[0][:, :2]
        rotation, offset = align_centers(bed, basis, clicks @ basis, planned)
    provisional = xyz @ rotation + offset
    near_height = valid & (np.abs(provisional[..., 2] - height) <= 0.014)
    _, labels = cv2.connectedComponents(near_height.astype(np.uint8), connectivity=8)
    matched, centers = [], []
    for slot, box, pixel in zip(slots, bounds, pixels):
        side = match_sides(provisional, valid, box, height, search=0.034, max_angle=21)
        if side is not None:
            matched.append(side)
            centers.append(side.center)
            continue
        label = labels[pixel]
        if not label:
            raise ValueError(f"{slot['id']} has too little usable side or top depth.")
        center, size, _ = footprint(provisional, labels == label, np.eye(3)[:, :2])
        nominal = np.sort(box[2:] - box[:2])
        if np.any(np.abs(size - nominal) > np.maximum(0.018, 0.22 * nominal)):
            raise ValueError(f"{slot['id']} has no sufficiently supported brick-sized face.")
        matched.append(None)
        centers.append(center)
    if not any(side is not None for side in matched):
        raise ValueError("No visible side face has enough depth to confirm a brick.")

    estimates = (np.column_stack((centers, np.zeros(len(centers)))) - offset) @ rotation.T
    if len(slots) == 1:
        angle = matched[0].yaw
        rotation, offset = bed.plan_pose(estimates[0], planned[0], rotation[:, :2] @ [np.cos(angle), np.sin(angle)])
    else:
        rotation, offset = align_centers(bed, basis, estimates @ basis, planned)
    error = np.linalg.norm((estimates @ rotation + offset)[:, :2] - planned, axis=1)
    if error.max() > 0.023:
        raise ValueError("The side-derived brick centers do not match the planned spacing.")
    registered = xyz @ rotation + offset
    points = registered[valid]
    for slot in slots:
        if (measure_slot(points, slot, height_tolerance)["state"] != "placed"
                and match_sides(registered, valid, slot["bounds_m"], height) is None):
            raise ValueError(f"Depth cannot verify the fitted position of {slot['id']}.")
    details = {
        "slot_ids": [slot["id"] for slot in slots], "height_mm": round(1000 * height, 1),
        "fit_method": "Bedding and brick sides", "bed_rms_mm": round(1000 * bed.rms_m, 1),
        "top_rms_mm": round(1000 * float(np.sqrt(np.mean(click_errors ** 2))), 1),
        "max_center_error_mm": round(1000 * float(error.max()), 1),
        "bricks": [{"slot_id": slot["id"], "side_faces": len(side.faces) if side else 0}
                   for slot, side in zip(slots, matched)],
    }
    return bed, rotation, offset, details
