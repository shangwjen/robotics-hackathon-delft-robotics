"""Measure bricks once, then associate their geometry with the planned slots."""

from dataclasses import dataclass

import cv2
import numpy as np

from .brick_calibration import footprint
from .brick_faces import match_sides
from .observe import measure_slot
from .plan import brick_type, placement_target


NOMINAL_SIDES_M = {"square": np.array([0.10, 0.10]), "long": np.array([0.10, 0.20])}
CENTER_TOLERANCE_M = 0.016
OBSTRUCTION_SUPPORT = 0.10
FOOTPRINT_GRID = np.array([(x, y) for x in (-0.4, -0.2, 0, 0.2, 0.4) for y in (-0.4, -0.2, 0, 0.2, 0.4)])


@dataclass(frozen=True)
class MeasuredBrick:
    center: np.ndarray
    size: np.ndarray
    yaw: float
    height: float
    kind: str
    mask: np.ndarray
    label: int | None = None
    side_faces: int = 0

    @property
    def axes(self):
        c, s = np.cos(self.yaw), np.sin(self.yaw)
        return np.array([[c, -s], [s, c]])

    def contains(self, points, margin=0.0):
        return (np.abs((points - self.center) @ self.axes) <= self.size / 2 + margin).all(axis=-1)

    def intersects(self, box):
        # Check the two bed axes and the two brick axes for positive-area overlap.
        half = self.size / 2
        box_half = (box[2:] - box[:2]) / 2
        delta = self.center - box[:2] - box_half
        axes = self.axes
        extents = np.abs(axes)
        return ((np.abs(delta) + 1e-9 < box_half + extents @ half).all()
                and (np.abs(delta @ axes) + 1e-9 < half + box_half @ extents).all())

    def summary(self, ident):
        return {"id": ident, "center_xy_m": self.center.tolist(), "size_xy_m": self.size.tolist(),
                "yaw_deg": round(float(np.rad2deg(self.yaw) % 180), 1), "height_m": self.height,
                "brick_type": self.kind, "evidence": "sides" if self.side_faces else "top"}


def in_bounds(xy, bounds, margin=0.0):
    return ((xy >= bounds[:2] - margin) & (xy < bounds[2:] + margin)).all(axis=-1)


def horizontal_top_points(xyz, near_top):
    """Reject the upper strips of vertical faces from top-footprint fits."""
    row_dz = np.abs(np.diff(xyz[..., 2], axis=0))
    col_dz = np.abs(np.diff(xyz[..., 2], axis=1))
    rows = near_top[1:] & near_top[:-1] & (row_dz <= 0.007)
    cols = near_top[:, 1:] & near_top[:, :-1] & (col_dz <= 0.007)
    vertical = np.pad(rows, ((0, 1), (0, 0))) | np.pad(rows, ((1, 0), (0, 0)))
    horizontal = np.pad(cols, ((0, 0), (0, 1))) | np.pad(cols, ((0, 0), (1, 0)))
    return vertical & horizontal


def fitted_brick(xyz, mask, height, label=None):
    center, sides, direction = footprint(xyz, mask, np.eye(3)[:, :2])
    kind = measured_kind(sides)
    if kind is None:
        return None
    return MeasuredBrick(center, sides[::-1], float(np.arctan2(direction[1], direction[0])),
                         height, kind, mask, label=label)


def measured_kind(sides):
    return next((kind for kind, nominal in NOMINAL_SIDES_M.items()
                 if np.all(np.abs(sides - nominal) <= np.maximum(0.018, nominal * 0.22))), None)


def aligned(brick, slot, center):
    if brick.kind != brick_type(slot) or np.linalg.norm(brick.center - center) > CENTER_TOLERANCE_M:
        return False
    period = 90 if brick.kind == "square" else 180
    angle = np.rad2deg(brick.yaw) - placement_target(slot)["yaw_deg"]
    return abs((angle + period / 2) % period - period / 2) <= 12


def obstructs(brick, box):
    # Sample the estimated oriented footprint so narrow edge spill can be ignored
    # without treating a rectangle turned across two slots as clear bedding.
    samples = (FOOTPRINT_GRID * brick.size) @ brick.axes.T + brick.center
    share = in_bounds(samples, box).mean()
    return share * brick.size.prod() >= 0.18 * min(brick.size.prod(), (box[2:] - box[:2]).prod())


def free_side_bricks(xyz, valid, height, available):
    """Verify compact, previously unmatched objects from their two visible faces."""
    _, labels = cv2.connectedComponents(available.astype(np.uint8), connectivity=8)
    z = xyz[..., 2]
    row_steps = np.diff(xyz[..., :2], axis=0)
    col_steps = np.diff(xyz[..., :2], axis=1)
    for label in np.flatnonzero(np.bincount(labels.ravel()) >= 16):
        if label == 0:
            continue
        region = labels == label
        sides = region & (z < height - 0.011)
        steps = np.concatenate((row_steps[sides[1:] & sides[:-1]], col_steps[sides[:, 1:] & sides[:, :-1]]))
        lengths = np.linalg.norm(steps, axis=1)
        steps = steps[(lengths > 0.002) & (lengths < 0.045)]
        if len(steps) < 8:
            continue
        # The two side directions should agree after folding angles modulo 90°.
        directions = np.arctan2(steps[:, 1], steps[:, 0])
        heading = np.exp(4j * directions).mean()
        if abs(heading) < 0.80:
            continue
        yaw = float(np.angle(heading) / 4)
        c, s = np.cos(yaw), np.sin(yaw)
        axes = np.array([[c, -s], [s, c]])
        projection = xyz[region, :2] @ axes
        lo, hi = np.percentile(projection, [1, 99], axis=0)
        size = hi - lo
        kind = measured_kind(np.sort(size) + 0.008)
        if kind is None:
            continue
        nominal = NOMINAL_SIDES_M[kind][::-1] if size[0] >= size[1] else NOMINAL_SIDES_M[kind]
        center = (lo + hi) / 2
        box = np.r_[center - nominal / 2, center + nominal / 2]
        local = np.dstack((xyz[..., :2] @ axes, z))
        side = match_sides(local, valid, box, height)
        if side is not None and len({face.axis for face in side.faces}) == 2:
            yield MeasuredBrick(side.center @ axes.T, nominal if size[0] >= size[1] else nominal[::-1],
                                yaw + side.yaw + (np.pi / 2 if size[0] < size[1] else 0),
                                height, kind, side.mask, side_faces=len(side.faces))


def observe_layout(xyz, valid, slots, tolerance, *, size_m, rgb_outlines=()):
    xy, z = xyz[..., :2], xyz[..., 2]
    bed = np.array([0.0, 0.0, *size_m])
    inside = in_bounds(xy, bed)
    height = float(np.median([slot["height_m"] for slot in slots]))
    raised = valid & (z > tolerance)
    top = raised & (np.abs(z - height) <= tolerance)
    top_surface = horizontal_top_points(xyz, top)
    _, labels = cv2.connectedComponents(top_surface.astype(np.uint8), connectivity=8)
    bounds = np.asarray([slot["bounds_m"] for slot in slots])
    centers = (bounds[:, :2] + bounds[:, 2:]) / 2
    interiors = [inside & in_bounds(xy, box, margin=-0.007) for box in bounds]
    points = xyz[valid & inside]
    observations = [measure_slot(points, slot, tolerance) for slot in slots]
    overlaps = [dict(zip(*np.unique(labels[area & top_surface], return_counts=True))) for area in interiors]
    off_top = raised & ~top
    stray = [np.count_nonzero(area & off_top) >= 3 for area in interiors]

    # A recognizable single brick owns its top, even when the samples touch
    # multiple footprints. Split a larger shared surface only with strong slot support.
    bricks, shared, shared_rgb, known_top_labels = [], {}, set(), set()
    counts = np.bincount(labels.ravel())
    nearby = top_surface & in_bounds(xy, bed, margin=0.025)
    for label in np.unique(labels[nearby]):
        if counts[label] < 8:
            continue
        mask = labels == label
        brick = fitted_brick(xyz, mask, height, label)
        supported = [i for i, overlap in enumerate(overlaps) if observations[i]["state"] == "placed"
                     and not stray[i] and overlap.get(label, 0) >= 0.8 * max(1, sum(overlap.values()))]
        rgb_split = (len(supported) >= 2 and all(slots[i]["id"] in rgb_outlines for i in supported)
                     and (brick is None or not any(aligned(brick, slots[i], centers[i]) for i in supported)))
        if len(supported) >= 2 and (brick is None or rgb_split):
            top_xy = xy[mask]
            contained = np.logical_or.reduce([in_bounds(top_xy, bounds[i], margin=0.012) for i in supported])
            if contained.mean() >= 0.93:
                shared.update({i: label for i in supported})
                if rgb_split:
                    shared_rgb.update(supported)
                known_top_labels.add(label)
                continue
        if brick is not None:
            bricks.append(brick)
            known_top_labels.add(label)

    assigned = {}
    unassigned, outside = [], []
    for brick in bricks:
        if not brick.intersects(bed):
            outside.append(brick)
            continue
        choices = [i for i, slot in enumerate(slots) if i not in assigned and i not in shared and not stray[i]
                   and observations[i]["state"] == "placed" and aligned(brick, slot, centers[i])
                   and overlaps[i].get(brick.label, 0) >= 0.7 * max(1, sum(overlaps[i].values()))]
        if choices:
            assigned[min(choices, key=lambda i: np.linalg.norm(brick.center - centers[i]))] = brick
        else:
            unassigned.append(brick)

    # Test side hypotheses together so overlapping side samples cannot count twice.
    side_hits = []
    bed_top = xy[inside & top_surface]
    for i, slot in enumerate(slots):
        if i in assigned or i in shared:
            continue
        side = match_sides(xyz, valid, bounds[i], slot["height_m"], search=0.027, max_angle=18)
        if side is None:
            continue
        target = placement_target(slot)
        brick = MeasuredBrick(side.center, np.asarray(target["size_xy_m"]),
                              side.yaw + np.deg2rad(target["yaw_deg"]), slot["height_m"],
                              brick_type(slot), side.mask, side_faces=len(side.faces))
        # The slot search extends past the perimeter. Require in-bed evidence before using its fit.
        if brick.intersects(bed) and ((brick.mask & inside).any() or brick.contains(bed_top).any()):
            side_hits.append((i, brick))
    side_hits.sort(key=lambda item: (-item[1].side_faces, np.linalg.norm(item[1].center - centers[item[0]])))
    side_used = []
    for i, side in side_hits:
        side_points = xy[side.mask]
        owners = [brick for brick in bricks if brick.contains(side_points, margin=0.012).mean() >= 0.35]
        if any(not any(owner is brick for brick in unassigned) or owner.kind != side.kind
               or np.linalg.norm(owner.center - side.center) > 0.019 for owner in owners):
            continue
        if any(in_bounds(side_points, bounds[j], margin=0.012).mean() >= 0.35 for j in shared):
            continue
        if any(np.count_nonzero(previous.mask & side.mask) >= 0.25 * min(previous.mask.sum(), side.mask.sum())
               or np.linalg.norm(previous.center - side.center) < 0.026 for previous in side_used):
            continue
        if np.count_nonzero(interiors[i] & off_top & ~side.mask) >= 3:
            continue
        side_used.append(side)
        # A partial top and its matching sides describe one measured object.
        unassigned = [brick for brick in unassigned if not any(brick is owner for owner in owners)]
        if aligned(side, slots[i], centers[i]):
            assigned[i] = side
        else:
            unassigned.append(side)

    available = valid & (z > 0.012) & (z <= height + tolerance)
    used = [*assigned.values(), *unassigned, *outside]
    for brick in used:
        available[available] &= ~brick.contains(xy[available], margin=0.012)
    for i in shared:
        available &= ~in_bounds(xy, bounds[i], margin=0.012)
    for brick in free_side_bricks(xyz, valid, height, available):
        if brick.intersects(bed) and not any(
                np.linalg.norm(brick.center - other.center) < 0.035 or
                np.count_nonzero(brick.mask & other.mask) >= 0.25 * min(brick.mask.sum(), other.mask.sum())
                for other in used):
            unassigned.append(brick)
            used.append(brick)

    for i, result in enumerate(observations):
        found = assigned.get(i)
        if found is not None:
            result.update(state="placed", evidence="sides" if found.side_faces else "top",
                          center_xy_m=found.center.tolist())
            if found.side_faces:
                result["side_faces"] = found.side_faces
        elif i in shared:
            result.update(state="placed", evidence="shared_rgb" if i in shared_rgb else "shared_top")
        elif any(obstructs(brick, bounds[i]) for brick in unassigned):
            result.update(state="misplaced", reason="A measured brick overlaps this slot and fails the planned fit.")
        elif any(obstructs(brick, bounds[i]) for brick in assigned.values()):
            result.update(state="blocked", reason="A measured brick from another slot overlaps this footprint.")
        elif result["off_height_support"] >= OBSTRUCTION_SUPPORT:
            result.update(state="blocked", reason="Depth shows raised material between or above the expected surfaces.")
        elif result["state"] == "placed":
            result.update(state="review", reason="Depth shows a surface at brick height with an unresolved footprint.")
        elif (result["top_support"] >= OBSTRUCTION_SUPPORT
              and any(label not in known_top_labels and count >= 3 for label, count in overlaps[i].items())):
            localized = any(label not in known_top_labels and count >= max(3, 0.5 * counts[label])
                            for label, count in overlaps[i].items())
            if localized:
                result.update(state="blocked", reason="Depth shows a localized raised object with an unrecognized footprint.")
            else:
                result.update(state="review", reason="Part of the footprint has brick-height depth with an unresolved outline.")
    unassigned.sort(key=lambda brick: (brick.center[1], brick.center[0]))
    return observations, [brick.summary(f"loose-{i}") for i, brick in enumerate(unassigned, start=1)]
