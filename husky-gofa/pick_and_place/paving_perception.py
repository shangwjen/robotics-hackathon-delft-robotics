"""Camera evidence for paving targets and exposed tops in pallet stacks."""

import math

import cv2
import numpy as np
import PyKDL

from wrist_camera_detector import gray_brick_quads, project_pixel


def projected_polygons(polygons, height, camera_from_layout, intrinsics, distortion, shape):
    points = [camera_from_layout * PyKDL.Vector(x, y, height)
              for polygon in polygons for x, y in polygon]
    camera_points = np.array([(point[0], point[1], point[2]) for point in points])
    pixels, _ = cv2.projectPoints(camera_points, np.zeros(3), np.zeros(3), intrinsics, distortion)
    rows, cols = shape[:2]
    for points, projected in zip(camera_points.reshape(-1, 4, 3), pixels.reshape(-1, 4, 2)):
        if (np.any(points[:, 2] <= 0.01) or not np.isfinite(projected).all()
                or np.any(projected < 0) or np.any(projected[:, 0] > cols - 1)
                or np.any(projected[:, 1] > rows - 1)):
            yield None
        else:
            yield np.rint(projected).astype(np.int32)


def region_color(hsv, polygon):
    if polygon is None or cv2.contourArea(polygon) < 80:
        return None
    x, y, w, h = cv2.boundingRect(polygon)
    mask = np.zeros((h, w), dtype=np.uint8)
    cv2.fillConvexPoly(mask, polygon - np.array((x, y), dtype=np.int32), 1)
    pixels = hsv[y:y+h, x:x+w][mask != 0]
    saturation, brightness = pixels[:, 1], pixels[:, 2]
    # Provisional appearance bands for matte dark bedding and light gray pavers.
    if np.mean((saturation <= 55) & (brightness >= 115) & (brightness <= 245)) >= .85:
        return "brick"
    if np.mean((saturation <= 55) & (brightness >= 30) & (brightness <= 85)) >= .90:
        return "bed"
    return None


def fit_top(quad, height, camera_to_layout, intrinsics, distortion, layout):
    corners = [project_pixel(float(x), float(y), intrinsics, distortion, camera_to_layout,
                             height=height) for x, y in quad]
    if any(point is None for point in corners):
        return None
    (x, y), (width, depth), angle = cv2.minAreaRect(np.asarray(corners, dtype=np.float32))
    angle = math.radians(angle + (90 if depth > width else 0)) % math.pi
    short, long = sorted((width, depth))
    if short <= 0:
        return None
    kind, error = min(
        ((kind, max(abs(long / size[0] - 1), abs(short / size[1] - 1)))
         for kind, size in layout.nominal.items()), key=lambda item: item[1],
    )
    area = cv2.contourArea(np.asarray(corners, dtype=np.float32))
    if error > .13 or area / (short * long) < .82:
        return None
    return {"brick_type": kind, "center_m": [float(x), float(y), height - layout.height/2],
            "size_xy_m": [float(long), float(short)], "yaw_rad": angle, "fit_error": error}


def observe(image, camera_to_layout, intrinsics, distortion, layout):
    matrix = np.asarray(intrinsics, dtype=np.float64).reshape(3, 3)
    inverse = camera_to_layout.Inverse()
    slots = list(layout.slots.values())
    footprints = [slot.footprint(.65) for slot in slots]
    edges = [slot.footprint() for slot in slots]
    top = projected_polygons(footprints, layout.height, inverse, matrix, distortion, image.shape)
    bed = projected_polygons(footprints, 0.0, inverse, matrix, distortion, image.shape)
    visible_top = projected_polygons(edges, layout.height, inverse, matrix, distortion, image.shape)
    visible_bed = projected_polygons(edges, 0.0, inverse, matrix, distortion, image.shape)
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    status = {}
    surveyed = set()
    for slot, top_roi, bed_roi, top_edge, bed_edge in zip(slots, top, bed, visible_top, visible_bed):
        if top_edge is None or bed_edge is None:
            continue
        surveyed.add(slot.id)
        upper, lower = region_color(hsv, top_roi), region_color(hsv, bed_roi)
        if upper == "brick":
            status[slot.id] = {"status": "occupied", "pose": None}
        elif upper == lower == "bed":
            status[slot.id] = {"status": "empty", "pose": None}

    pallet = []
    candidate_slots = []
    for quad in gray_brick_quads(image, min_value=115, max_value=245):
        paver = fit_top(quad, layout.height, camera_to_layout, intrinsics, distortion, layout)
        if paver is not None:
            x, y, _ = paver["center_m"]
            if 0 <= x <= layout.width and 0 <= y <= layout.depth:
                candidate_slots.extend(
                    (math.hypot(x-slot.center[0], y-slot.center[1]), slot, paver)
                    for slot in slots if slot.id in surveyed
                    and math.hypot(x-slot.center[0], y-slot.center[1]) < .045
                )
                continue
        hypotheses = []
        for level in range(layout.pallet_layers):
            height = layout.pallet_top + (level + 1) * layout.height
            candidate = fit_top(quad, height, camera_to_layout, intrinsics, distortion, layout)
            if candidate is not None and layout.pallet_contains(*candidate["center_m"][:2]):
                candidate["layer"] = level
                hypotheses.append(candidate)
        hypotheses.sort(key=lambda item: item["fit_error"])
        if hypotheses and (len(hypotheses) == 1
                           or hypotheses[1]["fit_error"] - hypotheses[0]["fit_error"] >= .025):
            pallet.append(hypotheses[0])

    assigned_slots, assigned_bricks = set(), set()
    for distance, slot, paver in sorted(candidate_slots, key=lambda match: match[0]):
        identity = tuple(paver["center_m"])
        if slot.id in assigned_slots or identity in assigned_bricks:
            continue
        assigned_slots.add(slot.id)
        assigned_bricks.add(identity)
        period = math.pi if slot.brick_type == "rectangle" else math.pi / 2
        yaw_error = abs((paver["yaw_rad"] - slot.yaw + period/2) % period - period/2)
        aligned = (paver["brick_type"] == slot.brick_type and distance <= .015
                   and yaw_error <= math.radians(12))
        status[slot.id] = {"status": "occupied" if aligned else "misaligned", "pose": paver}

    x, y = layout.pallet_center
    dx, dy = (size / 2 for size in layout.pallet_size)
    deck = [[(x-dx, y-dy), (x+dx, y-dy), (x+dx, y+dy), (x-dx, y+dy)]]
    deck_visible = next(projected_polygons(deck, layout.pallet_top, inverse, matrix,
                                           distortion, image.shape)) is not None
    top_visible = next(projected_polygons(deck, layout.pallet_top + layout.pallet_layers * layout.height,
                                          inverse, matrix, distortion, image.shape)) is not None
    patches = [[(cx-.02, cy-.02), (cx+.02, cy-.02), (cx+.02, cy+.02), (cx-.02, cy+.02)]
               for cx in (x-dx/2, x, x+dx/2) for cy in (y-dy/2, y, y+dy/2)]
    pallet_in_view = deck_visible or bool(pallet) or any(
        patch is not None for patch in projected_polygons(
            patches, layout.pallet_top, inverse, matrix, distortion, image.shape))
    return {"slots": status, "visible_slot_ids": sorted(surveyed), "pallet": pallet,
            "pallet_in_view": pallet_in_view, "pallet_bounds_in_view": deck_visible and top_visible}
