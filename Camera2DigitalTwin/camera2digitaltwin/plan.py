"""Crop the original herringbone layout on its 10 cm grid."""

import json
import math
from pathlib import Path
import sys


APP_ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = APP_ROOT.parent


def load_config(path):
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    dimensions = (data["crop_origin_cell"], data["crop_cells"])
    if any(len(pair) != 2 or any(type(v) is not int for v in pair) for pair in dimensions):
        raise ValueError("crop origin and crop size must be integer cell pairs")
    markers = data["markers"]
    if not 1 <= len(markers) <= 2 or any(not key.isdecimal() or not 0 <= int(key) < 50
                                        or str(int(key)) != key for key in markers):
        raise ValueError("configure one DICT_4X4_50 edge marker ID")
    # Accept the old two-marker config while retaining only its anchor.
    if all("role" not in marker for marker in markers.values()):
        key = min(markers, key=int)
    else:
        if sorted(marker.get("role", "") for marker in markers.values()) not in (["anchor"], ["anchor", "scale"]):
            raise ValueError("configure exactly one edge anchor")
        key = next(key for key, marker in markers.items() if marker["role"] == "anchor")
    marker = markers[key]
    marker["role"] = "anchor"
    marker.setdefault("size_m", data.get("marker_size_m"))
    marker.setdefault("family", "aruco")
    marker.setdefault("height_m", 0.0)
    if marker["family"] not in ("aruco", "qr"):
        raise ValueError("marker family must be aruco or qr")
    payload = marker.get("payload", f"C2DT:{key}")
    if not isinstance(payload, str) or not 1 <= len(payload) <= 64:
        raise ValueError("QR payload must be 1 to 64 characters long")
    if not isinstance(marker["size_m"], (float, int)) or not 0.03 <= marker["size_m"] <= 0.25:
        raise ValueError("marker print size must be between 30 and 250 mm")
    xy = marker["bottom_left_xy_m"]
    if len(xy) != 2 or not all(math.isfinite(v) for v in (*xy, marker["height_m"])):
        raise ValueError("anchor position must have finite x, y and height values")
    data["markers"] = {key: marker}
    roi = data.setdefault("bed_roi", [0.0, 0.0, 1.0, 1.0])
    if (len(roi) != 4 or not 0 <= roi[0] < roi[2] <= 1 or not 0 <= roi[1] < roi[3] <= 1):
        raise ValueError("bed_roi must be [left, top, right, bottom] in normalized depth-image coordinates")
    axis = data.setdefault("bed_x_axis_xyz", [0.0, -1.0, 0.0])
    if len(axis) != 3 or not all(math.isfinite(v) for v in axis) or not math.hypot(*axis):
        raise ValueError("bed_x_axis_xyz must be a finite nonzero XYZ direction")
    if not 0.003 <= data["height_tolerance_m"] < 0.04:
        raise ValueError("height tolerance must be 3 mm to less than 40 mm")
    return data


def load_plan(settings):
    sys.path.insert(0, str(REPO_ROOT / "husky-gofa" / "pick_and_place"))
    from layout import Layout

    return crop_plan(Layout(), settings["crop_origin_cell"], settings["crop_cells"])


def placement_order(slots):
    # Group by the clipped footprint's lower edge, then place from left to right.
    return sorted(slots, key=lambda slot: (round(slot["bounds_m"][1], 9),
                                           round(slot["bounds_m"][0], 9), slot["id"]))


def placement_target(slot):
    x0, y0, x1, y1 = slot["bounds_m"]
    return {"bottom_center_m": [(x0 + x1) / 2, (y0 + y1) / 2, 0.0],
            "yaw_deg": slot.get("yaw_deg", 90 if y1 - y0 > x1 - x0 else 0),
            "pitch_deg": slot.get("pitch_deg", 0.0), "roll_deg": slot.get("roll_deg", 0.0),
            "size_xy_m": sorted((x1 - x0, y1 - y0), reverse=True)}


def brick_type(slot):
    if "kind" in slot:
        return "square" if slot["kind"] == "square" else "long"
    long_side, short_side = placement_target(slot)["size_xy_m"]
    return "square" if long_side - short_side < 0.004 else "long"


def next_placement(slots, observations):
    ordered = placement_order(slots)
    states = {slot["id"]: slot["state"] for slot in observations}
    for step, slot in enumerate(ordered, start=1):
        state = states.get(slot["id"])
        if state in ("placed", "manual_placing_needed"):
            continue
        progress = {"slot_id": slot["id"], "step": step, "total": len(ordered)}
        if state != "empty":
            return {**progress, "state": "review"}
        return {**progress, "state": "ready", **placement_target(slot)}
    return {"state": "complete", "total": len(ordered)}


def crop_plan(layout, origin, cells):
    col, row = origin
    cols, rows = cells
    if min(col, row) < 0 or min(cols, rows) < 1 or col + cols > layout.columns or row + rows > layout.rows:
        raise ValueError("crop must fit within the original paving plan")
    x0, y0 = col * layout.pitch, row * layout.pitch
    width, depth = cols * layout.pitch - layout.joint, rows * layout.pitch - layout.joint
    slots = []
    for slot in layout.slots.values():
        (left, bottom), _, (right, top), _ = slot.footprint()
        bounds = [max(0.0, left - x0), max(0.0, bottom - y0),
                  min(width, right - x0), min(depth, top - y0)]
        dx, dy = bounds[2] - bounds[0], bounds[3] - bounds[1]
        if min(dx, dy) <= layout.joint:
            continue
        square = abs(dx - dy) < layout.joint
        slots.append({
            "id": slot.id, "bounds_m": bounds, "height_m": slot.size[2],
            "kind": "square" if square else "rectangle",
            "yaw_deg": 90 if dy > dx and not square else 0,
        })
    return {"revision": f"{layout.revision}_crop_{col}_{row}_{cols}x{rows}", "frame_id": "trial_bed",
            "size_m": [width, depth], "slots": slots,
            "placement_sequence": [slot["id"] for slot in placement_order(slots)]}
