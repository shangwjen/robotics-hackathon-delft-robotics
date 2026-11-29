"""Classify coverage of each planned brick footprint from 3D points."""

from collections import Counter
from functools import partial
import time

import cv2
import numpy as np

from .bed import depth_edge_point, fit_bed_plane
from .markers import detect, retry_depth_anchor
from .preview import color_depth, draw_registered_rgb, draw_rgb_plan, rgb_image
from .rgb_geometry import fit_rgb_bed_projection, load_rgb_geometry, map_plane, rgb_marker_outline


# Leave 10 mm for depth noise and small errors in the fitted bed height.
MIN_BED_TOLERANCE_M = 0.030
SLOT_EDGE_MARGIN_M = 0.015
SLOT_SAMPLE_CELL_M = 0.023


def frameshape(frame):
    xyz = np.asarray(frame["xyz"], dtype=np.float64)
    if xyz.ndim != 3 or xyz.shape[-1] != 3 or min(xyz.shape[:2]) < 2:
        raise ValueError("expected an organized H×W×3 XYZ array in metres")
    amplitude = np.squeeze(frame["amplitude"])
    confidence = np.squeeze(frame["confidence"])
    if amplitude.shape != xyz.shape[:2] or confidence.shape != xyz.shape[:2]:
        raise ValueError("amplitude and confidence must match the XYZ grid")
    valid = np.isfinite(xyz).all(axis=-1) & np.any(xyz != 0, axis=-1)
    valid &= (confidence.astype(np.uint64) & 1) == 0
    return xyz, amplitude, valid


def gray_preview(amplitude):
    values = amplitude[np.isfinite(amplitude)]
    if not len(values):
        return np.zeros(amplitude.shape, dtype=np.uint8)
    lo, hi = np.percentile(values, [1, 99])
    if hi <= lo:
        lo, hi = values.min(), values.max()
    scaled = (np.where(np.isfinite(amplitude), amplitude, lo) - lo) * (255 / max(hi - lo, 1e-9))
    return np.clip(scaled, 0, 255).astype(np.uint8)


def measure_slot(points, slot, tolerance):
    x0, y0, x1, y1 = slot["bounds_m"]
    # Joints and mixed depth returns at a brick edge should not decide whether its slot is filled.
    lower = np.array([x0 + SLOT_EDGE_MARGIN_M, y0 + SLOT_EDGE_MARGIN_M])
    upper = np.array([x1 - SLOT_EDGE_MARGIN_M, y1 - SLOT_EDGE_MARGIN_M])
    xy = points[:, :2]
    selected = ((xy >= lower) & (xy < upper)).all(axis=1)
    size = upper - lower
    bins = np.maximum(1, np.ceil(size / SLOT_SAMPLE_CELL_M).astype(int))
    cells = np.clip(np.floor((xy[selected] - lower) / size * bins).astype(int), 0, bins - 1)
    cell_id = cells[:, 1] * bins[0] + cells[:, 0]
    total = int(bins.prod())
    z = points[selected, 2]
    count = np.bincount(cell_id, minlength=total)
    bed_tolerance = max(tolerance, MIN_BED_TOLERANCE_M)
    near_top = np.abs(z - slot["height_m"]) <= tolerance
    top = np.bincount(cell_id[near_top], minlength=total)
    bed = np.bincount(cell_id[np.abs(z) <= bed_tolerance], minlength=total)
    occupied = count > 0
    raised = occupied & (top >= count * 0.7)
    clear = occupied & (bed >= count * 0.7)
    covered, raised_share, clear_share = (float(mask.mean()) for mask in (occupied, raised, clear))
    clear_grid = clear.reshape(bins[1], bins[0])
    # A sparse but distributed view of the bedding can still verify an empty slot.
    sparse_clear = (clear_share >= 0.55 and not raised.any()
                    and clear_grid.any(axis=0).all() and clear_grid.any(axis=1).all())
    if raised_share >= 0.7 and raised_share >= 0.88 * covered:
        state = "placed"
    elif (clear_share >= 0.7 or sparse_clear) and clear_share >= 0.88 * covered:
        state = "empty"
    else:
        state = "unknown" if covered < 0.55 else "review"
    result = {"id": slot["id"], "state": state, "coverage": round(covered, 2),
              "top_support": round(raised_share, 2), "bed_support": round(clear_share, 2)}
    if state == "unknown":
        result["reason"] = "Too little of the slot has usable depth."
    elif state == "review":
        result["reason"] = "Depth did not confirm a brick top or clear bedding across the slot."
    return result


class Analyzer:
    MARKER_INTERVAL_S = 0.6

    def __init__(self, plan, settings, confirmations, *, keep_plane=True):
        self.plan, self.settings, self.confirmations = plan, settings, confirmations
        self.streak = Counter()
        self.last_depth_frame = None
        self.bed_plane = None
        self.pose = None
        self.rgb_anchor = None
        self.keep_plane = keep_plane
        self.marker_scans = {}
        self.brick_height = float(np.median([slot["height_m"] for slot in plan["slots"]]))
        self.rgb_geometry = load_rgb_geometry(settings.get("rgb_calibration"))
        self.rgb_bed_projection = None
        key, self.anchor = next(iter(settings["markers"].items()))
        self.anchor_id = int(key)

    def _markers(self, stream, gray, frame_id):
        if gray is None:
            self.marker_scans.pop(stream, None)
            return []
        if frame_id is None:
            return detect(gray, self.settings)
        now = time.monotonic()
        previous = self.marker_scans.get(stream)
        if previous is not None:
            scanned_id, scanned_at, shape, marks = previous
            if shape == gray.shape and (scanned_id == frame_id or now - scanned_at < self.MARKER_INTERVAL_S):
                return marks
        marks = detect(gray, self.settings)
        self.marker_scans[stream] = (frame_id, time.monotonic(), gray.shape, marks)
        return marks

    def _registration(self, xyz, valid, rgb_matches, depth_matches, rgb_geometry):
        anchor = self.anchor
        plane = self.bed_plane
        sources = []
        if len(rgb_matches) == 1 and rgb_geometry is not None:
            sources.append(("rgb", partial(rgb_geometry.edge_point, rgb_matches[0].corners[3],
                                           plane, anchor["height_m"])))
        if len(depth_matches) == 1:
            source = ("depth amplitude", partial(depth_edge_point, xyz, valid, plane,
                                                 depth_matches[0].corners[3], anchor["height_m"]))
            sources.insert(0 if rgb_geometry is self.rgb_bed_projection else len(sources), source)

        errors = []
        for source, locate in sources:
            try:
                pose = plane.plan_pose(locate(), anchor["bottom_left_xy_m"], self.settings["bed_x_axis_xyz"])
                return pose, {"marker_ids": [self.anchor_id], "source": source}, None
            except ValueError as error:
                errors.append(str(error))
        if errors:
            issue = errors[0]
        elif len(rgb_matches) > 1 or len(depth_matches) > 1:
            issue = f"Duplicate edge anchor ID {self.anchor_id}. Use one printout."
        elif rgb_matches:
            issue = "RGB marker detected. The depth head could not decode its corner in this capture."
        else:
            issue = f"Waiting for edge anchor ID {self.anchor_id}."
        return None, None, issue

    def _fit_rgb_bed(self, xyz, valid, rgb_matches, depth_matches, pose, image_size):
        if len(rgb_matches) != 1 or len(depth_matches) != 1 or rgb_matches[0].family != depth_matches[0].family:
            raise ValueError("Show the same edge marker to both cameras for RGB alignment.")
        if abs(self.anchor["height_m"]) > 0.002:
            raise ValueError("Automatic RGB alignment needs the printout level with the bedding.")
        rgb_mark, depth_mark = rgb_matches[0], depth_matches[0]
        if min(depth_mark.width_px, depth_mark.height_px) < 12 or min(rgb_mark.width_px, rgb_mark.height_px) < 24:
            raise ValueError("The marker is too small in one view for RGB alignment. Use a larger print.")
        try:
            marker_xyz = np.array([depth_edge_point(xyz, valid, self.bed_plane, corner, 0.0)
                                   for corner in depth_mark.corners])
        except ValueError as error:
            raise ValueError("The depth camera needs valid bedding samples around all four marker corners.") from error
        rotation, offset = pose
        width, height = self.plan["size_m"]
        border = np.array([[0, 0, 0], [width, 0, 0], [width, height, 0], [0, height, 0]])
        bed_xyz = (border - offset) @ rotation.T
        return fit_rgb_bed_projection(marker_xyz, rgb_mark.corners, bed_xyz, rotation[:, :2], image_size)

    def _draw_rgb(self, image, slots, rgb_matches, pose, rgb_projection):
        hint = f"Waiting for edge marker ID {self.anchor_id} in RGB."
        calibrated = rgb_projection is not None and rgb_projection is self.rgb_geometry and pose is not None
        if len(rgb_matches) == 1 and not calibrated:
            try:
                matrix = rgb_marker_outline(self.anchor, rgb_matches[0].corners, self.plan["size_m"])
            except ValueError as error:
                hint = str(error)
            else:
                draw_rgb_plan(image, self.plan, slots, partial(map_plane, matrix=matrix))
                return "RGB edge marker", "Bed perimeter and slot outlines · RGB edge marker"
        elif len(rgb_matches) > 1:
            hint = f"Duplicate edge anchor ID {self.anchor_id} in RGB. Use one printout."

        if rgb_projection is not None and pose is not None:
            draw_registered_rgb(image, self.plan, slots, pose, rgb_projection)
            method = "camera calibration" if calibrated else "shared edge marker"
            return method, f"Bed perimeter and slot outlines · {method}"
        return None, hint

    def analyze(self, frame, *, measure=True, preview_only=False):
        rgb = rgb_image(frame)
        camera_errors = dict(frame.get("camera_errors", {}))
        if "rgb_jpeg" in frame and rgb is None:
            camera_errors["rgb"] = "RGB JPEG could not be decoded"
        images = {}
        rgb_gray = None if rgb is None else cv2.cvtColor(rgb, cv2.COLOR_BGR2GRAY)
        rgb_matches = [mark for mark in self._markers("rgb", rgb_gray, frame.get("rgb_frame_id"))
                       if mark.id == self.anchor_id]
        self.rgb_anchor = rgb_matches[0] if len(rgb_matches) == 1 else None
        if not self.keep_plane:
            self.rgb_bed_projection = None
        image_size = None if rgb is None else tuple(rgb.shape[1::-1])
        synchronized = (frame.get("rgb_skew_ms") or 0) <= 400
        rgb_projection = next((geometry for geometry in (self.rgb_geometry, self.rgb_bed_projection)
                               if image_size and synchronized and image_size == getattr(geometry, "image_size_px", None)), None)
        depth_marks = []
        depth = xyz = valid = None
        plane_diagnostics = None
        depth_limits = None
        pose = reference = None
        notice = None if preview_only else "Waiting for the fixed depth stream."
        if "xyz" in frame:
            xyz, samples, valid = frameshape(frame)
            distance = np.squeeze(frame["distance"]) if "distance" in frame else np.linalg.norm(xyz, axis=-1)
            if distance.shape != xyz.shape[:2]:
                raise ValueError("range image must match the XYZ grid")
            depth, depth_limits = color_depth(distance, valid)
            if not preview_only:
                gray = gray_preview(samples)
                depth_marks = self._markers("depth", gray, frame.get("depth_frame_id"))
                # The captured analysis can afford a second search at higher resolution.
                if not measure and self.rgb_anchor is not None and not any(m.id == self.anchor_id for m in depth_marks):
                    depth_marks.extend(retry_depth_anchor(gray, self.rgb_anchor, self.anchor))
            if not preview_only and (self.bed_plane is None or not self.keep_plane):
                self.bed_plane = None
                try:
                    self.bed_plane = fit_bed_plane(xyz, valid, self.settings["bed_roi"], self.brick_height)
                except ValueError as error:
                    notice = str(error)
            if not preview_only and self.bed_plane is not None:
                plane_diagnostics = {"source": "depth XYZ", "rms_mm": round(1000 * self.bed_plane.rms_m, 1),
                                     "support_pct": round(100 * self.bed_plane.inlier_fraction, 1)}
                depth_matches = [mark for mark in depth_marks if mark.id == self.anchor_id]
                pose, reference, notice = self._registration(xyz, valid, rgb_matches, depth_matches, rgb_projection)
                if rgb_projection is None and synchronized and pose is not None and rgb_matches and depth_matches:
                    try:
                        rgb_projection = self._fit_rgb_bed(xyz, valid, rgb_matches, depth_matches, pose, image_size)
                        self.rgb_bed_projection = rgb_projection
                    except ValueError:
                        # The RGB outline can still be drawn directly from its marker.
                        pass
        else:
            self.marker_scans.pop("depth", None)
        self.pose = pose
        slots = []
        result = {"reference": reference, "reference_error": notice if pose is None else None,
                  "placed_count": None, "plane": plane_diagnostics,
                  "plane_error": notice if plane_diagnostics is None else None, "camera_errors": camera_errors,
                  "rgb_skew_ms": frame.get("rgb_skew_ms"), "depth_range_m": depth_limits}
        if valid is not None:
            result["valid_depth_pct"] = round(float(valid.mean()) * 100, 1)
            result["depth_source"] = "radial distance" if "distance" in frame else "XYZ distance estimate"
        if pose is None:
            self.streak.clear()
        elif measure and not preview_only:
            rotation, offset = pose
            points = xyz[valid] @ rotation + offset
            slots = [measure_slot(points, slot, self.settings["height_tolerance_m"])
                     for slot in self.plan["slots"]]
            frame_id = frame.get("depth_frame_id")
            increment = frame_id is None or frame_id != self.last_depth_frame
            self.last_depth_frame = frame_id
            self.streak = Counter({slot["id"]: self.streak[slot["id"]] + int(increment)
                                   for slot in slots if slot["state"] == "placed"})
            for slot in slots:
                if slot["state"] == "placed" and self.streak[slot["id"]] < self.confirmations:
                    slot["state"] = "pending"
            result["placed_count"] = sum(slot["state"] == "placed" for slot in slots)
        result["slots"] = slots
        result["marker_diagnostics"] = [
            {"id": m.id, "role": self.settings["markers"].get(str(m.id), {}).get("role", "unassigned"),
             "family": m.family, "width_px": round(m.width_px, 1), "height_px": round(m.height_px, 1),
             "stream": stream}
            for stream, marks in (("RGB", rgb_matches), ("Depth amplitude", depth_marks)) for m in marks
        ]
        result["visible_marker_ids"] = sorted({m.id for m in (*rgb_matches, *depth_marks)})
        if rgb is not None:
            method, hint = self._draw_rgb(rgb, slots, rgb_matches, pose, rgb_projection)
            if method is not None:
                result["rgb_alignment"] = method
            result["overlay"] = {"rgb": hint}
        for key, image in (("rgb", rgb), ("depth", depth)):
            if image is not None:
                images[key] = image
        return result, images
