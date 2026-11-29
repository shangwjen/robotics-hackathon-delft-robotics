"""Freeze a capture, register a reference brick, and measure the planned slots."""

from dataclasses import dataclass, field, replace
from datetime import datetime, timezone

import cv2
import numpy as np

from .bed import BedPlane, depth_edge_point, fit_surface
from .brick_calibration import calibrate_from_bricks
from .markers import enhance_intensity
from .observe import Analyzer, frameshape, gray_preview, measure_slot
from .plan import next_placement
from .preview import draw_registered_rgb, rgb_image
from .rgb_edges import outlined_slots
from .rgb_geometry import RgbBedProjection, load_rgb_geometry
from .round_obstacles import find_round_obstacles
from .scheduler import SlotScheduler
from .slot_observation import observe_layout


@dataclass(frozen=True)
class DepthMarker:
    pixel: tuple[float, float]
    depth_shape: tuple[int, int]
    rgb_shape: tuple[int, int]
    rgb_corners: np.ndarray


@dataclass(frozen=True)
class Calibration:
    plane: BedPlane
    marker_xyz: np.ndarray | None
    rotation: np.ndarray
    offset: np.ndarray
    details: dict
    rgb_projection: RgbBedProjection | None = None
    depth_marker: DepthMarker | None = None
    depth_shape: tuple[int, int] | None = None
    rgb_shape: tuple[int, int] | None = None
    rgb_corners: np.ndarray | None = None


def calibrate_from_brick(xyz, valid, plane, provisional_pose, marker_xy, slot, tolerance):
    """Use the marker-to-brick vector to establish heading while keeping metric depth scale."""
    rotation, offset = provisional_pose
    marker_xy = np.asarray(marker_xy, dtype=float)
    marker_xyz = (np.array([*marker_xy, 0.0]) - offset) @ rotation.T
    x0, y0, x1, y1 = slot["bounds_m"]
    nominal_sides = np.sort([x1 - x0, y1 - y0])
    expected = np.array([(x0 + x1) / 2, (y0 + y1) / 2]) - marker_xy
    distance = np.linalg.norm(expected)
    if distance < 0.10:
        raise ValueError("Choose a reference slot at least 10 cm from the marker so its heading can be measured.")

    normalized_xyz = xyz @ rotation + offset
    distances = np.linalg.norm(normalized_xyz[..., :2] - marker_xy, axis=-1)
    margin = np.linalg.norm(nominal_sides) / 2 + 0.04
    eligible = (valid & (np.abs(normalized_xyz[..., 2] - slot["height_m"]) <= tolerance)
                & (np.abs(distances - distance) <= margin))
    count, labels = cv2.connectedComponents(eligible.astype(np.uint8), connectivity=8)
    candidates, measured_distances = [], []
    for component in range(1, count):
        ys, xs = np.nonzero(labels == component)
        if len(xs) < 12:
            continue
        top = normalized_xyz[ys, xs]
        center, dimensions, _ = cv2.minAreaRect(np.ascontiguousarray(top[:, :2], dtype=np.float32))
        sides = np.sort(dimensions)
        if np.any(np.abs(sides - nominal_sides) > np.maximum(0.018, 0.25 * nominal_sides)):
            continue
        try:
            top_center, top_normal = fit_surface(xyz[ys, xs], np.column_stack((xs, ys)))
        except ValueError:
            continue
        if top_normal @ plane.normal < np.cos(np.deg2rad(8)):
            continue
        rms = np.sqrt(np.mean(((xyz[ys, xs] - top_center) @ top_normal) ** 2))
        if rms > 0.008:
            continue
        measured = np.asarray(center) - marker_xy
        radial = np.linalg.norm(measured)
        measured_distances.append(radial)
        if abs(radial - distance) > 0.035:
            continue
        yaw = np.arctan2(measured[1], measured[0]) - np.arctan2(expected[1], expected[0])
        x_direction = rotation[:, :2] @ [np.cos(yaw), np.sin(yaw)]
        corrected_rotation, corrected_offset = plane.plan_pose(marker_xyz, marker_xy, x_direction)
        result = measure_slot(xyz[valid] @ corrected_rotation + corrected_offset, slot, tolerance)
        if result["state"] != "placed":
            continue
        details = {"slot_id": slot["id"], "expected_distance_mm": round(1000 * distance, 1),
                   "measured_distance_mm": round(1000 * radial, 1),
                   "height_mm": round(1000 * float(plane.heights(top_center)), 1),
                   "size_mm": [round(1000 * float(value), 1) for value in sides[::-1]]}
        candidates.append(Calibration(plane, marker_xyz, corrected_rotation, corrected_offset, details))

    if len(candidates) > 1:
        raise ValueError("Several brick tops match the selected slot. Leave one reference brick on the bed and capture again.")
    if not candidates:
        if measured_distances:
            closest = min(measured_distances, key=lambda value: abs(value - distance))
            raise ValueError(f"Reference brick does not fit the selected slot. Expected {distance * 1000:.0f} mm "
                             f"from marker to brick center, closest brick top was {closest * 1000:.0f} mm away.")
        raise ValueError("No flat brick top of the selected size and height was found near the expected marker distance.")
    return candidates[0]


@dataclass
class Capture:
    id: int
    time: str
    frame: dict
    previews: dict
    report: dict
    revision: int = 0
    analysis: Analyzer | None = None
    planes: dict | None = None
    evaluation: dict | None = None
    depth_marker: DepthMarker | None = None
    rgb_corners: np.ndarray | None = None
    encoded: dict = field(default_factory=dict)

    def can_locate_marker(self):
        return (self.analysis is not None and self.analysis.bed_plane is not None
                and self.analysis.rgb_anchor is not None
                and (self.analysis.pose is None or self.depth_marker is not None))

    def summary(self):
        return {"id": self.id, "time": self.time, "revision": self.revision,
                "preview_views": list(self.previews), "planes": self.planes,
                "evaluation": self.evaluation, "can_locate_marker": self.can_locate_marker(), **self.report}


class CaptureWorkflow:
    """One operator's capture and fixed-camera calibration. The server serializes actions."""

    def __init__(self, plan, settings):
        self.plan, self.settings = plan, settings
        self.rgb_geometry = load_rgb_geometry(settings.get("rgb_calibration"))
        self.scheduler = SlotScheduler(plan)
        self.confirmed_obstacles = {}
        self.capture = None
        self.calibration = None
        self.last_capture_id = 0

    def _new_capture(self, frame):
        if frame is None or "xyz" not in frame:
            raise ValueError("Wait for a fresh depth frame before capturing.")
        frame = {key: value.copy() if isinstance(value, np.ndarray) else value for key, value in frame.items()}
        detector = Analyzer(self.plan, self.settings, 1)
        report, previews = detector.analyze(frame, preview_only=True)
        self.last_capture_id += 1
        return Capture(self.last_capture_id, datetime.now(timezone.utc).isoformat(), frame, previews, report,
                       rgb_corners=detector.rgb_anchor.corners if detector.rgb_anchor is not None else None)

    def freeze(self, frame):
        self.capture = self._new_capture(frame)
        self.scheduler.invalidate_check()
        self._update_round_exclusions()

    def require_capture(self, capture_id):
        if self.capture is None or self.capture.id != capture_id:
            raise LookupError("This capture is no longer active. Capture a fresh frame.")
        return self.capture

    def detect(self, capture_id):
        capture = self.require_capture(capture_id)
        detector = Analyzer(self.plan, self.settings, 1)
        reuse_plane = self.calibration is not None
        if reuse_plane:
            detector.bed_plane = self.calibration.plane
            detector.rgb_bed_projection = self.calibration.rgb_projection
        # Decode both markers again on the frozen images rather than using the live scan cache.
        report, previews = detector.analyze({**capture.frame, "rgb_frame_id": None, "depth_frame_id": None}, measure=False)
        planes = {"bed_samples": 0, "brick_top_samples": 0,
                  "source": "Saved calibration" if reuse_plane else "Local depth region",
                  "depth_roi": None if reuse_plane else list(self.settings["bed_roi"])}
        if detector.bed_plane is not None:
            xyz, _, valid = frameshape(capture.frame)
            points = xyz[valid]
            if self.calibration is not None:
                local = points @ self.calibration.rotation + self.calibration.offset
                points = points[((local[:, :2] >= 0) & (local[:, :2] <= self.plan["size_m"])).all(axis=1)]
            heights = detector.bed_plane.heights(points)
            planes["bed_samples"] = int(np.count_nonzero(np.abs(heights) <= self.settings["height_tolerance_m"]))
            planes["brick_top_samples"] = int(np.count_nonzero(
                np.abs(heights - detector.brick_height) <= self.settings["height_tolerance_m"]))
        capture.analysis, capture.planes = detector, planes
        capture.report, capture.previews = report, previews
        capture.revision += 1
        capture.encoded = {}
        capture.evaluation = None
        marker = capture.depth_marker or (self.calibration.depth_marker if self.calibration else None)
        if marker is not None and detector.pose is None and capture.can_locate_marker():
            try:
                self._use_depth_marker(capture, marker)
            except ValueError as error:
                capture.report = {**capture.report, "reference_error": str(error)}
        if detector.pose is not None:
            self._registered_preview(capture, [])

    def marker_preview(self, capture, view):
        if not capture.can_locate_marker():
            return None
        if view == "marker-depth":
            _, amplitude, _ = frameshape(capture.frame)
            return enhance_intensity(gray_preview(amplitude))
        image = rgb_image(capture.frame)
        corner = tuple(np.rint(capture.analysis.rgb_anchor.corners[3]).astype(int))
        radius = max(5, round(max(image.shape[:2]) / 120))
        cv2.circle(image, corner, radius + 2, (20, 20, 20), -1, cv2.LINE_AA)
        cv2.circle(image, corner, radius, (70, 240, 130), -1, cv2.LINE_AA)
        return image

    def locate_marker(self, capture_id, point):
        capture = self.require_capture(capture_id)
        if not capture.can_locate_marker():
            raise ValueError("Detect the bedding and one RGB edge marker before locating its depth corner.")
        if (not isinstance(point, list) or len(point) != 2
                or any(type(value) not in (int, float) or not 0 <= value <= 1 for value in point)):
            raise ValueError("Click the corresponding marker corner inside the depth intensity image.")
        height, width = capture.frame["xyz"].shape[:2]
        u = float(np.clip(point[0] * width - 0.5, 0, width - 1))
        v = float(np.clip(point[1] * height - 0.5, 0, height - 1))
        marker = DepthMarker((u, v), (height, width), capture.previews["rgb"].shape[:2],
                             capture.analysis.rgb_anchor.corners.copy())
        self._use_depth_marker(capture, marker)
        capture.evaluation = None

    def _use_depth_marker(self, capture, marker):
        detector = capture.analysis
        xyz, _, valid = frameshape(capture.frame)
        rgb_anchor = detector.rgb_anchor
        if valid.shape != marker.depth_shape or capture.previews["rgb"].shape[:2] != marker.rgb_shape:
            raise ValueError("Camera resolution changed. Locate the marker corner again in this capture.")
        if np.linalg.norm(rgb_anchor.corners - marker.rgb_corners, axis=1).max() > 6:
            raise ValueError("The RGB marker moved. Locate its depth corner again, or reset calibration if the setup moved.")
        point = depth_edge_point(xyz, valid, detector.bed_plane, marker.pixel, detector.anchor["height_m"])
        detector.pose = detector.bed_plane.plan_pose(point, detector.anchor["bottom_left_xy_m"],
                                                     self.settings["bed_x_axis_xyz"])
        capture.depth_marker = marker
        capture.report = {**capture.report, "reference": {"marker_ids": [detector.anchor_id],
                                                          "source": "matched depth corner"},
                          "reference_error": None}

    def _detected(self, capture_id):
        capture = self.require_capture(capture_id)
        if capture.analysis is None:
            raise ValueError("Detect planes on the captured frame first.")
        if capture.analysis.pose is None:
            raise ValueError(capture.report["reference_error"] or "The capture needs bedding depth and an edge marker.")
        return capture

    def calibrate(self, capture_id, slot_id=None, *, references=None):
        if self.calibration is not None:
            raise ValueError("Calibration is active. Reset it before calibrating again.")
        capture = self.require_capture(capture_id)
        xyz, _, valid = frameshape(capture.frame)
        if references is not None:
            fit = self._fit_reference_tops(xyz, valid, references)
            capture.planes = None
            capture.report = {**capture.report, "plane_error": None,
                              "plane": {"source": fit.details.get("fit_method", "Selected brick tops"),
                                        "rms_mm": round(1000 * fit.plane.rms_m, 1)}}
        else:
            self._detected(capture_id)
            slot = next((slot for slot in self.plan["slots"] if slot["id"] == slot_id), None)
            if slot is None:
                raise ValueError("Choose a reference brick slot in the right-hand plan.")
            detector = capture.analysis
            fit = calibrate_from_brick(xyz, valid, detector.bed_plane, detector.pose,
                                       detector.anchor["bottom_left_xy_m"], slot, self.settings["height_tolerance_m"])
            fit = replace(fit, rgb_projection=detector.rgb_bed_projection, depth_marker=capture.depth_marker)
        self.calibration = replace(fit, depth_shape=valid.shape,
                                   rgb_shape=capture.previews["rgb"].shape[:2] if "rgb" in capture.previews else None,
                                   rgb_corners=capture.rgb_corners.copy() if capture.rgb_corners is not None else None)
        capture.evaluation = None
        self._registered_preview(capture, [])

    def _fit_reference_tops(self, xyz, valid, references):
        slots = {slot["id"]: slot for slot in self.plan["slots"]}
        if not isinstance(references, list) or not 1 <= len(references) <= len(slots):
            raise ValueError("Choose the placed slots and link each to its brick top in the depth capture.")
        selected, used = [], set()
        for reference in references:
            if not isinstance(reference, dict):
                raise ValueError("A reference brick needs a planned slot and a depth point.")
            slot_id, point = reference.get("slot_id"), reference.get("point")
            if not isinstance(slot_id, str) or slot_id not in slots or slot_id in used:
                raise ValueError("Choose a different planned slot for each reference brick.")
            if (not isinstance(point, list) or len(point) != 2
                    or any(type(value) not in (int, float) or not 0 <= value <= 1 for value in point)):
                raise ValueError(f"Pick the physical brick top for {slot_id} inside the depth capture.")
            used.add(slot_id)
            selected.append((slots[slot_id], point))
        plane, rotation, offset, details = calibrate_from_bricks(
            xyz, valid, selected, self.settings["bed_x_axis_xyz"], self.settings["height_tolerance_m"], plan=self.plan)
        return Calibration(plane, None, rotation, offset, details)

    def evaluate_latest(self, frame):
        capture = self._new_capture(frame)
        self._evaluate(capture)
        self.capture = capture

    def evaluate(self, capture_id):
        self._evaluate(self.require_capture(capture_id))

    def _round_obstacles(self, capture):
        return capture.evaluation.get("round_obstacles", []) if capture and capture.evaluation else []

    def _update_round_exclusions(self):
        manual = {slot_id for obstacle in self.confirmed_obstacles.values() for slot_id in obstacle["slot_ids"]}
        review = {slot_id for obstacle in self._round_obstacles(self.capture) for slot_id in obstacle["slot_ids"]}
        self.scheduler.set_round_exclusions(manual, review)

    def set_round_obstacle(self, obstacle_id, capture_id, confirmed):
        if confirmed:
            capture = self.require_capture(capture_id)
            obstacle = next((item for item in self._round_obstacles(capture) if item["id"] == obstacle_id), None)
            if obstacle is None:
                raise LookupError("This round feature is unavailable. Evaluate a fresh capture.")
            job = self.scheduler.job
            if job and job.slot.plan["id"] in obstacle["slot_ids"]:
                raise ValueError("An affected slot has an active job. Finish the job before excluding it.")
            self.confirmed_obstacles[obstacle_id] = obstacle
        elif self.confirmed_obstacles.pop(obstacle_id, None) is None:
            raise LookupError("This round exclusion is no longer active.")
        self._update_round_exclusions()
        return obstacle["slot_ids"] if confirmed else []

    def _evaluate(self, capture):
        calibration = self.calibration
        if calibration is None:
            raise ValueError("Calibrate with a reference brick before evaluating the layout.")
        xyz, _, valid = frameshape(capture.frame)
        if valid.shape != calibration.depth_shape:
            raise ValueError("The depth camera resolution changed. Reset calibration and capture again.")
        detector = capture.analysis
        if calibration.marker_xyz is not None and detector is not None and detector.pose is not None:
            rotation, offset = detector.pose
            marker_xyz = (np.array([*detector.anchor["bottom_left_xy_m"], 0.0]) - offset) @ rotation.T
            if np.linalg.norm(marker_xyz - calibration.marker_xyz) > 0.025:
                raise ValueError("The edge marker has shifted more than 25 mm. Reset calibration and capture again.")
        elif (calibration.marker_xyz is not None and capture.rgb_corners is not None and calibration.rgb_corners is not None
              and capture.previews["rgb"].shape[:2] == calibration.rgb_shape):
            if np.linalg.norm(capture.rgb_corners - calibration.rgb_corners, axis=1).max() > 6:
                raise ValueError("The RGB edge marker moved. Reset calibration and capture again.")
        local_xyz = xyz @ calibration.rotation + calibration.offset
        rgb_outlines, rgb_status = self._rgb_outlines(capture, calibration)
        tolerance = self.settings["height_tolerance_m"]
        planned, size = self.plan["slots"], self.plan["size_m"]
        round_obstacles, round_pixels = find_round_obstacles(local_xyz, valid, planned, size, tolerance)
        for index, obstacle in enumerate(round_obstacles, start=1):
            obstacle["id"] = f"{capture.id}-{index}"
        slots, unassigned = observe_layout(local_xyz, valid & ~round_pixels, planned, tolerance,
                                           size_m=size, rgb_outlines=rgb_outlines)
        capture.evaluation = {"slots": slots, "placed_count": sum(slot["state"] == "placed" for slot in slots),
                              "empty_count": sum(slot["state"] == "empty" for slot in slots),
                              "review_count": sum(slot["state"] not in ("empty", "placed") for slot in slots),
                              "placement": next_placement(self.plan["slots"], slots),
                              "rgb_edges": {"status": rgb_status,
                                            "confirmed_count": sum(slot.get("evidence") == "shared_rgb" for slot in slots)},
                              "unassigned_bricks": unassigned, "round_obstacles": round_obstacles}
        self._registered_preview(capture, slots)
        # The scheduler consumes observations after the depth result is complete.
        round_review = {slot_id for obstacle in round_obstacles for slot_id in obstacle["slot_ids"]}
        self.scheduler.observe(capture.id, capture.frame.get("depth_frame_id"), slots, round_review=round_review)

    def _rgb_outlines(self, capture, calibration):
        if "rgb" not in capture.previews:
            return (), "missing_rgb"
        if (capture.frame.get("rgb_skew_ms") or 0) > 400:
            return (), "stale_rgb"
        if self.rgb_geometry is None or self.rgb_geometry.image_size_px != tuple(capture.previews["rgb"].shape[1::-1]):
            return (), "missing_geometry"
        pose = calibration.rotation, calibration.offset
        return outlined_slots(rgb_image(capture.frame), self.rgb_geometry, pose, self.plan), "checked"

    def _registered_preview(self, capture, slots):
        if self.calibration is None or "rgb" not in capture.previews:
            return
        if (capture.frame.get("rgb_skew_ms") or 0) > 400:
            return
        image_size = tuple(capture.previews["rgb"].shape[1::-1])
        geometry = next((geometry for geometry in (self.rgb_geometry, self.calibration.rgb_projection)
                         if geometry is not None and geometry.image_size_px == image_size), None)
        if geometry is None:
            return
        rgb = rgb_image(capture.frame)
        pose = self.calibration.rotation, self.calibration.offset
        draw_registered_rgb(rgb, self.plan, slots, pose, geometry)
        capture.previews = {**capture.previews, "rgb": rgb}
        capture.report = {**capture.report, "rgb_alignment": "reference brick calibration",
                          "overlay": {"rgb": "Bed and slot outlines · reference brick calibration"}}
        capture.revision += 1
        capture.encoded = {}

    def reset_calibration(self):
        self.scheduler.reset()
        if self.capture is not None:
            capture = self.capture
            detector = Analyzer(self.plan, self.settings, 1)
            capture.report, capture.previews = detector.analyze(capture.frame, preview_only=True)
            capture.analysis = capture.planes = capture.evaluation = capture.depth_marker = None
            capture.revision += 1
            capture.encoded = {}
        self.calibration = None
        self._update_round_exclusions()

    def reset_session(self):
        self.scheduler.reset()
        self.capture = self.calibration = None
        self.confirmed_obstacles.clear()

    def summary(self):
        pending = [item for item in self._round_obstacles(self.capture)
                   if not self.scheduler.manual_slots.issuperset(item["slot_ids"])]
        return {"capture": self.capture.summary() if self.capture else None,
                "calibration": self.calibration.details if self.calibration else None,
                "round_obstacles": {"pending": pending, "confirmed": list(self.confirmed_obstacles.values())},
                "scheduler": self.scheduler.summary()}
