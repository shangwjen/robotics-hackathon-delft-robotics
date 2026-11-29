import json
import os
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import cv2
import numpy as np

from camera2digitaltwin.__main__ import Monitor
from camera2digitaltwin.plan import APP_ROOT, load_config, load_plan
from camera2digitaltwin.source import demo_frame
from camera2digitaltwin.workflow import CaptureWorkflow


class CaptureWorkflowTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.settings = load_config(APP_ROOT / "config.json")
        cls.plan = load_plan(cls.settings)
        cls.slot = cls.plan["slots"][0]["id"]

    def setUp(self):
        self.workflow = CaptureWorkflow(self.plan, self.settings)

    def freeze(self, workflow, placed, angle=0):
        frame = demo_frame(self.plan, self.settings, placed)
        c, s = np.cos(angle), np.sin(angle)
        frame["xyz"] = frame["xyz"] @ np.array([[1, 0, 0], [0, c, s], [0, -s, c]])
        frame["rgb"] = cv2.cvtColor(frame["amplitude"], cv2.COLOR_GRAY2BGR)
        workflow.freeze(frame)
        return workflow.capture.id

    def test_reference_calibration_sets_heading_and_later_captures_use_it(self):
        workflow = self.workflow
        angle = np.deg2rad(28)
        captured = self.freeze(workflow, {self.slot}, angle)
        with self.assertRaisesRegex(ValueError, "Calibrate with a reference"):
            workflow.evaluate(captured)
        workflow.detect(captured)
        self.assertGreater(workflow.capture.planes["bed_samples"], 0)
        self.assertGreater(workflow.capture.planes["brick_top_samples"], 0)
        with self.assertRaisesRegex(ValueError, "Calibrate with a reference"):
            workflow.evaluate(captured)
        workflow.calibrate(captured, self.slot)
        detail = workflow.summary()["calibration"]
        self.assertAlmostEqual(detail["height_mm"], 80, delta=3)
        self.assertAlmostEqual(detail["expected_distance_mm"], detail["measured_distance_mm"], delta=4)
        self.assertIsNone(workflow.capture.evaluation)
        workflow.evaluate(captured)
        self.assertEqual(workflow.capture.evaluation["placed_count"], 1)

        next_slots = {slot["id"] for slot in self.plan["slots"][2:5]}
        next_id = self.freeze(workflow, next_slots, angle)
        with self.assertRaisesRegex(LookupError, "no longer active"):
            workflow.evaluate(captured)
        workflow.evaluate(next_id)
        result = workflow.capture.evaluation
        self.assertEqual({slot["id"] for slot in result["slots"] if slot["state"] == "placed"}, next_slots)
        self.assertEqual(result["empty_count"], len(self.plan["slots"]) - len(next_slots))
        self.assertEqual(result["review_count"], 0)

    def test_empty_bed_and_wrong_reference_distance_are_rejected(self):
        workflow = self.workflow
        capture_id = self.freeze(workflow, set())
        workflow.detect(capture_id)
        with self.assertRaisesRegex(ValueError, "No flat brick top"):
            workflow.calibrate(capture_id, self.slot)
        self.assertIsNone(workflow.calibration)

        capture_id = self.freeze(workflow, {self.slot})
        workflow.detect(capture_id)
        with self.assertRaisesRegex(ValueError, "marker distance|from marker"):
            workflow.calibrate(capture_id, self.plan["slots"][-1]["id"])
        self.assertIsNone(workflow.calibration)

    def test_capture_copies_raw_depth_before_analysis(self):
        workflow = self.workflow
        frame = demo_frame(self.plan, self.settings, {self.slot})
        workflow.freeze(frame)
        frame["xyz"][:] = 0
        workflow.detect(workflow.capture.id)
        self.assertGreater(workflow.capture.planes["bed_samples"], 0)

    def wide_frame(self, placed):
        # Approximate the native depth grid looking at a 3 × 3 m area.
        width, height = 224, 172
        rows, cols = np.indices((height, width))
        x, y = -1.103 + cols * 3 / width, 1.447 - rows * 3 / height
        z = np.where((x > 0.68) & (y < 0.90), 0.31, 0.0)
        clicks = []
        for slot in placed:
            x0, y0, x1, y1 = slot["bounds_m"]
            z[(x >= x0) & (x < x1) & (y >= y0) & (y < y1)] = slot["height_m"]
            center_x, center_y = (x0 + x1) / 2, (y0 + y1) / 2
            clicks.append({"slot_id": slot["id"], "point": [
                (round((center_x + 1.103) * width / 3) + 0.5) / width,
                (round((1.447 - center_y) * height / 3) + 0.5) / height,
            ]})
        theta = np.deg2rad(22)
        c, s = np.cos(theta), np.sin(theta)
        orientation = np.array([[1, 0, 0], [0, c, s], [0, -s, c]])
        z += np.random.default_rng(11).normal(0, 0.0015, z.shape)
        xyz = np.stack((2.0 - z, -x, y), axis=-1) @ orientation
        return {"xyz": xyz, "amplitude": np.ones(x.shape), "confidence": np.zeros(x.shape, np.uint8)}, clicks

    def test_selected_brick_tops_calibrate_in_a_wide_view_without_plane_detection(self):
        references = [self.plan["slots"][0], self.plan["slots"][-1]]
        frame, clicks = self.wide_frame(references)
        workflow = self.workflow
        workflow.freeze(frame)
        workflow.calibrate(workflow.capture.id, references=clicks)
        self.assertIsNone(workflow.capture.analysis)
        calibration = workflow.calibration
        json.dumps(workflow.summary(), allow_nan=False)
        self.assertEqual(calibration.details["slot_ids"], [slot["id"] for slot in references])
        self.assertEqual(calibration.details["height_mm"], 80)
        self.assertAlmostEqual(float(calibration.plane.heights([2.0, 0.0, 0.0])), 0.0, delta=0.004)

        laid = [*references, self.plan["slots"][5]]
        workflow.freeze(self.wide_frame(laid)[0])
        workflow.evaluate(workflow.capture.id)
        result = workflow.capture.evaluation
        self.assertIs(workflow.calibration, calibration)
        self.assertEqual({slot["id"] for slot in result["slots"] if slot["state"] == "placed"},
                         {slot["id"] for slot in laid})

    def test_matching_a_large_surface_cannot_calibrate_as_a_brick(self):
        frame, _ = self.wide_frame([])
        self.workflow.freeze(frame)
        with self.assertRaisesRegex(ValueError, "measured.*matching brick"):
            self.workflow.calibrate(self.workflow.capture.id, references=[{"slot_id": self.slot, "point": [0.8, 0.7]}])
        self.assertIsNone(self.workflow.calibration)

    def test_touching_bricks_can_register_by_their_shared_footprint(self):
        slots = [{"id": "A", "bounds_m": [0, 0, 0.1, 0.1], "height_m": 0.08},
                 {"id": "B", "bounds_m": [0.1, 0, 0.2, 0.1], "height_m": 0.08}]
        workflow = CaptureWorkflow({**self.plan, "slots": slots}, self.settings)
        frame, clicks = self.wide_frame(slots)
        workflow.freeze(frame)
        workflow.calibrate(workflow.capture.id, references=clicks)
        self.assertEqual([brick["size_mm"] for brick in workflow.calibration.details["bricks"]], [None, None])
        workflow.evaluate(workflow.capture.id)
        self.assertEqual(workflow.capture.evaluation["placed_count"], 2)

    def test_evaluate_latest_counts_the_second_brick_without_another_plane_match(self):
        args = SimpleNamespace(mode="demo", camera_port="port1", rgb_port="port3", interval=0.5)
        with patch.dict(os.environ, {"TWIN_PLANE_DETECTOR": "openai", "OPENAI_API_KEY": "test-key"}):
            monitor = Monitor(args, self.plan, self.settings)
        monitor.workflow = self.workflow
        region = [0.1, 0.1, 0.9, 0.9]
        monitor.plane_locator = Mock(model="gpt-6.2-astra", find_roi=Mock(return_value=region))
        capture_id = self.freeze(self.workflow, {self.slot})
        monitor.plane_locator.find_roi.assert_not_called()
        result = monitor.capture_action("detect", capture_id)["capture"]
        monitor.plane_locator.find_roi.assert_called_once_with(
            self.workflow.capture.frame, self.settings["bed_roi"])
        self.assertEqual(result["planes"]["depth_roi"], region)
        self.assertEqual(result["planes"]["source"], "OpenAI region")
        self.assertGreater(result["planes"]["bed_samples"], 0)

        monitor.capture_action("calibrate", capture_id, self.slot)
        calibration = self.workflow.calibration
        two_slots = {self.slot, self.plan["slots"][2]["id"]}
        monitor.latest_frame = demo_frame(self.plan, self.settings, two_slots)
        monitor.updated_at = time.monotonic()
        monitor.error = None
        result = monitor.capture_action("evaluate-latest")["capture"]
        self.assertGreater(result["id"], capture_id)
        self.assertEqual({slot["id"] for slot in result["evaluation"]["slots"] if slot["state"] == "placed"}, two_slots)
        self.assertIsNone(self.workflow.capture.analysis)
        monitor.plane_locator.find_roi.assert_called_once()
        self.assertIs(self.workflow.calibration, calibration)
        with self.assertRaisesRegex(ValueError, "Calibration is active"):
            monitor.capture_action("calibrate", result["id"], self.slot)
        self.assertIs(self.workflow.calibration, calibration)

    def test_rgb_only_marker_can_be_matched_once_and_reused_for_depth_evaluation(self):
        workflow = self.workflow
        frame = demo_frame(self.plan, self.settings, {self.slot})
        frame["rgb"] = cv2.cvtColor(frame["amplitude"], cv2.COLOR_GRAY2BGR)
        frame["amplitude"] = np.full_like(frame["amplitude"], 125)
        workflow.freeze(frame)
        cid = workflow.capture.id
        workflow.detect(cid)
        self.assertIsNone(workflow.capture.report["reference"])
        self.assertTrue(workflow.capture.can_locate_marker())
        self.assertEqual(workflow.marker_preview(workflow.capture, "marker-depth").shape, frame["amplitude"].shape)
        with self.assertRaisesRegex(ValueError, "inside the depth intensity image"):
            workflow.locate_marker(cid, [-0.1, 0.5])

        anchor_x, anchor_y = self.settings["markers"]["0"]["bottom_left_xy_m"]
        _, left, top = frame["xyz"][0, 0]
        u, v = float(600 * (anchor_x + left)), float(600 * (top - anchor_y))
        height, width = frame["amplitude"].shape
        workflow.locate_marker(cid, [(u + 0.5) / width, (v + 0.5) / height])
        self.assertEqual(workflow.capture.report["reference"]["source"], "matched depth corner")
        workflow.calibrate(cid, self.slot)
        detail = workflow.calibration.details
        self.assertAlmostEqual(detail["height_mm"], 80, delta=3)
        self.assertAlmostEqual(detail["measured_distance_mm"], detail["expected_distance_mm"], delta=4)

        workflow.freeze(frame)
        cid = workflow.capture.id
        workflow.detect(cid)
        self.assertEqual(workflow.capture.report["reference"]["source"], "matched depth corner")
        workflow.evaluate(cid)
        self.assertEqual(workflow.capture.evaluation["placed_count"], 1)

        previous = workflow.capture
        shifted_frame = {**frame, "rgb": np.roll(frame["rgb"], 15, axis=1)}
        with self.assertRaisesRegex(ValueError, "RGB edge marker moved"):
            workflow.evaluate_latest(shifted_frame)
        self.assertIs(workflow.capture, previous)
        workflow.freeze(shifted_frame)
        workflow.detect(workflow.capture.id)
        self.assertIsNone(workflow.capture.report["reference"])
        self.assertIn("RGB marker moved", workflow.capture.report["reference_error"])
