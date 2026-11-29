import copy
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from camera2digitaltwin.__main__ import Monitor
from camera2digitaltwin.markers import Marker, detect, marker_image, retry_depth_anchor
from camera2digitaltwin.observe import Analyzer, measure_slot
from camera2digitaltwin.plan import APP_ROOT, load_config, load_plan
from camera2digitaltwin.preview import color_depth, draw_rgb_plan
from camera2digitaltwin.source import demo_frame


class DigitalTwinTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.settings = load_config(APP_ROOT / "config.json")
        cls.plan = load_plan(cls.settings)

    def test_plan_keeps_cropped_herringbone_and_fills_every_module(self):
        width, depth = self.plan["size_m"]
        self.assertAlmostEqual(width, 0.50, delta=0.002)
        self.assertAlmostEqual(depth, 0.50, delta=0.002)
        self.assertTrue({0, 90} <= {slot["yaw_deg"] for slot in self.plan["slots"]
                                  if slot["kind"] == "rectangle"})
        covered = set()
        for slot in self.plan["slots"]:
            x0, y0, x1, y1 = [round(10 * value) for value in slot["bounds_m"]]
            cells = {(x, y) for x in range(x0, x1) for y in range(y0, y1)}
            self.assertTrue(cells)
            self.assertFalse(covered & cells)
            covered.update(cells)
        self.assertEqual(covered, {(x, y) for x in range(5) for y in range(5)})

    def test_one_edge_marker_registers_the_depth_plane_and_counts_bricks(self):
        placed = {slot["id"] for slot in self.plan["slots"][::3]}
        frame = demo_frame(self.plan, self.settings, placed)
        analyzer = Analyzer(self.plan, self.settings, 2)
        first, _ = analyzer.analyze(frame)
        self.assertIsNotNone(first["reference"], first["reference_error"])
        self.assertEqual(first["plane"]["source"], "depth XYZ")
        self.assertEqual(first["placed_count"], 0)
        report, preview = analyzer.analyze(frame)
        self.assertEqual(report["reference"]["marker_ids"], [0])
        self.assertEqual(report["placed_count"], len(placed))
        self.assertEqual({s["id"] for s in report["slots"] if s["state"] == "placed"}, placed)
        self.assertNotIn("cloud", report)
        self.assertEqual(preview["depth"].ndim, 3)
        self.assertEqual(set(preview), {"depth"})

    def test_lost_anchor_withholds_count_but_keeps_depth_preview(self):
        frame = demo_frame(self.plan, self.settings, {self.plan["slots"][0]["id"]})
        analyzer = Analyzer(self.plan, self.settings, 1)
        self.assertIsNotNone(analyzer.analyze(frame)[0]["placed_count"])
        unmarked = {**frame, "amplitude": np.full(frame["amplitude"].shape, 100)}
        report, views = analyzer.analyze(unmarked)
        self.assertIsNone(report["placed_count"])
        self.assertEqual(report["slots"], [])
        self.assertIn("depth", views)
        self.assertEqual(report["plane"]["source"], "depth XYZ")

    def test_plane_is_fitted_without_a_marker_at_startup(self):
        frame = demo_frame(self.plan, {**self.settings, "markers": {}}, set())
        report, _ = Analyzer(self.plan, self.settings, 1).analyze(frame)
        self.assertEqual(report["plane"]["source"], "depth XYZ")
        self.assertIsNone(report["reference"])
        self.assertIsNone(report["placed_count"])

    def test_marker_print_size_does_not_change_metric_registration(self):
        placed = {self.plan["slots"][0]["id"]}
        frame = demo_frame(self.plan, self.settings, placed)
        settings = copy.deepcopy(self.settings)
        settings["markers"]["0"]["size_m"] = 0.22
        report, _ = Analyzer(self.plan, settings, 1).analyze(frame)
        self.assertEqual(report["reference"]["marker_ids"], [0])
        self.assertEqual(report["placed_count"], 1)

    def test_fixed_camera_keeps_the_bedding_fit_as_bricks_cover_it(self):
        analyzer = Analyzer(self.plan, self.settings, 1)
        empty = demo_frame(self.plan, self.settings, set())
        report, _ = analyzer.analyze(empty)
        self.assertEqual(report["placed_count"], 0)
        initial_plane = analyzer.bed_plane
        placed = {slot["id"] for slot in self.plan["slots"]}
        full = demo_frame(self.plan, self.settings, placed)
        report, _ = analyzer.analyze(full)
        self.assertIs(analyzer.bed_plane, initial_plane)
        self.assertEqual(report["placed_count"], len(placed))

    def test_rgb_marker_projects_outlines_before_depth_registration(self):
        frame = demo_frame(self.plan, self.settings, set())
        frame["rgb"] = cv2.cvtColor(frame["amplitude"], cv2.COLOR_GRAY2BGR)
        frame["amplitude"] = np.full(frame["amplitude"].shape, 100, dtype=np.uint8)
        report, views = Analyzer(self.plan, self.settings, 1).analyze(frame)
        self.assertEqual(set(views), {"rgb", "depth"})
        self.assertTrue(any(m["role"] == "anchor" and m["stream"] == "RGB" for m in report["marker_diagnostics"]))
        self.assertEqual(report["rgb_alignment"], "RGB edge marker")
        self.assertIn("Bed perimeter and slot outlines", report["overlay"]["rgb"])
        self.assertFalse(np.array_equal(views["rgb"], frame["rgb"]))
        self.assertEqual(report["plane"]["source"], "depth XYZ")
        self.assertIsNone(report["placed_count"])
        self.assertEqual(report["slots"], [])

    def test_single_rgb_preview_survives_missing_depth_frame(self):
        frame = demo_frame(self.plan, self.settings, set())
        rgb = cv2.cvtColor(frame["amplitude"], cv2.COLOR_GRAY2BGR)
        report, views = Analyzer(self.plan, self.settings, 1).analyze({"rgb": rgb})
        self.assertEqual(set(views), {"rgb"})
        self.assertEqual(report["rgb_alignment"], "RGB edge marker")
        self.assertFalse(np.array_equal(views["rgb"], rgb))
        self.assertIsNone(report["plane"])
        self.assertIsNone(report["placed_count"])
        self.assertIn("Waiting for", report["reference_error"])

    def test_single_shared_marker_projects_the_bed_and_can_then_be_seen_only_in_rgb(self):
        frame = demo_frame(self.plan, self.settings, {self.plan["slots"][0]["id"]})
        frame["rgb"] = cv2.cvtColor(frame["amplitude"], cv2.COLOR_GRAY2BGR)
        analyzer = Analyzer(self.plan, self.settings, 1)
        delayed, _ = analyzer.analyze({**frame, "rgb_skew_ms": 500})
        self.assertEqual(delayed["rgb_alignment"], "RGB edge marker")
        self.assertIsNone(analyzer.rgb_bed_projection)
        report, views = analyzer.analyze(frame)
        self.assertEqual(set(views), {"rgb", "depth"})
        self.assertEqual(report["rgb_alignment"], "RGB edge marker")
        self.assertNotIn("visible slots", report["overlay"]["rgb"])
        self.assertFalse(np.array_equal(views["rgb"], frame["rgb"]))
        projection = analyzer.rgb_bed_projection
        self.assertIsNotNone(projection)
        rgb_only_anchor = {**frame, "amplitude": np.full_like(frame["amplitude"], 100)}
        continued, _ = analyzer.analyze(rgb_only_anchor)
        self.assertIs(analyzer.rgb_bed_projection, projection)
        self.assertEqual(continued["reference"]["source"], "rgb")
        self.assertEqual(continued["placed_count"], 1)

    def test_rgb_renderer_submits_every_outline_even_when_it_projects_offscreen(self):
        image = np.zeros((40, 60, 3), dtype=np.uint8)
        with patch.object(cv2, "polylines") as draw:
            draw_rgb_plan(image, self.plan, [], lambda xy: xy * 200 + [180, 300])
        self.assertEqual(draw.call_count, 2 * (len(self.plan["slots"]) + 1))
        line = draw.call_args.args[1][0]
        np.testing.assert_array_equal(line[0], [180, 300])
        np.testing.assert_allclose(line[2], [280, 400], atol=1)

    def test_same_depth_frame_does_not_confirm_twice(self):
        frame = demo_frame(self.plan, self.settings, {self.plan["slots"][0]["id"]})
        frame["depth_frame_id"] = 1
        analyzer = Analyzer(self.plan, self.settings, 2)
        self.assertEqual(analyzer.analyze(frame)[0]["placed_count"], 0)
        self.assertEqual(analyzer.analyze(frame)[0]["placed_count"], 0)
        frame["depth_frame_id"] = 2
        self.assertEqual(analyzer.analyze(frame)[0]["placed_count"], 1)

    def test_qr_tag_reports_native_width_and_uses_configured_id(self):
        gray = np.full((480, 640), 255, dtype=np.uint8)
        board = {**self.settings["markers"]["0"], "family": "qr"}
        gray[200:300, 160:260] = marker_image(0, board, 100)
        matches = [m for m in detect(gray, self.settings) if m.family == "qr"]
        self.assertEqual([m.id for m in matches], [0])
        self.assertAlmostEqual(matches[0].width_px, 100, delta=5)

    def test_depth_marker_retry_returns_native_pixel_coordinates(self):
        gray = np.arange(20 * 20, dtype=np.uint8).reshape(20, 20)
        quad = np.array([[2, 3], [10, 3], [10, 12], [2, 12]], dtype=np.float32)
        enlarged = (quad + 0.5) * 3 - 0.5
        with (patch("camera2digitaltwin.markers.detect_markers", return_value=[(0, enlarged)]),
              patch("camera2digitaltwin.markers.enhance_intensity", side_effect=lambda image: image)):
            found = retry_depth_anchor(gray, Marker(0, quad, "aruco"), self.settings["markers"]["0"])
        self.assertEqual([mark.id for mark in found], [0])
        np.testing.assert_allclose(found[0].corners, quad)

    def test_depth_preview_preserves_native_range_pixels_after_registration(self):
        frame = demo_frame(self.plan, self.settings, {self.plan["slots"][0]["id"]})
        height, width = frame["amplitude"].shape
        frame["distance"] = np.broadcast_to(np.linspace(0.7, 1.4, width), (height, width))
        frame["confidence"][1, 1] = 1
        report, views = Analyzer(self.plan, self.settings, 1).analyze(frame)
        self.assertEqual(report["placed_count"], 1)
        self.assertEqual(report["depth_source"], "radial distance")
        expected, limits = color_depth(frame["distance"], frame["confidence"] == 0)
        np.testing.assert_array_equal(views["depth"], expected)
        self.assertEqual(report["depth_range_m"], limits)

    def test_preview_only_encodes_the_requested_image_and_reuses_encoding(self):
        args = SimpleNamespace(mode="demo", camera_port="port1", rgb_port="port3")
        monitor = Monitor(args, self.plan, self.settings)
        monitor.error = None
        depth = np.zeros((20, 20, 3), dtype=np.uint8)
        monitor.previews = {"depth": depth, "rgb": np.full_like(depth, 100)}
        with patch.object(cv2, "imencode", return_value=(True, np.array([123], dtype=np.uint8))) as encode:
            self.assertIsNone(monitor.preview("amplitude"))
            self.assertEqual(monitor.preview("depth"), b"{")
            self.assertEqual(monitor.preview("depth"), b"{")
            encode.assert_called_once()
            self.assertIs(encode.call_args.args[1], depth)

    def test_live_marker_search_runs_at_a_lower_rate_than_frame_processing(self):
        analyzer = Analyzer(self.plan, self.settings, 1)
        gray = np.zeros((20, 20), dtype=np.uint8)
        with (patch("camera2digitaltwin.observe.detect", return_value=[]) as decode,
              patch("camera2digitaltwin.observe.time.monotonic", return_value=10) as clock):
            analyzer._markers("depth", gray, 1)
            clock.return_value = 10.2
            analyzer._markers("depth", gray, 2)
            decode.assert_called_once()
            clock.return_value = 11
            analyzer._markers("depth", gray, 3)
            self.assertEqual(decode.call_count, 2)

    def test_previous_two_marker_config_loads_only_the_edge_anchor(self):
        legacy = copy.deepcopy(self.settings)
        legacy["markers"]["1"] = {"role": "scale", "bottom_left_xy_m": [0.53, 0.40]}
        for explicit_roles in (True, False):
            with self.subTest(explicit_roles=explicit_roles), TemporaryDirectory() as folder:
                data = copy.deepcopy(legacy)
                if not explicit_roles:
                    for marker in data["markers"].values():
                        del marker["role"]
                path = Path(folder) / "config.json"
                path.write_text(json.dumps(data), encoding="utf-8")
                self.assertEqual(load_config(path)["markers"], self.settings["markers"])

    def test_unseen_or_wrong_height_slot_is_not_counted(self):
        slot = self.plan["slots"][0]
        self.assertEqual(measure_slot(np.empty((0, 3)), slot, 0.02)["state"], "unknown")
        x0, y0, x1, y1 = slot["bounds_m"]
        x, y = np.meshgrid(np.linspace(x0, x1, 30), np.linspace(y0, y1, 30))
        points = np.column_stack((x.ravel(), y.ravel(), np.full(x.size, slot["height_m"] + 0.05)))
        self.assertEqual(measure_slot(points, slot, 0.02)["state"], "review")


if __name__ == "__main__":
    unittest.main()
