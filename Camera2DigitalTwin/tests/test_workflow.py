import json
import time
from types import SimpleNamespace
import unittest

import cv2
import numpy as np

from camera2digitaltwin.__main__ import Monitor
from camera2digitaltwin.brick_calibration import calibrate_from_tops
from camera2digitaltwin.observe import measure_slot
from camera2digitaltwin.plan import APP_ROOT, load_config, load_plan, next_placement
from camera2digitaltwin.rgb_edges import outlined_slots
from camera2digitaltwin.scheduler import SlotStatus
from camera2digitaltwin.source import demo_frame
from camera2digitaltwin.slot_observation import observe_layout
from camera2digitaltwin.workflow import CaptureWorkflow


TRIAL_SIZE_M = (0.50, 0.50)


def oblique_depth(bounds, height=0.08):
    """Trace an oblique, coarse depth grid against a box sitting on bedding."""
    forward = np.array([0.65, 0.71, -0.25])
    forward /= np.linalg.norm(forward)
    right = np.cross(forward, [0, 0, 1])
    right /= np.linalg.norm(right)
    up = np.cross(right, forward)
    rows, cols = np.indices((172, 224), dtype=float)
    origin = (np.array([0.24, 0.26, 0]) - 2 * forward
              + (cols - 111.3)[..., None] * 0.012 * right - (rows - 85.3)[..., None] * 0.012 * up)
    t_bed = -origin[..., 2] / forward[2]
    near = (np.array([*bounds[:2], 0]) - origin) / forward
    far = (np.array([*bounds[2:], height]) - origin) / forward
    t_box = np.minimum(near, far).max(axis=-1)
    hit = (t_box <= np.maximum(near, far).min(axis=-1)) & (t_box <= t_bed)
    xyz = origin + np.where(hit, t_box, t_bed)[..., None] * forward
    tops = hit & np.isclose(xyz[..., 2], height)
    return xyz, tops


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
        expected = next(slot_id for slot_id in self.plan["placement_sequence"] if slot_id != self.slot)
        placement = workflow.capture.evaluation["placement"]
        self.assertEqual((placement["state"], placement["slot_id"]), ("ready", expected))

        next_slots = {slot["id"] for slot in self.plan["slots"][2:5]}
        next_id = self.freeze(workflow, next_slots, angle)
        with self.assertRaisesRegex(LookupError, "no longer active"):
            workflow.evaluate(captured)
        workflow.evaluate(next_id)
        result = workflow.capture.evaluation
        self.assertEqual({slot["id"] for slot in result["slots"] if slot["state"] == "placed"}, next_slots)
        self.assertEqual(result["empty_count"], len(self.plan["slots"]) - len(next_slots))
        self.assertEqual(result["review_count"], 0)

    def test_next_placement_respects_sequence_and_uncertain_depth(self):
        slots = [{"id": "upper", "bounds_m": [0, 0.1, 0.2, 0.2], "yaw_deg": 0},
                 {"id": "right", "bounds_m": [0.2, 0, 0.3, 0.2], "yaw_deg": 90},
                 {"id": "origin", "bounds_m": [0, 0, 0.2, 0.1], "yaw_deg": 0}]
        states = [{"id": "upper", "state": "placed"}, {"id": "origin", "state": "placed"},
                  {"id": "right", "state": "unknown"}]
        self.assertEqual(next_placement(slots, states),
                         {"state": "review", "slot_id": "right", "step": 2, "total": 3})
        states[-1]["state"] = "empty"
        target = next_placement(slots, states)
        self.assertEqual((target["state"], target["slot_id"], target["yaw_deg"]), ("ready", "right", 90))
        np.testing.assert_allclose(target["bottom_center_m"], [0.25, 0.1, 0.0])
        states[-1]["state"] = "placed"
        self.assertEqual(next_placement(slots, states), {"state": "complete", "total": 3})

    def test_depth_evaluation_is_independent_of_scheduler_status(self):
        workflow = self.workflow
        capture_id = self.freeze(workflow, {self.slot})
        workflow.detect(capture_id)
        workflow.calibrate(capture_id, self.slot)
        workflow.evaluate(capture_id)
        baseline = workflow.capture.evaluation

        capture_id = self.freeze(workflow, {self.slot})
        other = next(slot for slot in workflow.scheduler.slots.values() if slot.plan["id"] != self.slot)
        other.status = SlotStatus.PLACED
        other.observation = "placed"
        workflow.evaluate(capture_id)
        self.assertEqual(workflow.capture.evaluation, baseline)
        self.assertEqual(workflow.capture.evaluation["placed_count"], 1)

    def test_layout_assigns_bricks_and_keeps_unrecognized_depth_inconclusive(self):
        rows, cols = np.indices((110, 220))
        x, y = cols * 0.005, rows * 0.005
        boxes = [[0, 0, 0.2, 0.1], [0.23, 0, 0.43, 0.1], [0.46, 0, 0.66, 0.1],
                 [0.69, 0, 0.89, 0.1]]
        slots = [{"id": str(i), "bounds_m": box, "kind": "rectangle", "height_m": 0.08}
                 for i, box in enumerate(boxes)]
        z = np.zeros(x.shape)
        z[(x < 0.2) & (y < 0.1)] = 0.08
        z[(x >= 0.25) & (x < 0.35) & (y < 0.1)] = 0.08
        small_patch = (x >= 0.50) & (x < 0.565) & (y >= 0.012) & (y < 0.072)
        valid = np.ones(z.shape, dtype=bool)
        for height in (0.17, 0.08):
            with self.subTest(patch_height=height):
                z[small_patch] = height
                xyz = np.stack((x, y, z), axis=-1)
                measured, unassigned = observe_layout(xyz, valid, slots, 0.02, size_m=(0.90, 0.50))
                self.assertEqual([result["state"] for result in measured], ["placed", "misplaced", "review", "empty"])
                self.assertEqual([brick["brick_type"] for brick in unassigned], ["square"])

    def test_depth_below_bedding_leaves_slot_unverified(self):
        slots = [{"id": "A", "bounds_m": [0, 0, 0.10, 0.10], "kind": "square", "height_m": 0.08}]
        rows, cols = np.indices((42, 42))
        x, y = cols * 0.005 - 0.05, rows * 0.005 - 0.05
        below_bed = (x >= 0) & (x < 0.1) & (y >= 0) & (y < 0.1)
        xyz = np.stack((x, y, np.where(below_bed | (x >= 0.1), -0.10, 0)), axis=-1)
        valid = np.ones(x.shape, dtype=bool)
        result, _ = observe_layout(xyz, valid, slots, 0.02, size_m=(0.10, 0.10))
        self.assertEqual(result[0]["state"], "review")
        result, _ = observe_layout(xyz, ~below_bed, slots, 0.02, size_m=(0.10, 0.10))
        self.assertEqual(result[0]["state"], "unknown")
        xyz[below_bed, 2] = 0
        result, _ = observe_layout(xyz, valid, slots, 0.02, size_m=(0.10, 0.10))
        self.assertEqual(result[0]["state"], "empty")

    def test_joints_separate_bricks_without_hiding_a_missing_brick(self):
        slots = [{"id": label, "bounds_m": box, "kind": kind, "height_m": 0.08}
                 for label, box, kind in [("A", [0, 0, 0.10, 0.10], "square"),
                                          ("B", [0.10, 0, 0.30, 0.10], "rectangle"),
                                          ("C", [0.30, 0, 0.40, 0.10], "square")]]
        rows, cols = np.indices((26, 86))
        x, y = (cols + 0.5) * 0.005, (rows + 0.5) * 0.005
        first_top = (x > 0.010) & (x < 0.090)
        second_top = (x > 0.115) & (x < 0.290)
        tops = (first_top | second_top) & (y > 0.010) & (y < 0.090)
        valid = np.ones(tops.shape, dtype=bool)
        no_joint_returns = ~((x >= 0.090) & (x < 0.115))
        xyz = np.stack((x, y, tops * 0.08), axis=-1)

        for samples in (valid, no_joint_returns):
            results, loose = observe_layout(xyz, samples, slots, 0.02, size_m=(0.40, 0.10))
            self.assertEqual([slot["state"] for slot in results], ["placed", "placed", "empty"])
            self.assertEqual(loose, [])

    def test_joint_returns_at_slot_edges_do_not_reduce_brick_top_support(self):
        slot = {"id": "A", "bounds_m": [0, 0, 0.1, 0.1], "height_m": 0.08}
        rows, cols = np.indices((20, 20))
        x, y = (cols + 0.5) * 0.005, (rows + 0.5) * 0.005
        top = (x >= 0.015) & (x < 0.085) & (y >= 0.015) & (y < 0.085)
        points = np.column_stack((x.ravel(), y.ravel(), (0.08 * top).ravel()))
        self.assertEqual(measure_slot(points, slot, 0.02)["top_support"], 1.0)

    def test_shifted_top_is_matched_once_and_joint_spill_does_not_flag_neighbor(self):
        slots = [{"id": "A", "bounds_m": [0, 0, 0.1, 0.1], "kind": "square", "height_m": 0.08},
                 {"id": "B", "bounds_m": [0.1, 0, 0.2, 0.1], "kind": "square", "height_m": 0.08},
                 {"id": "C", "bounds_m": [0.2, 0, 0.3, 0.1], "kind": "square", "height_m": 0.08}]
        rows, cols = np.indices((25, 70))
        x, y = (cols + 0.5) * 0.005, (rows + 0.5) * 0.005
        valid = np.ones(x.shape, dtype=bool)

        def measure(left):
            z = ((x >= left) & (x < left + 0.10) & (y < 0.10)) * 0.08
            z[5, 25:28] = 0.13
            return observe_layout(np.stack((x, y, z), axis=-1), valid, slots, 0.02, size_m=(0.30, 0.10))

        placed, loose = measure(0.080)
        self.assertIn(placed[0]["state"], ("empty", "review"))
        self.assertEqual([slot["state"] for slot in placed[1:]], ["placed", "empty"])
        self.assertEqual(loose, [])

        misplaced, loose = measure(0.060)
        self.assertEqual([slot["state"] for slot in misplaced], ["misplaced", "misplaced", "empty"])
        self.assertEqual(len(loose), 1)

    def test_sparse_bedding_must_span_the_slot_to_verify_it_empty(self):
        slot = {"id": "A", "bounds_m": [0, 0, 0.1, 0.1], "kind": "square", "height_m": 0.08}
        rows, cols = np.indices((4, 4))
        x, y = 0.012 + (cols + 0.5) * 0.019, 0.012 + (rows + 0.5) * 0.019
        xyz = np.stack((x, y, np.zeros(x.shape)), axis=-1)
        spread = np.array([[1, 0, 1, 0], [0, 1, 0, 1], [1, 1, 1, 0], [0, 1, 1, 1]], dtype=bool)
        clustered = np.array([[1, 0, 1, 0], [1, 1, 1, 0], [1, 1, 0, 0], [1, 1, 1, 0]], dtype=bool)

        clear, _ = observe_layout(xyz, spread, [slot], 0.02, size_m=(0.10, 0.10))
        unclear, _ = observe_layout(xyz, clustered, [slot], 0.02, size_m=(0.10, 0.10))
        self.assertEqual(clear[0]["state"], "empty")
        self.assertEqual(unclear[0]["state"], "review")

    def test_reset_session_discards_capture_fit_and_brick_progress(self):
        workflow = self.workflow
        capture_id = self.freeze(workflow, {self.slot})
        workflow.detect(capture_id)
        workflow.calibrate(capture_id, self.slot)
        workflow.evaluate(capture_id)
        self.assertEqual(workflow.scheduler.slots[self.slot].status, SlotStatus.PLACED)

        workflow.reset_session()
        self.assertIsNone(workflow.capture)
        self.assertIsNone(workflow.calibration)
        self.assertIsNone(workflow.scheduler.checked_capture)
        self.assertTrue(all(slot.status == SlotStatus.EMPTY for slot in workflow.scheduler.slots.values()))
        self.assertGreater(self.freeze(workflow, {self.slot}), capture_id)
        with self.assertRaises(LookupError):
            workflow.require_capture(capture_id)

    def test_table_variation_with_depth_offset_is_clear_bedding(self):
        slot = {"id": "A", "bounds_m": [0, 0, 0.10, 0.10], "kind": "square", "height_m": 0.08}
        rows, cols = np.indices((32, 32))
        x, y = cols * 0.005 - 0.03, rows * 0.005 - 0.03
        z = np.where(x < 0.05, 0.024, -0.026)
        xyz = np.stack((x, y, z), axis=-1)
        valid = np.ones(z.shape, dtype=bool)
        results, loose = observe_layout(xyz, valid, [slot], 0.02, size_m=(0.10, 0.10))
        self.assertEqual(results[0]["state"], "empty")
        self.assertEqual(loose, [])

        xyz[(x >= 0.03) & (x < 0.08), 2] = 0.05
        results, _ = observe_layout(xyz, valid, [slot], 0.02, size_m=(0.10, 0.10))
        self.assertEqual(results[0]["state"], "review")

    def test_broad_brick_height_surface_needs_review(self):
        slots = [{"id": str(i), "bounds_m": box, "height_m": 0.08} for i, box in enumerate(
            ([0, 0, 0.10, 0.10], [0.10, 0, 0.20, 0.10], [0.38, 0.30, 0.48, 0.40]))]
        rows, cols = np.indices((125, 125))
        x, y = cols * 0.005 - 0.04, rows * 0.005 - 0.04
        z = ((x < 0.32) & (y < 0.22)) * 0.08
        xyz = np.stack((x, y, z), axis=-1)
        results, unassigned = observe_layout(xyz, np.ones(z.shape, dtype=bool), slots, 0.02, size_m=TRIAL_SIZE_M,
                                              rgb_outlines={slot["id"] for slot in slots})
        self.assertEqual([result["state"] for result in results], ["review", "review", "empty"])
        self.assertEqual(results[0]["top_support"], 1.0)
        self.assertIn("unresolved footprint", results[0]["reason"])
        self.assertEqual(unassigned, [])

    def test_isolated_off_height_returns_do_not_block_clear_bedding(self):
        slot = {"id": "A", "bounds_m": [0, 0, 0.1, 0.1], "height_m": 0.08}
        rows, cols = np.indices((25, 25))
        z = np.zeros(rows.shape)
        z[[3, 9, 15], [5, 12, 16]] = 0.15
        xyz = np.stack((cols * 0.005, rows * 0.005, z), axis=-1)
        results, _ = observe_layout(xyz, np.ones(z.shape, dtype=bool), [slot], 0.02, size_m=TRIAL_SIZE_M)
        self.assertEqual(results[0]["state"], "empty")

    def test_side_shared_with_an_empty_neighbor_counts_one_brick(self):
        slot = {"id": "A", "bounds_m": [0.14, 0.21, 0.34, 0.31], "height_m": 0.08, "kind": "rectangle"}
        neighbor = {"id": "B", "bounds_m": [0.04, 0.21, 0.14, 0.31], "height_m": 0.08, "kind": "square"}
        xyz, tops = oblique_depth(slot["bounds_m"])
        for valid in (np.ones(tops.shape, dtype=bool), ~tops):
            measured, unassigned = observe_layout(xyz, valid, [slot, neighbor], 0.02, size_m=TRIAL_SIZE_M)
            self.assertEqual([result["id"] for result in measured if result["state"] == "placed"], ["A"])
            self.assertEqual(unassigned, [])

    def test_unassigned_rotated_top_crossing_boundary_keeps_its_full_pose(self):
        slot = {"id": "A", "bounds_m": [0, 0, 0.2, 0.1], "height_m": 0.08, "kind": "rectangle"}
        rows, cols = np.indices((100, 140))
        xy = np.stack((cols * 0.005, rows * 0.005), axis=-1)
        center = np.array([0.52, 0.20])
        angle = np.deg2rad(28)
        c, s = np.cos(angle), np.sin(angle)
        axes = np.array([[c, -s], [s, c]])
        top = (np.abs((xy - center) @ axes) <= [0.10, 0.05]).all(axis=-1)
        xyz = np.dstack((xy, top * 0.08))
        results, unassigned = observe_layout(xyz, np.ones(top.shape, dtype=bool), [slot], 0.02, size_m=TRIAL_SIZE_M)
        self.assertEqual(results[0]["state"], "empty")
        self.assertEqual(len(unassigned), 1)
        brick = unassigned[0]
        np.testing.assert_allclose(brick["center_xy_m"], center, atol=0.005)
        np.testing.assert_allclose(brick["size_xy_m"], [0.20, 0.10], atol=0.008)
        self.assertAlmostEqual(brick["yaw_deg"], 28, delta=2)

    def test_objects_wholly_outside_bed_are_ignored(self):
        slots = [{"id": "A", "bounds_m": [0.30, 0, 0.50, 0.10], "height_m": 0.08},
                 {"id": "B", "bounds_m": [0.30, 0.22, 0.50, 0.32], "height_m": 0.08}]
        rows, cols = np.indices((145, 145))
        x, y = cols * 0.005, rows * 0.005
        square = (x >= 0.512) & (x < 0.612) & (y < 0.10)
        # This top's axis-aligned bounding rectangle crosses the bed corner, but the top itself clears it.
        u, v = (y - x) / np.sqrt(2), (x + y - 1.10) / np.sqrt(2)
        diagonal = (np.abs(u) < 0.10) & (np.abs(v) < 0.05)
        obstacle = (x > 0.503) & (x < 0.65) & (y > 0.22) & (y < 0.35)
        xyz = np.stack((x, y, (square | diagonal) * 0.08 + obstacle * 0.17), axis=-1)
        results, unassigned = observe_layout(xyz, np.ones(x.shape, dtype=bool), slots, 0.02, size_m=TRIAL_SIZE_M)
        self.assertEqual([result["state"] for result in results], ["empty", "empty"])
        self.assertEqual(unassigned, [])

    def test_sides_outside_bed_cannot_fill_an_edge_slot(self):
        slot = {"id": "A", "bounds_m": [0.30, 0.21, 0.50, 0.31], "height_m": 0.08}
        box = [0.507, 0.21, 0.707, 0.31]
        xyz, tops = oblique_depth(box)
        bedding, _ = oblique_depth(box, height=0)
        baseline, _ = observe_layout(bedding, np.ones(tops.shape, dtype=bool), [slot], 0.02, size_m=TRIAL_SIZE_M)
        results, unassigned = observe_layout(xyz, ~tops, [slot], 0.02, size_m=TRIAL_SIZE_M)
        self.assertEqual(results, baseline)
        self.assertEqual(unassigned, [])

    def test_two_sides_of_a_loose_brick_are_shown_without_a_nearby_slot(self):
        slot = {"id": "A", "bounds_m": [0, 0, 0.2, 0.1], "height_m": 0.08, "kind": "rectangle"}
        xyz, tops = oblique_depth([0.14, 0.21, 0.34, 0.31])
        measured, unassigned = observe_layout(xyz, ~tops, [slot], 0.02, size_m=TRIAL_SIZE_M)
        self.assertNotEqual(measured[0]["state"], "placed")
        self.assertEqual(len(unassigned), 1)
        self.assertEqual(unassigned[0]["evidence"], "sides")
        np.testing.assert_allclose(unassigned[0]["center_xy_m"], [0.24, 0.26], atol=0.008)

    def test_sparse_top_can_calibrate_and_later_verify_with_two_sides(self):
        slot = {"id": "A", "bounds_m": [0.14, 0.21, 0.34, 0.31], "height_m": 0.08, "kind": "rectangle"}
        xyz, tops = oblique_depth(slot["bounds_m"])
        ys, xs = np.nonzero(tops)
        neighbors = np.argsort(np.linalg.norm(xyz[tops] - [0.24, 0.26, 0.08], axis=1))[:4]
        valid = ~tops
        valid[ys[neighbors], xs[neighbors]] = True
        best = neighbors[0]
        point = [float((xs[best] + 0.5) / xyz.shape[1]), float((ys[best] + 0.5) / xyz.shape[0])]
        with self.assertRaises(ValueError):
            calibrate_from_tops(xyz, valid, [(slot, point)], [1, 0, 0], 0.02,
                                plan={**self.plan, "slots": [slot]})

        workflow = CaptureWorkflow({**self.plan, "slots": [slot]}, {**self.settings, "bed_x_axis_xyz": [1, 0, 0]})
        frame = {"xyz": xyz, "amplitude": np.zeros(tops.shape), "confidence": (~valid).astype(np.uint8)}
        workflow.freeze(frame)
        workflow.calibrate(workflow.capture.id, references=[{"slot_id": "A", "point": point}])
        self.assertEqual(workflow.calibration.details["fit_method"], "Bedding and brick sides")
        self.assertEqual(workflow.calibration.details["bricks"][0]["side_faces"], 2)
        np.testing.assert_allclose(workflow.calibration.plane.heights([0.24, 0.26, 0]), 0, atol=0.003)

        workflow.freeze({**frame, "confidence": tops.astype(np.uint8)})
        workflow.evaluate(workflow.capture.id)
        report = workflow.capture.evaluation["slots"][0]
        self.assertEqual((report["state"], report["evidence"], report["side_faces"]), ("placed", "sides", 2))
        np.testing.assert_allclose(report["center_xy_m"], [0.24, 0.26], atol=0.008)
        json.dumps(workflow.summary(), allow_nan=False)

    def test_extended_vertical_faces_do_not_verify_a_brick(self):
        slot = {"id": "A", "bounds_m": [0.14, 0.21, 0.34, 0.31], "height_m": 0.08, "kind": "rectangle"}
        xyz, tops = oblique_depth([0.14, 0.21, 0.64, 0.61])
        results, unassigned = observe_layout(xyz, ~tops, [slot], 0.02, size_m=TRIAL_SIZE_M)
        result = results[0]
        self.assertNotEqual(result["state"], "placed")
        self.assertEqual(unassigned, [])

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

    def test_calibration_uses_all_four_selected_bricks_with_another_brick_visible(self):
        origins = [(0.02, 0.02), (0.36, 0.02), (0.02, 0.36), (0.36, 0.36), (0.20, 0.20)]
        slots = [{"id": str(i), "bounds_m": [x, y, x + 0.10, y + 0.10], "height_m": 0.08}
                 for i, (x, y) in enumerate(origins)]
        frame, clicks = self.wide_frame(slots)
        workflow = CaptureWorkflow({**self.plan, "slots": slots}, self.settings)
        workflow.freeze(frame)
        workflow.calibrate(workflow.capture.id, references=clicks[:4])
        calibration = workflow.calibration
        self.assertEqual(calibration.details["slot_ids"], [slot["id"] for slot in slots[:4]])
        self.assertLess(calibration.details["max_center_error_mm"], 15)
        self.assertAlmostEqual(float(calibration.plane.heights([2.0, 0.0, 0.0])), 0.0, delta=0.004)

    def test_calibration_uses_three_references_within_six_touching_bricks(self):
        slots = [{"id": str(row * 3 + col), "height_m": 0.08,
                  "bounds_m": [0.05 + col * 0.10, 0.06 + row * 0.10, 0.15 + col * 0.10, 0.16 + row * 0.10]}
                 for row in range(2) for col in range(3)]
        frame, clicks = self.wide_frame(slots)
        for with_bedding in (True, False):
            with self.subTest(with_bedding=with_bedding):
                workflow = CaptureWorkflow({**self.plan, "slots": slots}, self.settings)
                confidence = frame["confidence"] if with_bedding else (frame["xyz"][..., 0] > 1.96).astype(np.uint8)
                workflow.freeze({**frame, "confidence": confidence})
                workflow.calibrate(workflow.capture.id, references=[clicks[i] for i in (0, 2, 3)])
                details = workflow.calibration.details
                self.assertEqual(details["slot_ids"], ["0", "2", "3"])
                self.assertTrue(all(brick["size_mm"] is None for brick in details["bricks"]))
                self.assertEqual(details["bedding_samples"] > 16, with_bedding)
                self.assertAlmostEqual(float(workflow.calibration.plane.heights([2.0, 0.0, 0.0])), 0.0, delta=0.004)

    def test_three_consistent_clicks_on_a_table_do_not_register_the_plan(self):
        slots = [{"id": str(i), "height_m": 0.08, "bounds_m": [x, y, x + 0.1, y + 0.1]}
                 for i, (x, y) in enumerate(((0.05, 0.06), (0.25, 0.06), (0.05, 0.26)))]
        frame, _ = self.wide_frame([])
        clicks = []
        for slot in slots:
            x, y = np.array(slot["bounds_m"][:2]) + [1.0, 0.27]
            clicks.append({"slot_id": slot["id"], "point": [float((x + 1.103) / 3), float((1.447 - y) / 3)]})
        workflow = CaptureWorkflow({**self.plan, "slots": slots}, self.settings)
        workflow.freeze(frame)
        with self.assertRaisesRegex(ValueError, "extends beyond the planned laying zone"):
            workflow.calibrate(workflow.capture.id, references=clicks)

    def test_touching_reference_bricks_can_calibrate_but_a_single_outline_is_not_counted_twice(self):
        slots = [{"id": "A", "bounds_m": [0, 0, 0.1, 0.1], "height_m": 0.08},
                 {"id": "B", "bounds_m": [0.1, 0, 0.2, 0.1], "height_m": 0.08}]
        workflow = CaptureWorkflow({**self.plan, "slots": slots}, self.settings)
        frame, clicks = self.wide_frame(slots)
        workflow.freeze(frame)
        workflow.calibrate(workflow.capture.id, references=clicks)
        self.assertEqual([brick["size_mm"] for brick in workflow.calibration.details["bricks"]], [None, None])
        workflow.evaluate(workflow.capture.id)
        self.assertEqual(workflow.capture.evaluation["placed_count"], 0)
        loose = workflow.capture.evaluation["unassigned_bricks"]
        self.assertEqual([brick["brick_type"] for brick in loose], ["long"])

    def test_registered_rgb_seam_separates_touching_squares_with_depth_support(self):
        slots = [{"id": "A", "height_m": 0.08, "bounds_m": [0, 0, 0.10, 0.10]},
                 {"id": "B", "height_m": 0.08, "bounds_m": [0.10, 0, 0.20, 0.10]}]
        plan = {"size_m": TRIAL_SIZE_M, "slots": slots}
        image = np.full((256, 256, 3), 35, dtype=np.uint8)
        image[40:80, 40:120] = 145

        def project(points):
            np.testing.assert_allclose(points[:, 2], 0.08)
            return 40 + 400 * points[:, :2]

        geometry = SimpleNamespace(image_size_px=(256, 256), project=project)
        pose = np.eye(3), np.zeros(3)
        self.assertEqual(outlined_slots(image, geometry, pose, plan), set())
        image[40:80, 80:120] = 220
        outlines = outlined_slots(image, geometry, pose, plan)
        self.assertEqual(outlines, {"A", "B"})

        rows, cols = np.indices((70, 85))
        x, y = cols * 0.004 - 0.04, rows * 0.004 - 0.04
        top = (x >= 0) & (x < 0.20) & (y >= 0) & (y < 0.10)
        xyz = np.stack((x, y, top * 0.08), axis=-1)
        valid = np.ones(top.shape, dtype=bool)
        depth, loose = observe_layout(xyz, valid, slots, 0.02, size_m=TRIAL_SIZE_M)
        self.assertTrue(all(slot["state"] != "placed" for slot in depth))
        self.assertEqual([brick["brick_type"] for brick in loose], ["long"])
        assisted, loose = observe_layout(xyz, valid, slots, 0.02, size_m=TRIAL_SIZE_M, rgb_outlines=outlines)
        self.assertEqual([(slot["state"], slot.get("evidence")) for slot in assisted], [("placed", "shared_rgb")] * 2)
        self.assertEqual(loose, [])

        xyz[..., 2] = 0
        empty, _ = observe_layout(xyz, valid, slots, 0.02, size_m=TRIAL_SIZE_M, rgb_outlines=outlines)
        self.assertEqual([slot["state"] for slot in empty], ["empty", "empty"])

    def test_evaluate_latest_counts_the_second_brick_without_another_plane_match(self):
        args = SimpleNamespace(mode="demo", camera_port="port1", rgb_port="off", interval=0.5)
        monitor = Monitor(args, self.plan, self.settings)
        monitor.workflow = self.workflow
        self.workflow.freeze(demo_frame(self.plan, self.settings, {self.slot}))
        capture_id = self.workflow.capture.id
        result = monitor.capture_action("detect", capture_id)["capture"]
        self.assertEqual(result["preview_views"], ["depth"])
        self.assertEqual(result["planes"]["depth_roi"], self.settings["bed_roi"])
        self.assertEqual(result["planes"]["source"], "Local depth region")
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
