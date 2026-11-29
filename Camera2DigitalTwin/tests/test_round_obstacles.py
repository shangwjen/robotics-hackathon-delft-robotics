import unittest

import numpy as np

from camera2digitaltwin.bed import BedPlane
from camera2digitaltwin.round_obstacles import find_round_obstacles
from camera2digitaltwin.slot_observation import observe_layout
from camera2digitaltwin.workflow import Calibration, Capture, CaptureWorkflow


SLOTS = [{"id": ident, "bounds_m": bounds, "height_m": 0.08} for ident, bounds in (
    ("A", [0.02, 0.04, 0.12, 0.14]), ("B", [0.16, 0.04, 0.36, 0.14]),
    ("C", [0.18, 0.21, 0.28, 0.31]), ("D", [0.28, 0.21, 0.38, 0.31]),
    ("E", [0.38, 0.38, 0.48, 0.48]),
)]
SIZE = (0.50, 0.50)
PLAN = {"revision": "test", "frame_id": "trial_bed", "slots": SLOTS, "size_m": SIZE}


def depth_scene():
    rows, cols = np.indices((125, 125))
    x, y = (cols + 0.5) * 0.004, (rows + 0.5) * 0.004
    bricks = np.zeros(x.shape, dtype=bool)
    for slot in SLOTS[:2]:
        x0, y0, x1, y1 = slot["bounds_m"]
        bricks |= (x >= x0) & (x < x1) & (y >= y0) & (y < y1)
    disk = np.hypot(x - 0.28, y - 0.26) <= 0.052
    return np.stack((x, y, np.where(bricks | disk, 0.08, 0.0)), axis=-1), bricks, disk


class RoundObstacleTests(unittest.TestCase):
    def test_brick_height_circle_is_separate_from_square_and_long_bricks(self):
        xyz, bricks, disk = depth_scene()
        valid = np.ones(disk.shape, dtype=bool)
        obstacles, pixels = find_round_obstacles(xyz, valid, SLOTS, SIZE, 0.02)
        self.assertEqual([(item["kind"], item["slot_ids"]) for item in obstacles], [("raised", ["C", "D"])])
        np.testing.assert_array_equal(pixels, disk)
        self.assertFalse((pixels & bricks).any())

        observed, loose = observe_layout(xyz, valid & ~pixels, SLOTS, 0.02, size_m=SIZE)
        self.assertEqual([item["id"] for item in observed if item["state"] == "placed"], ["A", "B"])
        self.assertEqual(loose, [])

    def test_coarse_round_opening_crosses_bed_edge_but_outside_opening_is_ignored(self):
        rows, cols = np.indices((172, 224))
        x, y = cols * (3 / 224) - 1.2, rows * (3 / 172) - 1.2
        slot = [{"id": "edge", "bounds_m": [0, 0.20, 0.10, 0.30], "height_m": 0.08}]
        grid = np.ones(x.shape, dtype=bool)
        u, v = (x - 0.05 + y - 0.25) / np.sqrt(2), (y - 0.25 - (x - 0.05)) / np.sqrt(2)
        square = (np.abs(u) < 0.05) & (np.abs(v) < 0.05)
        outside = np.hypot(x + 0.105, y - 0.25) < 0.09
        xyz = np.stack((x, y, np.where(outside, -0.10, square * 0.08)), axis=-1)
        self.assertEqual(find_round_obstacles(xyz, grid, slot, SIZE, 0.02)[0], [])

        crossing = np.hypot(x + 0.015, y - 0.25) < 0.09
        xyz[..., 2] = np.where(crossing, -0.10, 0.0)
        circles, _ = find_round_obstacles(xyz, grid, slot, SIZE, 0.02)
        self.assertEqual([(item["kind"], item["slot_ids"]) for item in circles], [("opening", ["edge"])])

    def test_confirmed_circle_skips_slots_and_preserves_brick_observations(self):
        xyz, _, _ = depth_scene()
        shape = xyz.shape[:2]
        frame = {"xyz": xyz, "amplitude": np.ones(shape), "confidence": np.zeros(shape, dtype=np.uint8)}
        workflow = CaptureWorkflow(PLAN, {"height_tolerance_m": 0.02})
        plane = BedPlane(np.zeros(3), np.array([0, 0, 1]), 0, 1)
        workflow.calibration = Calibration(plane, None, np.eye(3), np.zeros(3), {}, depth_shape=shape)
        workflow.capture = Capture(1, "test", frame, {}, {})
        workflow.evaluate(1)
        report = workflow.capture.evaluation
        obstacle = report["round_obstacles"][0]
        self.assertEqual(workflow.scheduler.placement_status()["state"], "review")
        with self.assertRaises(LookupError):
            workflow.set_round_obstacle(obstacle["id"], 2, True)
        workflow.set_round_obstacle(obstacle["id"], 1, True)
        self.assertIs(report, workflow.capture.evaluation)
        self.assertEqual(workflow.summary()["round_obstacles"]["pending"], [])
        self.assertEqual(workflow.scheduler.placement_status()["slot_id"], "E")
        status_by_id = {slot["id"]: slot["status"] for slot in workflow.scheduler.summary()["slots"]}
        self.assertEqual([status_by_id[slot_id] for slot_id in ("C", "D")], ["manual_placing_needed"] * 2)

        workflow.capture = Capture(2, "test", frame, {}, {})
        workflow.evaluate(2)
        self.assertEqual(workflow.summary()["round_obstacles"]["pending"], [])
        workflow.set_round_obstacle(obstacle["id"], None, False)
        self.assertEqual(workflow.scheduler.placement_status()["state"], "awaiting_evaluation")
        self.assertEqual(len(workflow.summary()["round_obstacles"]["pending"]), 1)
        workflow.reset_session()
        self.assertEqual(workflow.summary()["round_obstacles"], {"pending": [], "confirmed": []})
