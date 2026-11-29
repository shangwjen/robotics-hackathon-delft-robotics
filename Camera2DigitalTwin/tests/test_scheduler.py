import unittest

from camera2digitaltwin.scheduler import SlotScheduler


PLAN = {
    "revision": "test", "frame_id": "trial_bed",
    "slots": [{"id": "A", "bounds_m": [0, 0, 0.2, 0.1], "kind": "rectangle", "height_m": 0.08},
              {"id": "B", "bounds_m": [0.2, 0, 0.3, 0.1], "kind": "square", "height_m": 0.08}],
}


def observations(first="empty", second="empty"):
    return [{"id": "A", "state": first}, {"id": "B", "state": second}]


class SchedulerTests(unittest.TestCase):
    def setUp(self):
        self.scheduler = SlotScheduler(PLAN)

    def test_placement_status_reads_a_checked_target_without_claiming_a_job(self):
        scheduler = self.scheduler
        self.assertIsNone(scheduler.placement_status()["target"])
        scheduler.observe(1, 10, observations(first="blocked"))
        self.assertEqual(scheduler.placement_status()["state"], "review")
        self.assertIsNone(scheduler.placement_status()["target"])
        scheduler.observe(2, 11, observations(first="placed"))
        status = scheduler.placement_status()
        self.assertEqual((status["state"], status["slot_id"], status["frame_id"]), ("ready", "B", "trial_bed"))
        self.assertEqual(status["target"]["bottom_center_m"], [0.25, 0.05, 0])
        self.assertIsNone(scheduler.job)
        scheduler.invalidate_check()
        self.assertIsNone(scheduler.placement_status()["target"])

    def test_checked_slots_queue_pick_with_type_pose_and_no_quality_score(self):
        scheduler = self.scheduler
        self.assertIsNone(scheduler.summary()["next_command"])
        scheduler.observe(1, 10, observations())
        summary = scheduler.summary()
        self.assertEqual([slot["status"] for slot in summary["slots"]], ["next_up", "empty"])
        self.assertIsNone(summary["slots"][0]["positioning_quality_score"])
        self.assertEqual(summary["next_command"]["brick_type"], "long")
        self.assertEqual(summary["next_command"]["target"],
                         {"bottom_center_m": [0.1, 0.05, 0.0], "yaw_deg": 0, "pitch_deg": 0, "roll_deg": 0})
        scheduler.invalidate_check()
        self.assertIsNone(scheduler.summary()["next_command"])
        self.assertIsNone(scheduler.claim("demo"))

    def test_pick_and_place_wait_for_new_depth_before_advancing(self):
        scheduler = self.scheduler
        scheduler.observe(1, 10, observations())
        scheduler.set_running(True)
        pick = scheduler.claim("demo")
        self.assertEqual(pick["action"], "pick")
        self.assertEqual(scheduler.claim("demo"), pick)
        self.assertIsNone(scheduler.claim("other"))
        scheduler.report("demo", pick["command_id"], "started", 1, 10)
        self.assertEqual([slot["status"] for slot in scheduler.summary()["slots"]], ["in_transit", "next_up"])
        scheduler.observe(2, 11, observations(first="placed"))
        self.assertEqual(scheduler.slots["A"].status, "in_transit")
        scheduler.report("demo", pick["command_id"], "succeeded", 2, 11)
        scheduler.report("demo", pick["command_id"], "succeeded", 2, 11)
        self.assertIsNone(scheduler.claim("demo"))
        scheduler.observe(3, 12, observations())
        place = scheduler.claim("demo")
        self.assertEqual((place["action"], place["job_id"]), ("place", pick["job_id"]))
        scheduler.report("demo", place["command_id"], "started", 3, 12)
        scheduler.report("demo", place["command_id"], "succeeded", 3, 12)
        scheduler.observe(4, 12, observations(first="placed"))
        self.assertEqual(scheduler.slots["A"].status, "in_transit")
        self.assertIsNone(scheduler.claim("demo"))
        scheduler.observe(5, 13, observations(first="placed"))
        self.assertEqual(scheduler.slots["A"].status, "placed")
        self.assertEqual(scheduler.summary()["next_command"]["slot_id"], "B")

    def test_checked_obstructions_stop_sequence_and_corrections_update_progress(self):
        scheduler = self.scheduler
        for capture_id, state in enumerate(("blocked", "misplaced", "unknown"), start=1):
            scheduler.observe(capture_id, capture_id, observations(first=state))
            self.assertIsNone(scheduler.summary()["next_command"])
        self.assertEqual(scheduler.slots["A"].status, "misplaced")
        scheduler.observe(4, 4, observations(first="placed"))
        self.assertEqual(scheduler.summary()["next_command"]["slot_id"], "B")

    def test_reported_placement_in_empty_slot_needs_correction(self):
        scheduler = self.scheduler
        scheduler.observe(1, 10, observations())
        for _ in range(4):
            scheduler.simulate_step(1, 10)
        scheduler.observe(2, 11, observations())
        self.assertEqual(scheduler.slots["A"].status, "misplaced")
        self.assertIsNone(scheduler.summary()["next_command"])
        self.assertIsNotNone(scheduler.summary()["error"])
