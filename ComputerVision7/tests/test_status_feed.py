from types import SimpleNamespace
import unittest

from wba.status_feed import pickup_status


def capture(result, source="live"):
    return SimpleNamespace(id="c0001", frame=SimpleNamespace(source=source, timestamp=1800),
                           captured_at=1801, selected=0, result=result)


class PickupStatusTests(unittest.TestCase):
    def test_latest_capture_waits_for_a_calculated_result(self):
        self.assertEqual(pickup_status(None, "base_link")["state"], "awaiting_capture")
        self.assertEqual(pickup_status(capture(None), "base_link")["state"], "awaiting_correction")

    def test_base_delta_has_units_frame_and_capture_time(self):
        result = {"correction": {"delta_base": {"translation_mm": [1, 2, 3], "rotation_vector_deg": [0, 0, 12]},
                                 "suitable": True}}
        live = pickup_status(capture(result), "base_link")
        self.assertEqual(live["state"], "ready")
        self.assertEqual(live["measured_at"], "1970-01-01T00:30:00+00:00")
        self.assertEqual(live["base_delta"]["frame_id"], "base_link")
        self.assertEqual(live["base_delta"]["translation_mm"], [1, 2, 3])
        self.assertEqual(live["base_delta"]["rotation_vector_deg"], [0, 0, 12])
        self.assertEqual(pickup_status(capture(result, "simulated"), "base_link")["state"], "review")
        result["correction"]["delta_base"]["translation_mm"] = [1, None, 3]
        self.assertIsNone(pickup_status(capture(result), "base_link")["base_delta"])

    def test_relative_alignment_remains_available_on_base_refusal(self):
        stage = {"stage": "2_rotate_xy", "relative_flange_move": {"translation_mm": [6, 7, 0], "rpy_deg": [0, 0, 8]},
                 "moveit_relative_flange_goal": {"header": {"frame_id": "link_6"}}, "ok_to_review": True}
        result = {"refused": ["Enter a flange pose"], "camera_only": {"stages": [stage]}}
        status = pickup_status(capture(result), "base_link")
        self.assertEqual(status["state"], "ready")
        self.assertIsNone(status["base_delta"])
        self.assertEqual(status["base_refused"], ["Enter a flange pose"])
        self.assertEqual(status["relative_alignment"]["stages"][0]["frame_id"], "link_6")
        result["camera_only"]["flags"] = ["Check tool tilt"]
        self.assertEqual(pickup_status(capture(result), "base_link")["state"], "review")

    def test_new_capture_and_source_change_withdraw_previous_correction(self):
        from wba import config, server

        settings = config.load_settings()
        settings["fusion"]["enabled"] = False
        app = server.App(settings, "sim")
        first = app.capture()
        first.result = {"correction": {"delta_base": {"translation_mm": [1, 2, 3], "rotation_vector_deg": [0, 0, 8]}}}
        self.assertEqual(app.pickup_status()["state"], "review")
        second = app.capture()
        self.assertEqual(app.pickup_status()["capture_id"], second.id)
        self.assertIsNone(app.pickup_status()["base_delta"])
        app.set_source("sim")
        self.assertEqual(app.pickup_status()["state"], "awaiting_capture")
