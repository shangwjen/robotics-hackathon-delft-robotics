import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import cv2
import numpy as np


class PipelineTest(unittest.TestCase):
    def test_replay_matches_and_loses_a_target_independently_for_each_detector(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            photos = root / "photos"
            photos.mkdir()
            for name, offset in [("01", 0), ("02", 0), ("03", 24), ("04", None)]:
                image = np.full((600, 800, 3), 30, dtype=np.uint8)
                if offset is not None:
                    cv2.rectangle(image, (150 + offset, 50), (349 + offset, 149), (175, 175, 175), -1)
                self.assertTrue(cv2.imwrite(str(photos / f"{name}.png"), image))
            calibration = root / "calibration.json"
            calibration.write_text(json.dumps({
                "frame_id": "brick_layout",
                "image_size_px": [800, 600],
                "brick_top_z_m": 0.08,
                "image_points_px": [[25, 25], [750, 25], [750, 550], [25, 550]],
                "top_plane_points_xy_m": [[-0.025, -0.025], [0.7, -0.025], [0.7, 0.5], [-0.025, 0.5]],
            }), encoding="utf-8")
            labels = root / "labels.json"
            labels.write_text(json.dumps({
                "01.png": ["R00C01"], "02.png": ["R00C01"], "03.png": [], "04.png": [],
            }), encoding="utf-8")
            output = root / "run"
            result = subprocess.run([
                sys.executable, "-m", "brick_vision", str(photos), "--output", str(output),
                "--detector", "gray", "--detector", "edges", "--calibration", str(calibration),
                "--labels", str(labels), "--confirmations", "2",
            ], cwd=Path(__file__).resolve().parents[1], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr)
            summary = json.loads((output / "summary.json").read_text(encoding="utf-8"))
            for model, details in summary["models"].items():
                frames = details["frames"]
                self.assertEqual([frame["verified_slots"] for frame in frames], [0, 1, 0, 0], details)
                self.assertEqual(details["evaluation"]["precision"], 1)
                self.assertEqual(details["evaluation"]["recall"], 1)
                report = json.loads((output / model / frames[2]["report"]).read_text(encoding="utf-8"))
                self.assertEqual(report["progress"]["misaligned_slot_ids"], ["R00C01"])
                self.assertAlmostEqual(report["slots"]["R00C01"]["center_error_m"], 0.024, delta=0.003)


if __name__ == "__main__":
    unittest.main()
