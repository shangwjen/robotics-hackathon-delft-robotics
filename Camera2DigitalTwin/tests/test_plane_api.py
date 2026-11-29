import base64
import io
import json
import os
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from camera2digitaltwin.plane_api import OpenAIPlaneLocator, bedding_roi


def replies(region):
    return {"output": [{"type": "message", "content": [
        {"type": "output_text", "text": json.dumps(region)}
    ]}]}


class PlaneApiTests(unittest.TestCase):
    def setUp(self):
        shape = (48, 48)
        self.frame = {"xyz": np.ones((*shape, 3)), "amplitude": np.full(shape, 100, dtype=np.uint16),
                      "confidence": np.zeros(shape, dtype=np.uint8), "distance": np.full(shape, 1.2)}
        self.frame["confidence"][8:12, 8:12] = 1
        ok, self.frame["rgb_jpeg"] = cv2.imencode(".jpg", np.full((*shape, 3), 180, dtype=np.uint8))
        self.assertTrue(ok)
        self.roi = {"found": True, "left": 0.15, "top": 0.25, "right": 0.85, "bottom": 0.95}
        with patch.dict(os.environ, {"OPENAI_MODEL": ""}):
            self.locator = OpenAIPlaneLocator()
        self.locator.key = "test-key"

    def test_request_uses_the_captured_rgb_and_depth(self):
        with patch("camera2digitaltwin.plane_api.urlopen",
                   return_value=io.BytesIO(json.dumps(replies(self.roi)).encode())) as post:
            self.assertEqual(self.locator.find_roi(self.frame, [0.3, 0, 1, 1]), (0.3, 0.25, 0.85, 0.95))
        request = post.call_args.args[0]
        self.assertEqual(request.full_url, "https://api.openai.com/v1/responses")
        body = json.loads(request.data)
        self.assertFalse(body["store"])
        self.assertEqual(body["model"], "gpt-6.2-astra")
        self.assertEqual(body["reasoning"], {"effort": "low"})
        description, *images = body["input"][0]["content"]
        grid = json.loads(description["text"].splitlines()[-1])["median_range_m"]
        self.assertIsNone(grid[2][2])
        self.assertEqual(grid[-1][-1], 1.2)
        self.assertEqual(len(images), 2)
        decoded = []
        for item in images:
            encoded = item["image_url"].removeprefix("data:image/png;base64,")
            decoded.append(cv2.imdecode(np.frombuffer(base64.b64decode(encoded), dtype=np.uint8), cv2.IMREAD_COLOR))
        rgb, depth = decoded
        np.testing.assert_array_equal(rgb, cv2.imdecode(self.frame["rgb_jpeg"], cv2.IMREAD_COLOR))
        self.assertEqual(depth[10, 10].sum(), 0)
        self.assertGreater(depth[47, 47].sum(), 0)

    def test_missing_capture_view_is_rejected_before_request(self):
        del self.frame["rgb_jpeg"]
        with patch("camera2digitaltwin.plane_api.urlopen") as post:
            with self.assertRaisesRegex(ValueError, "captured RGB"):
                self.locator.find_roi(self.frame, [0, 0, 1, 1])
            post.assert_not_called()

    def test_missing_or_invalid_bedding_region_is_rejected(self):
        with self.assertRaisesRegex(ValueError, "did not return"):
            bedding_roi({"output": []}, [0, 0, 1, 1])
        with self.assertRaisesRegex(ValueError, "could not identify"):
            bedding_roi(replies({**self.roi, "found": False}), [0, 0, 1, 1])
        with self.assertRaisesRegex(ValueError, "empty bedding region"):
            bedding_roi(replies({**self.roi, "bottom": 0.1}), [0, 0, 1, 1])
