import io
import json
import threading
import unittest
from http import HTTPStatus
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np

from brick_vision.bench import BenchBusy
from brick_vision.web_ui import BENCH_JOBS, CameraHandler, FrameHub


class FrameGrabber:
    """Deliver SDK-like packets and then wait while the test reads the hub."""

    def __init__(self, packets):
        self.packets = iter(packets)
        self.ready = threading.Event()
        self.release = threading.Event()

    def wait_for_frame(self):
        return self

    def wait_for(self, _timeout_ms):
        packet = next(self.packets, None)
        if packet is not None:
            return True, packet
        self.ready.set()
        self.release.wait(2)
        return False, None


class FrameHubTest(unittest.TestCase):
    def setUp(self):
        self.hub = FrameHub("127.0.0.1", 100)
        self.addCleanup(self.hub.stop)

    def publish(self, kind, values):
        port = SimpleNamespace(port="port0", type=kind, pcic_port=50010)
        buffer_id = SimpleNamespace(
            XYZ=1, RADIAL_DISTANCE_IMAGE=2, NORM_AMPLITUDE_IMAGE=3,
            CONFIDENCE_IMAGE=4, JPEG_IMAGE=5,
        )
        grabber = FrameGrabber([Mock(get_buffer=Mock(return_value=value)) for value in values])
        worker = threading.Thread(target=self.hub._receive, args=(port, grabber, buffer_id),
                                  daemon=True)
        worker.start()
        self.addCleanup(worker.join, 1)
        self.addCleanup(grabber.release.set)
        self.addCleanup(self.hub.stop)
        self.assertTrue(grabber.ready.wait(2), "Frame receiver did not publish the packets")

    def test_bench_and_preview_share_the_same_fresh_3d_frames(self):
        raw = [np.array([index]) for index in range(3)]
        self.publish("3D", raw)

        batch = list(self.hub.bench_frames("port0", count=2, after_sequence=1, timeout_s=0))
        self.assertEqual([sequence for sequence, _ in batch], [2, 3])
        xyz = batch[-1][1]["arrays"]["xyz"]
        preview = self.hub.snapshot("port0")
        self.assertIs(preview["arrays"]["xyz"], xyz)
        self.assertIsNot(xyz, raw[-1])
        self.assertFalse(xyz.flags.writeable)
        batch[-1][1]["arrays"].clear()
        np.testing.assert_array_equal(self.hub.snapshot("port0")["arrays"]["xyz"], raw[-1])

    def test_2d_frames_remain_available_for_preview_but_not_the_bench(self):
        self.publish("2D", [np.array([42])])
        self.assertEqual(self.hub.snapshot("port0")["kind"], "2D")
        with self.assertRaises(ValueError):
            list(self.hub.bench_frames("port0", count=1, after_sequence=0, timeout_s=0))

    def test_missing_frame_and_shutdown_have_distinct_errors(self):
        with self.assertRaisesRegex(TimeoutError, r"port0: received 0/1"):
            list(self.hub.bench_frames("port0", count=1, after_sequence=0, timeout_s=0))
        self.hub.stop()
        with self.assertRaisesRegex(RuntimeError, "camera service is stopping"):
            list(self.hub.bench_frames("port0", count=1, after_sequence=0, timeout_s=0))


class MemoryConnection:
    def __init__(self, request):
        self.input = io.BytesIO(request)
        self.output = bytearray()

    def makefile(self, _mode, _buffering):
        return self.input

    def sendall(self, data):
        self.output.extend(data)

    def settimeout(self, _timeout):
        pass


class SilentHandler(CameraHandler):
    def log_message(self, *_args):
        pass


class CameraHandlerTest(unittest.TestCase):
    def setUp(self):
        self.hub = Mock()
        self.bench = Mock()

    def request(self, method, path, body=None, origin=None):
        headers = [f"{method} {path} HTTP/1.0", "Host: 127.0.0.1:8080"]
        if origin:
            headers.append(f"Origin: {origin}")
        payload = b""
        if body is not None:
            payload = json.dumps(body).encode()
            headers.extend(["Content-Type: application/json", f"Content-Length: {len(payload)}"])
        request = "\r\n".join(headers).encode() + b"\r\n\r\n" + payload
        conn = MemoryConnection(request)
        SilentHandler(conn, ("127.0.0.1", 0), None, hub=self.hub, bench=self.bench)
        header, response = bytes(conn.output).split(b"\r\n\r\n", 1)
        return int(header.split(b" ", 2)[1]), json.loads(response) if response else None

    def test_start_test_and_fetch_its_preview(self):
        job_id = "1" * 32
        job = {"id": job_id, "test": "selftest"}
        self.bench.start.return_value = job
        self.assertEqual(self.request("POST", BENCH_JOBS, {"test": "selftest"},
                                      origin="http://127.0.0.1:8080"), (HTTPStatus.ACCEPTED, job))
        self.bench.start.assert_called_once_with({"test": "selftest"})

        preview = {"port": "simulation", "point_count": 10}
        self.bench.preview.return_value = preview
        self.assertEqual(self.request("GET", f"{BENCH_JOBS}/{job_id}/preview?port=simulation"),
                         (HTTPStatus.OK, preview))
        self.bench.preview.assert_called_once_with(job_id, "simulation")

    def test_start_rejects_cross_origin_requests(self):
        status, _ = self.request("POST", BENCH_JOBS, {"test": "selftest"},
                                 origin="http://localhost:9000")
        self.assertEqual(status, HTTPStatus.FORBIDDEN)
        self.bench.start.assert_not_called()

    def test_start_reports_an_already_running_test(self):
        self.bench.start.side_effect = BenchBusy("a test is already running")
        self.assertEqual(self.request("POST", BENCH_JOBS, {"test": "selftest"}),
                         (HTTPStatus.CONFLICT, {"error": "a test is already running"}))

    def test_unchanged_live_frame_requires_no_encoding_or_json(self):
        self.hub.snapshot.return_value = {"sequence": 21}
        self.assertEqual(self.request("GET", "/api/frame?port=port0&after=21"),
                         (HTTPStatus.NO_CONTENT, None))


if __name__ == "__main__":
    unittest.main()
