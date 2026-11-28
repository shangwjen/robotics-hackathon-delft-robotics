"""Serve live ifm O3R images and point clouds to a dependency-free web UI."""

import argparse
import base64
from collections import defaultdict, deque
from datetime import datetime, timezone
from functools import partial
from http import HTTPStatus
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import re
import signal
import threading
import time
from urllib.parse import parse_qs, urlparse

import cv2
import numpy as np

from .ifm3d_camera import connect, ifm_api


WEB_ROOT = Path(__file__).with_name("web")
PROJECT_ROOT = Path(__file__).resolve().parents[1]
BENCH_JOBS = "/api/bench/jobs"
BENCH_JOB_ROUTE = re.compile(r"/api/bench/jobs/([0-9a-f]{32})(/preview)?")


def frame_arrays(frame, kind, buffer_id):
    if kind == "3D":
        return {
            "xyz": np.array(frame.get_buffer(buffer_id.XYZ), copy=True),
            "distance": np.array(frame.get_buffer(buffer_id.RADIAL_DISTANCE_IMAGE), copy=True),
            "amplitude": np.array(frame.get_buffer(buffer_id.NORM_AMPLITUDE_IMAGE), copy=True),
            "confidence": np.array(frame.get_buffer(buffer_id.CONFIDENCE_IMAGE), copy=True),
        }
    return {"jpeg": np.array(frame.get_buffer(buffer_id.JPEG_IMAGE), copy=True)}


def schema(kind, buffer_id):
    if kind == "3D":
        return [buffer_id.XYZ, buffer_id.RADIAL_DISTANCE_IMAGE,
                buffer_id.NORM_AMPLITUDE_IMAGE, buffer_id.CONFIDENCE_IMAGE]
    return [buffer_id.JPEG_IMAGE]


class FrameHub:
    def __init__(self, ip, timeout_ms):
        self.ip = ip
        self.timeout_ms = timeout_ms
        self.lock = threading.Lock()
        self.frame_ready = threading.Condition(self.lock)
        self.stop_event = threading.Event()
        self.frames = {}
        self.recent_3d = defaultdict(lambda: deque(maxlen=8))
        self.errors = {}
        self.grabbers = []
        self.threads = []
        self.connection_thread = None
        self.connection_error = None
        self.o3r = None
        self.device_type = None
        self.firmware = None
        self.ports = []

    def start(self):
        self.connection_thread = threading.Thread(
            target=self._connect_until_ready,
            name="ifm-connect",
            daemon=True,
        )
        self.connection_thread.start()

    def _connect_until_ready(self):
        while not self.stop_event.is_set():
            try:
                self._connect_once()
                return
            except Exception as error:
                with self.lock:
                    self.connection_error = str(error)
                if self.stop_event.wait(5):
                    return

    def _connect_once(self):
        o3r = connect(self.ip, self.timeout_ms / 1000)
        _, FrameGrabber, buffer_id = ifm_api()
        ports = [port for port in o3r.ports() if port.type in ("2D", "3D")]
        if not ports:
            raise RuntimeError("the OVP reports no connected 2D or 3D camera ports")
        device_type = o3r.device_type()
        firmware = str(o3r.firmware_version())
        with self.lock:
            self.o3r = o3r
            self.device_type = device_type
            self.firmware = firmware
            self.ports = ports
            self.connection_error = None
        for port in ports:
            if self.stop_event.is_set():
                return
            try:
                grabber = FrameGrabber(cam=o3r, pcic_port=port.pcic_port)
                grabber.start(schema(port.type, buffer_id))
                thread = threading.Thread(
                    target=self._receive,
                    args=(port, grabber, buffer_id),
                    name=f"ifm-{port.port}",
                    daemon=True,
                )
                self.grabbers.append(grabber)
                self.threads.append(thread)
                thread.start()
            except Exception as error:
                with self.lock:
                    self.errors[port.port] = f"could not start stream: {error}"

    def _receive(self, port, grabber, buffer_id):
        while not self.stop_event.is_set():
            try:
                ok, frame = grabber.wait_for_frame().wait_for(self.timeout_ms)
                if not ok:
                    raise TimeoutError(f"no frame received in {self.timeout_ms} ms")
                received_ns = time.time_ns()
                arrays = frame_arrays(frame, port.type, buffer_id)
                for array in arrays.values():
                    array.setflags(write=False)
                with self.frame_ready:
                    previous = self.frames.get(port.port)
                    interval = ((received_ns - previous["received_ns"]) / 1e9
                                if previous is not None else None)
                    snapshot = {
                        "kind": port.type,
                        "pcic_port": port.pcic_port,
                        "received_ns": received_ns,
                        "sequence": previous["sequence"] + 1 if previous is not None else 1,
                        "fps": 1 / interval if interval and interval > 0 else None,
                        "arrays": arrays,
                    }
                    self.frames[port.port] = snapshot
                    self.errors.pop(port.port, None)
                    if port.type == "3D":
                        self.recent_3d[port.port].append(snapshot)
                        self.frame_ready.notify_all()
            except Exception as error:
                with self.lock:
                    self.errors[port.port] = str(error)
                if self.stop_event.wait(0.5):
                    return

    def stop(self):
        self.stop_event.set()
        with self.frame_ready:
            self.frame_ready.notify_all()
        if self.connection_thread is not None:
            self.connection_thread.join(timeout=2)
        for grabber in self.grabbers:
            try:
                grabber.stop().wait()
            except Exception:
                pass
        for thread in self.threads:
            thread.join(timeout=2)

    def status(self):
        now = time.time_ns()
        with self.lock:
            streams = []
            for port in self.ports:
                frame = self.frames.get(port.port)
                streams.append({
                    "port": port.port,
                    "kind": port.type,
                    "pcic_port": port.pcic_port,
                    "sequence": frame["sequence"] if frame else 0,
                    "fps": frame["fps"] if frame else None,
                    "age_ms": (now - frame["received_ns"]) / 1e6 if frame else None,
                    "error": self.errors.get(port.port),
                })
            connected = self.o3r is not None
            connection_error = self.connection_error
            device_type = self.device_type
            firmware = self.firmware
        return {
            "ip": self.ip,
            "connected": connected,
            "connection_error": connection_error,
            "device_type": str(device_type) if device_type is not None else None,
            "firmware": firmware,
            "streams": streams,
        }

    def snapshot(self, port_name):
        with self.lock:
            frame = self.frames.get(port_name)
            if frame is None:
                return None
            return {**frame, "arrays": dict(frame["arrays"])}

    def bench_frames(self, port, count, after_sequence, timeout_s):
        """Yield distinct raw frames from the live stream after the start of a test."""
        sequence = after_sequence
        received = 0
        while received < count:
            with self.frame_ready:
                ready = self.frame_ready.wait_for(
                    lambda: self.stop_event.is_set()
                    or (port in self.frames and self.frames[port]["sequence"] > sequence),
                    timeout=timeout_s,
                )
                if self.stop_event.is_set():
                    raise RuntimeError("camera service is stopping")
                if not ready:
                    detail = self.errors.get(port) or "check that the 3D head is in RUN state"
                    raise TimeoutError(f"{port}: received {received}/{count} new frames. {detail}")
                batch = [frame for frame in self.recent_3d.get(port, ())
                         if frame["sequence"] > sequence]
                if not batch:
                    raise ValueError(f"{port} is not a 3D stream")
            for frame in batch:
                if received and frame["sequence"] != sequence + 1:
                    raise RuntimeError(
                        f"{port}: the live stream skipped frames during collection "
                        f"({sequence} to {frame['sequence']})"
                    )
                sequence = frame["sequence"]
                received += 1
                yield sequence, {**frame, "arrays": dict(frame["arrays"])}
                if received == count:
                    return


def image_jpeg(array, color=False, mask=None):
    image = np.squeeze(array)
    if image.ndim != 2:
        raise ValueError(f"expected a single-channel image, got shape {image.shape}")
    finite = np.isfinite(image)
    usable = finite & mask if mask is not None else finite
    values = image[usable]
    normalized = np.zeros(image.shape, dtype=np.uint8)
    if values.size:
        lower, upper = np.percentile(values, (2, 98))
        if upper <= lower:
            upper = lower + 1
        normalized[usable] = np.clip((image[usable] - lower) * 255 / (upper - lower), 0, 255)
    if color:
        normalized = cv2.applyColorMap(normalized, cv2.COLORMAP_TURBO)
        if mask is not None:
            normalized[~mask] = 0
    ok, encoded = cv2.imencode(".jpg", normalized, [cv2.IMWRITE_JPEG_QUALITY, 86])
    if not ok:
        raise RuntimeError("failed to encode camera preview")
    return "data:image/jpeg;base64," + base64.b64encode(encoded).decode("ascii")


def rgb_jpeg(array):
    image = np.squeeze(array)
    if image.ndim == 1:
        encoded = image.astype(np.uint8, copy=False).tobytes()
    elif image.ndim in (2, 3):
        ok, buffer = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 86])
        if not ok:
            raise RuntimeError("failed to encode RGB preview")
        encoded = buffer.tobytes()
    else:
        raise ValueError(f"unexpected JPEG buffer shape {image.shape}")
    return "data:image/jpeg;base64," + base64.b64encode(encoded).decode("ascii")


def point_payload(frame, stride=2, max_points=12000):
    arrays = frame["arrays"]
    xyz = np.asarray(arrays["xyz"])
    confidence = np.squeeze(arrays["confidence"])
    amplitude = np.squeeze(arrays["amplitude"])
    distance = np.squeeze(arrays["distance"])
    if xyz.ndim != 3 or xyz.shape[-1] != 3 or confidence.shape != xyz.shape[:2]:
        raise ValueError(f"unexpected O3R array shapes xyz={xyz.shape}, confidence={confidence.shape}")
    valid = ((confidence & 1) == 0) & np.isfinite(xyz).all(axis=-1)
    valid &= np.linalg.norm(xyz, axis=-1) > 0
    sample = np.zeros(valid.shape, dtype=bool)
    sample[::stride, ::stride] = True
    rows, columns = np.nonzero(valid & sample)
    if len(rows) > max_points:
        selected = np.linspace(0, len(rows) - 1, max_points, dtype=np.int64)
        rows, columns = rows[selected], columns[selected]
    points = np.ascontiguousarray(xyz[rows, columns], dtype="<f4")
    intensity_values = amplitude[valid & np.isfinite(amplitude)]
    if intensity_values.size:
        low, high = np.percentile(intensity_values, (2, 98))
        high = max(high, low + 1)
        intensity = np.clip((amplitude[rows, columns] - low) * 255 / (high - low), 0, 255)
    else:
        intensity = np.zeros(len(points))
    intensity = np.ascontiguousarray(intensity, dtype=np.uint8)
    return {
        "point_count": len(points),
        "points_f32_b64": base64.b64encode(points.tobytes()).decode("ascii"),
        "intensity_u8_b64": base64.b64encode(intensity.tobytes()).decode("ascii"),
        "amplitude_image": image_jpeg(amplitude, mask=valid),
        "distance_image": image_jpeg(distance, color=True, mask=valid),
    }


def frame_response(port_name, frame):
    result = {
        "port": port_name,
        "kind": frame["kind"],
        "sequence": frame["sequence"],
        "received_at": datetime.fromtimestamp(frame["received_ns"] / 1e9,
                                                timezone.utc).isoformat(),
        "fps": frame["fps"],
    }
    if frame["kind"] == "3D":
        result.update(point_payload(frame))
    else:
        result["image"] = rgb_jpeg(frame["arrays"]["jpeg"])
    return result


class CameraHandler(SimpleHTTPRequestHandler):
    def __init__(self, *args, hub, bench, **kwargs):
        self.hub = hub
        self.bench = bench
        super().__init__(*args, **kwargs)

    def end_headers(self):
        self.send_header("Cache-Control", "no-store")
        super().end_headers()

    def json_response(self, value, status=HTTPStatus.OK):
        content = json.dumps(value, allow_nan=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(content)))
        self.end_headers()
        self.wfile.write(content)

    def bench_request_is_local(self):
        # Reject forged browser writes and DNS rebinding. Compose publishes on loopback.
        host = self.headers.get("Host", "").lower()
        if not re.fullmatch(r"(?:localhost|127\.0\.0\.1|\[::1\])(?::[0-9]{1,5})?", host):
            return False
        origin = self.headers.get("Origin")
        return origin is None or origin.lower() == f"http://{host}"

    def do_POST(self):
        from .bench import BenchBusy

        if urlparse(self.path).path != BENCH_JOBS:
            return self.json_response({"error": "Not found"}, HTTPStatus.NOT_FOUND)
        if not self.bench_request_is_local():
            return self.json_response({"error": "Open the local Brick Vision page to run tests"},
                                      HTTPStatus.FORBIDDEN)
        if self.headers.get_content_type() != "application/json":
            return self.json_response({"error": "Expected JSON"}, HTTPStatus.UNSUPPORTED_MEDIA_TYPE)
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if not 0 < length <= 4096:
                raise ValueError("Invalid test request size")
            self.connection.settimeout(5)
            data = json.loads(self.rfile.read(length))
            if not isinstance(data, dict):
                raise ValueError("Expected a JSON object")
            job = self.bench.start(data)
        except (TimeoutError, ValueError) as error:
            return self.json_response({"error": str(error)}, HTTPStatus.BAD_REQUEST)
        except BenchBusy as error:
            return self.json_response({"error": str(error)}, HTTPStatus.CONFLICT)
        except OSError:
            return self.json_response({"error": "Could not write to the bench data directory"},
                                      HTTPStatus.INTERNAL_SERVER_ERROR)
        self.json_response(job, HTTPStatus.ACCEPTED)

    def bench_get(self, request):
        if not self.bench_request_is_local():
            return self.json_response({"error": "Open the local Brick Vision page"},
                                      HTTPStatus.FORBIDDEN)
        if request.path == BENCH_JOBS:
            return self.json_response({"jobs": self.bench.jobs()})
        if request.path == "/api/bench/captures":
            return self.json_response({"captures": self.bench.captures()})
        match = BENCH_JOB_ROUTE.fullmatch(request.path)
        if match:
            job_id, preview = match.groups()
            if preview:
                port = parse_qs(request.query).get("port", [None])[0]
                value = self.bench.preview(job_id, port)
            else:
                value = self.bench.job(job_id)
            if value is not None:
                return self.json_response(value)
        self.json_response({"error": "Test or captured preview not found"}, HTTPStatus.NOT_FOUND)

    def do_GET(self):
        request = urlparse(self.path)
        if request.path.startswith("/api/bench/"):
            self.bench_get(request)
            return
        if request.path == "/api/status":
            self.json_response(self.hub.status())
            return
        if request.path == "/api/frame":
            query = parse_qs(request.query)
            port = query.get("port", [None])[0]
            if not port:
                self.json_response({"error": "port query parameter is required"}, HTTPStatus.BAD_REQUEST)
                return
            frame = self.hub.snapshot(port)
            if frame is None:
                self.json_response({"error": "no frame available", "port": port}, HTTPStatus.SERVICE_UNAVAILABLE)
                return
            if query.get("after", [None])[0] == str(frame["sequence"]):
                self.send_response(HTTPStatus.NO_CONTENT)
                self.end_headers()
                return
            try:
                self.json_response(frame_response(port, frame))
            except (RuntimeError, ValueError, TypeError) as error:
                self.json_response({"error": str(error), "port": port},
                                   HTTPStatus.INTERNAL_SERVER_ERROR)
            return
        super().do_GET()

    def log_message(self, format_string, *args):
        if args and str(args[0]).startswith(("GET /api/frame", "GET /api/status",
                                            "GET /api/bench/jobs")):
            return
        super().log_message(format_string, *args)


def main():
    from .bench import BenchRunner

    parser = argparse.ArgumentParser(description="Live browser view for ifm O3R camera heads")
    parser.add_argument("--ip", default=os.environ.get("IFM3D_IP", "169.254.139.12"))
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--timeout", type=int, default=3000)
    parser.add_argument("--data-dir", type=Path, default=PROJECT_ROOT / "data")
    parser.add_argument("--bench-imports", type=Path, default=PROJECT_ROOT / "Cameratests")
    args = parser.parse_args()
    if args.timeout < 1:
        parser.error("--timeout must be positive")
    if not WEB_ROOT.joinpath("index.html").is_file():
        raise SystemExit(f"web assets are missing from {WEB_ROOT}")
    hub = FrameHub(args.ip, args.timeout)
    bench = BenchRunner(hub, args.data_dir / "bench", frame_response,
                        replay_dirs=(args.data_dir / "captures", args.bench_imports))
    server = None

    def stop_on_signal(_signum, _frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, stop_on_signal)
    try:
        server = ThreadingHTTPServer(
            (args.host, args.port),
            partial(CameraHandler, directory=str(WEB_ROOT), hub=hub, bench=bench),
        )
        hub.start()
        print(f"Brick Vision UI: http://localhost:{args.port} (OVP {args.ip})", flush=True)
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        if server is not None:
            server.server_close()
        hub.stop()
        bench.close()


if __name__ == "__main__":
    main()
