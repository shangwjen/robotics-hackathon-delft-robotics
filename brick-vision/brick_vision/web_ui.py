"""Serve live ifm O3R images and point clouds to a dependency-free web UI."""

import argparse
import base64
from datetime import datetime, timezone
from functools import partial
from http import HTTPStatus
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import threading
import time
from urllib.parse import parse_qs, urlparse

import cv2
import numpy as np

from .ifm3d_camera import connect, ifm_api


WEB_ROOT = Path(__file__).with_name("web")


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
        self.stop_event = threading.Event()
        self.frames = {}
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
                with self.lock:
                    previous = self.frames.get(port.port)
                    interval = ((received_ns - previous["received_ns"]) / 1e9
                                if previous is not None else None)
                    self.frames[port.port] = {
                        "kind": port.type,
                        "pcic_port": port.pcic_port,
                        "received_ns": received_ns,
                        "sequence": previous["sequence"] + 1 if previous is not None else 1,
                        "fps": 1 / interval if interval and interval > 0 else None,
                        "arrays": arrays,
                    }
                    self.errors.pop(port.port, None)
            except Exception as error:
                with self.lock:
                    self.errors[port.port] = str(error)
                if self.stop_event.wait(0.5):
                    return

    def stop(self):
        self.stop_event.set()
        for grabber in self.grabbers:
            try:
                grabber.stop().wait()
            except Exception:
                pass
        for thread in self.threads:
            thread.join(timeout=2)
        if self.connection_thread is not None:
            self.connection_thread.join(timeout=2)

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
            return {**frame, "arrays": {name: array.copy()
                                         for name, array in frame["arrays"].items()}}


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
    hub = None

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

    def do_GET(self):
        request = urlparse(self.path)
        if request.path == "/api/status":
            self.json_response(self.hub.status())
            return
        if request.path == "/api/frame":
            port = parse_qs(request.query).get("port", [None])[0]
            if not port:
                self.json_response({"error": "port query parameter is required"}, HTTPStatus.BAD_REQUEST)
                return
            frame = self.hub.snapshot(port)
            if frame is None:
                self.json_response({"error": "no frame available", "port": port}, HTTPStatus.SERVICE_UNAVAILABLE)
                return
            try:
                self.json_response(frame_response(port, frame))
            except (RuntimeError, ValueError, TypeError) as error:
                self.json_response({"error": str(error), "port": port},
                                   HTTPStatus.INTERNAL_SERVER_ERROR)
            return
        super().do_GET()

    def log_message(self, format_string, *args):
        if self.path.startswith("/api/") and args and str(args[0]).startswith("GET /api/frame"):
            return
        super().log_message(format_string, *args)


def main():
    parser = argparse.ArgumentParser(description="Live browser view for ifm O3R camera heads")
    parser.add_argument("--ip", default=os.environ.get("IFM3D_IP", "169.254.139.12"))
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--timeout", type=int, default=3000)
    args = parser.parse_args()
    if not WEB_ROOT.joinpath("index.html").is_file():
        raise SystemExit(f"web assets are missing from {WEB_ROOT}")
    hub = FrameHub(args.ip, args.timeout)
    server = None
    try:
        hub.start()
        CameraHandler.hub = hub
        server = ThreadingHTTPServer((args.host, args.port),
                                     partial(CameraHandler, directory=str(WEB_ROOT)))
        print(f"Brick Vision UI: http://localhost:{args.port} (OVP {args.ip})", flush=True)
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        if server is not None:
            server.server_close()
        hub.stop()


if __name__ == "__main__":
    main()
