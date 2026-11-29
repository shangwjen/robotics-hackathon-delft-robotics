"""Run the fixed-camera dashboard and monitor."""

import argparse
from collections import deque
from contextlib import ExitStack
from datetime import datetime, timezone
from functools import partial
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import threading
import time
from urllib.parse import parse_qs, urlsplit

import cv2

from .observe import Analyzer
from .markers import marker_image
from .plan import APP_ROOT, REPO_ROOT, load_config, load_plan
from .source import source_frames
from .workflow import CaptureWorkflow


def encode_preview(image):
    longest = max(image.shape[:2])
    if longest > 1280:
        factor = 1280 / longest
        image = cv2.resize(image, None, fx=factor, fy=factor, interpolation=cv2.INTER_AREA)
    ok, encoded = cv2.imencode(".jpg", image)
    return encoded.tobytes() if ok else None


class Monitor:
    def __init__(self, args, plan, settings):
        self.args, self.plan, self.settings = args, plan, settings
        self.lock = threading.Lock()
        self.workflow_lock = threading.Lock()
        self.workflow = CaptureWorkflow(plan, settings)
        self.stop = threading.Event()
        self.latest_frame = None
        self.updated_at = None
        self.sequence = 0
        self.frame_rate = 0.0
        self.result = {}
        self.previews = {}
        self.encoded_previews = {}
        self.error = "Waiting for the first frame"
        self.logs = deque(maxlen=80)
        self.diagnostics = {}
        self.last_summary = 0.0
        self._log("info", f"{args.mode} · depth {args.camera_port}, RGB {args.rgb_port}")

    def _log(self, level, message):
        self.logs.append({"time": datetime.now(timezone.utc).isoformat(), "level": level, "message": message})

    def _record_diagnostics(self, result, previews):
        for camera in ("rgb", "depth"):
            if camera == "rgb" and self.args.rgb_port == "off":
                continue
            reason = result["camera_errors"].get(camera)
            evidence = reason or ("stream active" if camera in previews else "no frame in this source")
            self._changed(camera, "warn" if reason else "info", f"{camera.upper()}: {evidence}")
        alignment = result.get("rgb_alignment")
        rgb_message = f"RGB bed outline aligned via {alignment}." if alignment else result.get("overlay", {}).get("rgb")
        self._changed("rgb alignment", "info" if alignment else "warn", rgb_message)
        now = time.monotonic()
        if previews and now - self.last_summary >= 5:
            markers = ", ".join(f"{m['stream']} {m['family']} {m['id']} {m['width_px']:.0f}×{m['height_px']:.0f}px"
                                for m in result["marker_diagnostics"]) or "no decoded tags"
            valid = result.get("valid_depth_pct")
            valid_text = "" if valid is None else f" · {valid:.0f}% valid depth"
            skew = result["rgb_skew_ms"]
            skew_text = "" if skew is None else f" · {skew:.0f} ms stream arrival gap"
            self._log("info", f"{markers}{valid_text}{skew_text}")
            self.last_summary = now

    def _changed(self, key, level, message):
        if self.diagnostics.get(key) != message:
            self.diagnostics[key] = message
            if message:
                self._log(level, message)

    def run(self):
        while not self.stop.is_set():
            frames = None
            try:
                detector = Analyzer(self.plan, self.settings, 1)
                frames = source_frames(self.args, self.plan, self.settings, self.stop)
                last_capture = None
                for frame in frames:
                    if self.stop.is_set():
                        return
                    started = time.monotonic()
                    capture = (frame.get("rgb_frame_id"), frame.get("depth_frame_id"), frame.get("camera_errors"))
                    if self.args.mode != "live" or capture != last_capture:
                        result, previews = detector.analyze(frame, preview_only=True)
                        with self.lock:
                            self._record_diagnostics(result, previews)
                            now = time.monotonic()
                            if previews and self.updated_at is not None and self.error is None:
                                rate = 1 / max(0.001, now - self.updated_at)
                                self.frame_rate = 0.8 * self.frame_rate + 0.2 * rate if self.frame_rate else rate
                            else:
                                self.frame_rate = 0.0
                            self.sequence += 1
                            self.result = result
                            self.latest_frame = frame
                            self.previews = previews
                            self.encoded_previews = {}
                            self.error = None if previews else "Waiting for fresh RGB or depth frames. See camera activity."
                            self.updated_at = now
                        last_capture = capture
                    if self.stop.wait(max(0, self.args.interval - (time.monotonic() - started))):
                        return
            except Exception as error:
                with self.lock:
                    self.error = str(error) or type(error).__name__
                    self.latest_frame = None
                    self.previews = {}
                    self.encoded_previews = {}
                    self.result = {}
                    self._changed("worker", "error", self.error)
            finally:
                close = getattr(frames, "close", None)
                if close is not None:
                    close()
            self.stop.wait(2)

    def preview(self, view, capture_id=None):
        """Encode the requested view once per frame without blocking analysis."""
        if capture_id is not None:
            with self.workflow_lock:
                capture = self.workflow.require_capture(capture_id)
                name = view or ("rgb" if "rgb" in capture.previews else "depth")
                if name not in capture.encoded:
                    image = capture.previews.get(name)
                    if name in ("marker-rgb", "marker-depth"):
                        image = self.workflow.marker_preview(capture, name)
                    if image is not None:
                        capture.encoded[name] = encode_preview(image)
                return capture.encoded.get(name)
        with self.lock:
            name = view or ("rgb" if "rgb" in self.previews else "depth")
            if name in self.encoded_previews:
                return self.encoded_previews[name]
            image = self.previews.get(name)
            sequence = self.sequence
        if image is None:
            return None
        jpeg = encode_preview(image)
        if jpeg is None:
            return None
        with self.lock:
            if self.sequence == sequence and self.error is None:
                self.encoded_previews[name] = jpeg
        return jpeg

    def is_fresh(self):
        return (self.error is None and self.updated_at is not None
                and time.monotonic() - self.updated_at < max(5, 2 * self.args.interval))

    def capture_action(self, action, capture_id=None, slot_id=None, point=None, references=None):
        with self.workflow_lock:
            if action in ("capture", "evaluate-latest"):
                with self.lock:
                    if not self.is_fresh() or self.latest_frame is None:
                        raise ValueError("Wait for a fresh depth frame before capturing.")
                    snapshot = self.latest_frame
            if action == "capture":
                self.workflow.freeze(snapshot)
                message = f"Captured frame {self.workflow.capture.id}."
            elif action == "detect":
                self.workflow.detect(capture_id)
                capture = self.workflow.capture
                planes = capture.planes
                message = (f"Capture {capture_id} · {planes['source']} · {planes['bed_samples']} bedding samples"
                           f" · {planes['brick_top_samples']} samples near brick height.")
                if capture.report["reference_error"]:
                    with self.lock:
                        self._log("warn", capture.report["reference_error"])
            elif action == "calibrate":
                self.workflow.calibrate(capture_id, slot_id, references=references)
                detail = self.workflow.calibration.details
                if "slot_ids" in detail:
                    fit = detail.get("fit_method", "Brick tops")
                    rms = detail.get("bed_rms_mm", detail["top_rms_mm"])
                    message = (f"Calibrated from {', '.join(detail['slot_ids'])} · bedding {detail['height_mm']:.0f} mm"
                               f" below the tops · {fit} · {rms:.1f} mm plane RMS.")
                else:
                    message = f"Calibrated with {slot_id} · {detail['measured_distance_mm']:.0f} mm from marker."
            elif action == "locate-marker":
                self.workflow.locate_marker(capture_id, point)
                message = f"Capture {capture_id} · edge marker linked to its depth corner."
            elif action in ("evaluate", "evaluate-latest"):
                if action == "evaluate-latest":
                    self.workflow.evaluate_latest(snapshot)
                else:
                    self.workflow.evaluate(capture_id)
                capture = self.workflow.capture
                result = capture.evaluation
                message = (f"Capture {capture.id} · saved calibration · {result['placed_count']} laid"
                           f" · {result['empty_count']} empty · {result['review_count']} need review.")
                if result["round_obstacles"]:
                    message += f" Measured {len(result['round_obstacles'])} round feature(s)."
                if result["rgb_edges"]["status"] == "checked":
                    message += f" RGB seams supported {result['rgb_edges']['confirmed_count']} slots."
            elif action == "simulate":
                if self.args.mode != "demo":
                    raise ValueError("Scheduler simulation is available in demo mode.")
                capture = self.workflow.capture
                with self.lock:
                    depth_id = (self.latest_frame or {}).get("depth_frame_id")
                phase, event, target = self.workflow.scheduler.simulate_step(capture.id if capture else 0, depth_id)
                if (phase, event) == ("place", "succeeded"):
                    self.args.demo_placed_slots = getattr(self.args, "demo_placed_slots", frozenset()) | {target}
                message = f"Demo {phase} {event} at {target}."
            elif action == "reset":
                self.workflow.reset_calibration()
                message = "Bedding calibration reset."
            elif action == "reset-all":
                self.workflow.reset_session()
                if self.args.mode == "demo":
                    with self.lock:
                        self.args.demo_placed_slots = frozenset()
                        self.latest_frame = None
                message = "Calibration session cleared. Capture a new depth frame to begin."
            else:
                raise LookupError("Unknown capture action.")
            summary = self.workflow.summary()
        with self.lock:
            self._log("info", message)
        return summary

    def round_obstacle_action(self, obstacle_id, capture_id, confirmed):
        with self.workflow_lock:
            slots = self.workflow.set_round_obstacle(obstacle_id, capture_id, confirmed)
            summary = self.workflow.summary()
        message = (f"Manual placing confirmed at {', '.join(slots)}."
                   if confirmed else "Round exclusion removed. Capture and evaluate the layout again.")
        with self.lock:
            self._log("info", message)
        return summary

    def status(self):
        with self.lock:
            fresh = self.is_fresh()
            report = self.result if fresh else {}
            status = {"mode": self.args.mode, "camera_port": self.args.camera_port,
                      "rgb_port": None if self.args.rgb_port == "off" else self.args.rgb_port,
                      "ip": self.args.ip, "sequence": self.sequence, "fresh": fresh,
                      "error": None if fresh else (self.error or "Camera frame is stale"),
                      "preview_views": list(self.previews) if fresh else [],
                      "update_hz": round(self.frame_rate, 1) if fresh else 0.0,
                      "can_capture": fresh and self.latest_frame is not None and "xyz" in self.latest_frame,
                      "logs": list(self.logs), **report}
        with self.workflow_lock:
            return {**status, "workflow": self.workflow.summary()}

    def placement_status(self):
        with self.workflow_lock:
            scheduler = self.workflow.scheduler
            status = {**scheduler.placement_status(), "source": self.args.mode}
            capture = self.workflow.capture
            if capture is not None and capture.id == scheduler.checked_capture and capture.evaluation is not None:
                return {**status, "capture_id": capture.id, "measured_at": capture.time}
            if status["state"] != "job_active":
                status.update(state="awaiting_evaluation", target=None)
            return status


class Handler(BaseHTTPRequestHandler):
    WEB_ROOT = APP_ROOT / "web"
    BRAND_ROOT = REPO_ROOT / "work" / "team-branding"
    PAGES = {
        "/dashboard": (WEB_ROOT / "index.html", "text/html; charset=utf-8"),
        "/operator": (WEB_ROOT / "operator.html", "text/html; charset=utf-8"),
        "/markers.html": (WEB_ROOT / "markers.html", "text/html; charset=utf-8"),
        "/overlay.js": (WEB_ROOT / "overlay.js", "text/javascript; charset=utf-8"),
        "/operator.js": (WEB_ROOT / "operator.js", "text/javascript; charset=utf-8"),
        "/operator.css": (WEB_ROOT / "operator.css", "text/css; charset=utf-8"),
        "/brand/delft-robotics-full.png": (BRAND_ROOT / "delft-robotics-full.png", "image/png"),
        "/brand/delft-robotics-bricks.svg": (BRAND_ROOT / "delft-robotics-bricks.svg", "image/svg+xml"),
    }

    def __init__(self, *args, monitor, operator=False, **kwargs):
        self.monitor = monitor
        self.operator = operator
        super().__init__(*args, **kwargs)

    def send_body(self, body, content_type, code=200):
        self.send_response(code)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def send_json(self, data, code=200):
        self.send_body(json.dumps(data, allow_nan=False).encode(), "application/json", code)

    def do_GET(self):
        request = urlsplit(self.path)
        path = request.path
        query = parse_qs(request.query)
        page = ("/operator" if self.operator else "/dashboard") if path == "/" else path
        if page in self.PAGES:
            filename, content_type = self.PAGES[page]
            return self.send_body(filename.read_bytes(), content_type)
        if path == "/api/status":
            return self.send_json(self.monitor.status())
        if path == "/api/placement-status":
            return self.send_json(self.monitor.placement_status())
        if path == "/api/plan":
            return self.send_json(self.monitor.plan)
        if path == "/api/markers":
            settings = self.monitor.settings
            return self.send_json({"markers": settings["markers"]})
        if path == "/preview.jpg":
            capture_id = query.get("capture", [None])[0]
            try:
                jpeg = self.monitor.preview(query.get("view", [None])[0], None if capture_id is None else int(capture_id))
            except (LookupError, ValueError) as error:
                return self.send_json({"error": str(error)}, 404)
            if jpeg is not None:
                return self.send_body(jpeg, "image/jpeg")
            return self.send_json({"error": "No frame available"}, 503)
        if path.startswith("/marker/") and path.endswith(".png"):
            key = path.removeprefix("/marker/").removesuffix(".png")
            if key in self.monitor.settings["markers"]:
                board = self.monitor.settings["markers"][key]
                family = query.get("family", [board["family"]])[0]
                if family not in ("aruco", "qr"):
                    return self.send_json({"error": "Unknown marker family"}, 400)
                ok, png = cv2.imencode(".png", marker_image(int(key), {**board, "family": family}, 600))
                if ok:
                    return self.send_body(png.tobytes(), "image/png")
        self.send_json({"error": "Not found"}, 404)

    def read_action_body(self):
        length = int(self.headers.get("Content-Length", "0"))
        if not 0 <= length <= 4096:
            raise ValueError("Invalid request size.")
        body = json.loads(self.rfile.read(length) or b"{}")
        if not isinstance(body, dict):
            raise ValueError("Expected a JSON object.")
        return body

    def do_POST(self):
        path = urlsplit(self.path).path.strip("/").split("/")
        try:
            if path == ["api", "capture"]:
                result = self.monitor.capture_action("capture")
            elif path == ["api", "layout", "evaluate"]:
                result = self.monitor.capture_action("evaluate-latest")
            elif path == ["api", "scheduler", "simulate"]:
                if self.headers.get_content_type() != "application/json":
                    return self.send_json({"error": "Simulation requires a JSON request."}, 415)
                result = self.monitor.capture_action("simulate")
            elif path == ["api", "calibration", "reset"]:
                result = self.monitor.capture_action("reset")
            elif path == ["api", "calibration", "reset-all"]:
                if self.headers.get_content_type() != "application/json":
                    return self.send_json({"error": "Full reset requires a JSON request."}, 415)
                result = self.monitor.capture_action("reset-all")
            elif path == ["api", "layout", "round-obstacles"]:
                if self.headers.get_content_type() != "application/json":
                    return self.send_json({"error": "Confirm or remove a round exclusion with a JSON request."}, 415)
                body = self.read_action_body()
                obstacle_id, capture_id, confirmed = body.get("id"), body.get("capture_id"), body.get("confirmed")
                if (not isinstance(obstacle_id, str) or type(confirmed) is not bool
                        or (confirmed and type(capture_id) is not int)):
                    raise ValueError("Choose a round feature from the evaluated capture.")
                result = self.monitor.round_obstacle_action(obstacle_id, capture_id, confirmed)
            elif (len(path) == 4 and path[:2] == ["api", "capture"]
                  and path[3] in ("detect", "calibrate", "evaluate", "locate-marker")):
                if path[3] == "detect" and self.headers.get_content_type() != "application/json":
                    return self.send_json({"error": "Plane detection requires a JSON request."}, 415)
                body = self.read_action_body() if path[3] in ("calibrate", "locate-marker") else {}
                result = self.monitor.capture_action(path[3], int(path[2]), body.get("slot_id"), body.get("point"),
                                                     body.get("references"))
            else:
                return self.send_json({"error": "Not found"}, 404)
        except LookupError as error:
            return self.send_json({"error": str(error)}, 404)
        except ValueError as error:
            with self.monitor.lock:
                self.monitor._log("warn", str(error))
            return self.send_json({"error": str(error)}, 409)
        return self.send_json(result)

    def log_message(self, fmt, *args):
        if not self.path.startswith(("/api/status", "/api/placement-status", "/preview.jpg")):
            super().log_message(fmt, *args)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--http-port", type=int, default=8092)
    parser.add_argument("--operator-port", type=int, default=8099, help="Guided dashboard port (0 disables the second listener)")
    parser.add_argument("--mode", choices=("live", "demo", "replay"), default="live")
    parser.add_argument("--ip", default=os.environ.get("IFM3D_IP", "169.254.139.12"))
    parser.add_argument("--camera-port", default="port4")
    parser.add_argument("--rgb-port", default="port2", help="Fixed 2D port, or off")
    parser.add_argument("--config", type=Path, default=APP_ROOT / "config.json")
    parser.add_argument("--interval", type=float, help="minimum seconds between updates (live 0.2, demo/replay 0.5)")
    parser.add_argument("--demo-bricks", type=int, default=4)
    parser.add_argument("--replay", default="data/captures")
    args = parser.parse_args()
    if args.interval is None:
        args.interval = 0.2 if args.mode == "live" else 0.5
    if not 0.1 <= args.interval <= 10 or args.demo_bricks < 0:
        parser.error("interval must be 0.1 to 10 seconds and demo brick count must be nonnegative")
    if not 0 <= args.operator_port <= 65535 or (args.operator_port and args.operator_port == args.http_port):
        parser.error("operator port must be 0 or a valid port different from the dashboard port")
    settings = load_config(args.config)
    monitor = Monitor(args, load_plan(settings), settings)
    worker = threading.Thread(target=monitor.run, name="camera-monitor", daemon=True)
    with ExitStack() as servers:
        server = servers.enter_context(ThreadingHTTPServer((args.host, args.http_port), partial(Handler, monitor=monitor)))
        operator = None
        if args.operator_port:
            operator = servers.enter_context(ThreadingHTTPServer((args.host, args.operator_port),
                                                                 partial(Handler, monitor=monitor, operator=True)))
            threading.Thread(target=operator.serve_forever, name="operator-dashboard", daemon=True).start()
            print(f"Operator UI | http://localhost:{args.operator_port}", flush=True)
        worker.start()
        print(f"Camera2DigitalTwin | {args.mode} | http://localhost:{args.http_port}", flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            monitor.stop.set()
            if operator is not None:
                operator.shutdown()
            worker.join(timeout=4)


if __name__ == "__main__":
    main()
