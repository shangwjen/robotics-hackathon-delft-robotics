"""Live fixed RGB and depth streams, deterministic demo, and NPZ replay."""

from contextlib import suppress
from itertools import cycle
from pathlib import Path
import sys
import threading
import time

import cv2
import numpy as np

from .plan import REPO_ROOT
from .markers import marker_image
from .reference import corners_on_plan


def camera_frames(ip, port, kind, stop):
    shared = str(REPO_ROOT / "brick-vision")
    if shared not in sys.path:
        sys.path.insert(0, shared)
    from brick_vision.ifm3d_camera import connect, ifm_api

    device = connect(ip, 3)
    _, frame_grabber, buffer = ifm_api()
    stream = next((stream for stream in device.ports() if stream.port == port), None)
    if stream is None or stream.type != kind:
        raise ValueError(f"{port} is not a connected {kind} stream")
    grabber = frame_grabber(cam=device, pcic_port=stream.pcic_port)
    ids = ({"xyz": buffer.XYZ, "amplitude": buffer.NORM_AMPLITUDE_IMAGE,
            "confidence": buffer.CONFIDENCE_IMAGE, "distance": buffer.RADIAL_DISTANCE_IMAGE}
           if kind == "3D" else {"rgb_jpeg": buffer.JPEG_IMAGE})
    try:
        grabber.start(list(ids.values()))
        while not stop.is_set():
            ok, frame = grabber.wait_for_frame().wait_for(3000)
            if not ok:
                raise TimeoutError(f"No {kind} frame on {port} (TCP {stream.pcic_port}). Check that the port is in RUN.")
            yield {key: np.array(frame.get_buffer(bid), copy=True) for key, bid in ids.items()}
    finally:
        with suppress(Exception):
            grabber.stop().wait()


def live_frames(ip, depth_port, rgb_port, stop):
    """Keep one latest frame per port. RGB loss cannot interrupt the depth stream."""
    lock = threading.Lock()
    done = threading.Event()
    latest, errors = {}, {}

    def read(name, port, kind):
        frame_id = 0
        while not done.is_set():
            try:
                for frame in camera_frames(ip, port, kind, done):
                    frame_id += 1
                    with lock:
                        latest[name] = (frame, time.monotonic(), frame_id)
                        errors.pop(name, None)
            except Exception as error:
                with lock:
                    latest.pop(name, None)
                    errors[name] = str(error) or type(error).__name__
            done.wait(2)

    cameras = {"depth": (depth_port, "3D")}
    if rgb_port != "off":
        cameras["rgb"] = (rgb_port, "2D")
    workers = [threading.Thread(target=read, args=(name, *spec), daemon=True, name=name)
               for name, spec in cameras.items()]
    for worker in workers:
        worker.start()
    try:
        while not stop.is_set():
            now = time.monotonic()
            with lock:
                snapshot = {key: value for key, value in latest.items() if now - value[1] < 3}
                camera_errors = {name: errors.get(name, "Waiting for a fresh frame")
                                 for name in cameras if name not in snapshot}
            frame = {"camera_errors": camera_errors}
            for name, (arrays, _, frame_id) in snapshot.items():
                frame.update(arrays)
                frame[f"{name}_frame_id"] = frame_id
            if len(snapshot) == 2:
                frame["rgb_skew_ms"] = round(abs(snapshot["rgb"][1] - snapshot["depth"][1]) * 1000, 1)
            yield frame
    finally:
        done.set()
        for worker in workers:
            worker.join(timeout=0.5)


def demo_frame(plan, settings, placed):
    width, depth = plan["size_m"]
    boards = []
    for key, board in settings["markers"].items():
        boards.append((key, board, corners_on_plan(board, board["size_m"])))
    coordinates = np.concatenate([np.array([[0, 0], [width, depth]]), *(quad for _, _, quad in boards)])
    margin = max([0.04, *(board["size_m"] * 0.23 for _, board, _ in boards)])
    left, bottom = coordinates.min(axis=0) - margin
    right, top = coordinates.max(axis=0) + margin
    scale = 600
    ys, xs = np.indices((int((top - bottom) * scale), int((right - left) * scale)))
    x, y = left + xs / scale, top - ys / scale
    z = np.zeros(x.shape)
    amplitude = np.full(x.shape, 125, dtype=np.uint8)
    for index, slot in enumerate(plan["slots"]):
        if slot["id"] not in placed:
            continue
        x0, y0, x1, y1 = slot["bounds_m"]
        region = (x >= x0) & (x <= x1) & (y >= y0) & (y <= y1)
        amplitude[region] = 155 + 12 * (index % 4)
        z[region] = slot["height_m"]
    for key, board, corners in boards:
        px = int(round((corners[0, 0] - left) * scale))
        py = int(round((top - corners[0, 1]) * scale))
        pixels = round(board["size_m"] * scale)
        border = (max(9, int(np.ceil(pixels * 0.21))) if board["family"] == "qr"
                  else min(20, max(9, pixels // 5)))
        amplitude[py - border:py + pixels + border, px - border:px + pixels + border] = 255
        amplitude[py:py + pixels, px:px + pixels] = marker_image(int(key), board, pixels)
        z[py:py + pixels, px:px + pixels] = board["height_m"]
    xyz = np.stack((0.8 - z, -x, y), axis=-1)
    return {"xyz": xyz, "amplitude": amplitude, "confidence": np.zeros(x.shape, dtype=np.uint8)}


def demo_frames(args, plan, settings, stop):
    slots = plan["slots"][::2] + plan["slots"][1::2]
    initial = {slot["id"] for slot in slots[:args.demo_bricks]}
    previous = None
    frame_id = 0
    while not stop.is_set():
        placed = initial | getattr(args, "demo_placed_slots", frozenset())
        if placed != previous:
            frame_id += 1
            frame = demo_frame(plan, settings, placed)
            gray = cv2.resize(frame["amplitude"], None, fx=3, fy=3, interpolation=cv2.INTER_NEAREST)
            frame["rgb"] = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
            frame["depth_frame_id"] = frame_id
            previous = placed
        yield frame


def source_frames(args, plan, settings, stop):
    if args.mode == "live":
        return live_frames(args.ip, args.camera_port, args.rgb_port, stop)
    if args.mode == "demo":
        return demo_frames(args, plan, settings, stop)
    path = Path(args.replay)
    files = sorted(path.glob("*.npz")) if path.is_dir() else ([path] if path.is_file() else [])
    if not files:
        raise ValueError(f"No NPZ frames at {path}")

    def replay():
        for path in cycle(files):
            with np.load(path, allow_pickle=False) as frame:
                arrays = {key: frame[key] for key in ("xyz", "amplitude", "confidence")}
                arrays.update({key: frame[key] for key in ("rgb", "rgb_jpeg", "distance") if key in frame})
                yield arrays

    return replay()
