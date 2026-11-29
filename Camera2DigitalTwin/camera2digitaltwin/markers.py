"""Decode configured QR tags and ArUco squares at camera-image coordinates."""

from dataclasses import dataclass

import cv2
import numpy as np

from .reference import detect_markers, dictionary


@dataclass
class Marker:
    id: int
    corners: np.ndarray
    family: str

    @property
    def width_px(self):
        return float(min(np.linalg.norm(self.corners[1] - self.corners[0]),
                         np.linalg.norm(self.corners[2] - self.corners[3])))

    @property
    def height_px(self):
        return float(min(np.linalg.norm(self.corners[2] - self.corners[1]),
                         np.linalg.norm(self.corners[3] - self.corners[0])))


def qr_payload(marker_id, board):
    return board.get("payload", f"C2DT:{marker_id}")


def marker_image(marker_id, board, pixels=600):
    if board.get("family", "aruco") == "aruco":
        return cv2.aruco.generateImageMarker(dictionary(), marker_id, pixels)
    image = cv2.QRCodeEncoder_create().encode(qr_payload(marker_id, board))
    ys, xs = np.where(image < 128)
    # The print page adds a white margin outside the configured physical side length.
    symbol = image[ys.min():ys.max() + 1, xs.min():xs.max() + 1]
    return cv2.resize(symbol, (pixels, pixels), interpolation=cv2.INTER_NEAREST)


def qr_candidates(gray, expected):
    decoder = cv2.QRCodeDetector()
    try:
        _, values, points, _ = decoder.detectAndDecodeMulti(gray)
    except cv2.error:
        values, points = (), None
    hits = [(expected[text], quad) for text, quad in zip(values, points)
            if text in expected] if points is not None else []
    if not hits:
        try:
            text, quad, _ = decoder.detectAndDecode(gray)
        except cv2.error:
            return []
        if text in expected and quad is not None:
            hits.append((expected[text], quad.reshape(4, 2)))
    return hits


def native_tiles(gray):
    """Overlap tiles so a small tag cut by one seam is usually whole in a neighbor."""
    height, width = gray.shape
    tile_height, tile_width = int(height * 0.64), int(width * 0.64)
    for y in (0, height - tile_height):
        for x in (0, width - tile_width):
            yield gray[y:y + tile_height, x:x + tile_width], np.array([x, y])


def detect(gray, settings, *, allow_qr=True):
    hits = [Marker(key, quad, "aruco") for key, quad in detect_markers(gray)]
    if not allow_qr:
        return hits
    boards = settings["markers"]
    anchor = next(int(key) for key, board in boards.items() if board["role"] == "anchor")
    if any(hit.id == anchor for hit in hits):
        return hits
    expected = {qr_payload(int(key), board): int(key) for key, board in boards.items()}
    qr = qr_candidates(gray, expected)
    if not any(key == anchor for key, _ in qr):
        if min(gray.shape) >= 520:
            for tile, origin in native_tiles(gray):
                qr.extend((key, quad + origin) for key, quad in qr_candidates(tile, expected))
        elif max(gray.shape) <= 1280:
            # Add a margin and retry small symbols. Keep diagnostics in native pixel units.
            enlarged = cv2.resize(gray, None, fx=1.5, fy=1.5, interpolation=cv2.INTER_CUBIC)
            padded = cv2.copyMakeBorder(enlarged, 12, 12, 12, 12, cv2.BORDER_CONSTANT, value=255)
            qr.extend((key, (quad - 12) / 1.5) for key, quad in qr_candidates(padded, expected))
    for key, quad in qr:
        candidate = Marker(key, np.asarray(quad, np.float32), "qr")
        if min(candidate.width_px, candidate.height_px) <= 0 or not np.isfinite(candidate.corners).all():
            continue
        center = candidate.corners.mean(axis=0)
        if not any(m.id == key and np.linalg.norm(m.corners.mean(axis=0) - center) <
                   max(3, min(candidate.width_px, candidate.height_px) * 0.25) for m in hits):
            hits.append(candidate)
    return hits


def enhance_intensity(gray):
    return cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8)).apply(gray)


def retry_depth_anchor(gray, rgb_marker, anchor):
    """Retry the known RGB tag on a low-resolution depth intensity frame."""
    if np.ptp(gray) < 8:
        return []
    scale = 3
    enlarged = cv2.resize(gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_CUBIC)
    expected = {qr_payload(rgb_marker.id, anchor): rgb_marker.id}
    for view in (enlarged, enhance_intensity(enlarged)):
        hits = detect_markers(view) if rgb_marker.family == "aruco" else qr_candidates(view, expected)
        matches = [Marker(key, (corners + 0.5) / scale - 0.5, rgb_marker.family)
                   for key, corners in hits if key == rgb_marker.id and np.isfinite(corners).all()]
        if matches:
            return matches
    return []
