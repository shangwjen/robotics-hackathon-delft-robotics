"""Detector adapters return convex top-face quadrilaterals in source pixels."""

import cv2
import numpy as np


def gray_mask(image):
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (0, 0, 115), (180, 75, 245))
    kernel = np.ones((3, 3), dtype=np.uint8)
    return cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)


def edge_mask(image):
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    edges = cv2.Canny(cv2.GaussianBlur(gray, (5, 5), 0), 45, 120)
    return cv2.morphologyEx(edges, cv2.MORPH_CLOSE, np.ones((3, 3), dtype=np.uint8))


def contour_detector(mask_fn, retrieval):
    def detect(image):
        mask = mask_fn(image)
        contours, hierarchy = cv2.findContours(mask, retrieval, cv2.CHAIN_APPROX_SIMPLE)
        candidates = []
        for index, contour in enumerate(contours):
            # Canny traces both sides of a closed edge. Keep its inner contour.
            if retrieval == cv2.RETR_CCOMP and hierarchy[0, index, 3] < 0:
                continue
            if cv2.contourArea(contour) < 100:
                continue
            perimeter = cv2.arcLength(contour, closed=True)
            polygon = cv2.approxPolyDP(contour, 0.025 * perimeter, closed=True)
            if len(polygon) == 4 and cv2.isContourConvex(polygon):
                candidates.append(polygon.reshape(4, 2))
        return candidates

    return detect


DETECTORS = {
    "gray": contour_detector(gray_mask, cv2.RETR_EXTERNAL),
    "edges": contour_detector(edge_mask, cv2.RETR_CCOMP),
}
