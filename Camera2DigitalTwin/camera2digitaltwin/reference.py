"""ArUco detection and the marker layout used by the simulated scene."""

import cv2
import numpy as np


def dictionary():
    return cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)


def corners_on_plan(marker, size):
    x, y = marker["bottom_left_xy_m"]
    return np.float32([[x, y + size], [x + size, y + size], [x + size, y], [x, y]])


def detect_markers(gray):
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    corners, ids, _ = cv2.aruco.ArucoDetector(dictionary(), params).detectMarkers(gray)
    return [] if ids is None else [(int(i), quad.reshape(4, 2)) for i, quad in zip(ids.flat, corners)]


