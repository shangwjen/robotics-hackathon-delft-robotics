"""Camera-space diagnostic images and plan projections."""

import cv2
import numpy as np

SLOT_COLORS = {
    "placed": (105, 229, 108), "empty": (243, 190, 97), "pending": (234, 174, 151),
    "review": (52, 174, 249), "unknown": (196, 193, 180),
}


def rgb_image(frame):
    if "rgb_jpeg" in frame:
        return cv2.imdecode(frame["rgb_jpeg"].reshape(-1), cv2.IMREAD_COLOR)
    return frame["rgb"].copy() if "rgb" in frame else None


def color_depth(distance, valid):
    valid = valid & np.isfinite(distance) & (distance > 0)
    pixels = np.zeros(distance.shape, dtype=np.uint8)
    limits = None
    if valid.any():
        near, far = np.percentile(distance[valid], [2, 98])
        far = max(far, near + 0.001)
        pixels[valid] = np.clip((distance[valid] - near) / (far - near) * 255, 0, 255)
        limits = [round(float(near), 2), round(float(far), 2)]
    image = cv2.applyColorMap(pixels, cv2.COLORMAP_TURBO)
    image[~valid] = 0
    return image, limits


def draw_rgb_plan(image, plan, slots, project):
    """Project every plan outline and let the image raster clip the strokes."""
    states = {slot["id"]: slot["state"] for slot in slots}
    width = max(2, round(max(image.shape[:2]) / 320))

    def outline(bounds, color, stroke):
        x0, y0, x1, y1 = bounds
        pixels = project(np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]]))
        if not np.isfinite(pixels).all() or np.abs(pixels).max() > np.iinfo(np.int32).max:
            return
        line = np.rint(pixels).astype(np.int32)
        cv2.polylines(image, [line], True, (18, 22, 23), stroke + 2, cv2.LINE_AA)
        cv2.polylines(image, [line], True, color, stroke, cv2.LINE_AA)

    for slot in plan["slots"]:
        color = SLOT_COLORS.get(states.get(slot["id"]), SLOT_COLORS["unknown"])
        outline(slot["bounds_m"], color, width)
    bed_x, bed_y = plan["size_m"]
    outline([0, 0, bed_x, bed_y], (240, 246, 248), width + 1)


def draw_registered_rgb(image, plan, slots, pose, geometry):
    rotation, offset = pose

    def project(xy):
        bed = np.column_stack((xy, np.zeros(len(xy))))
        return geometry.project((bed - offset) @ rotation.T)

    draw_rgb_plan(image, plan, slots, project)
