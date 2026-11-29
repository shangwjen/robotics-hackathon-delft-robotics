"""Measure straight seams on the registered RGB image at brick-top height."""

import cv2
import numpy as np


STEP_M = 0.0025
PAD_CELLS = 5


def outlined_slots(image, geometry, pose, plan):
    """Return slots with four visible, continuous RGB edges near their projected top outline."""
    width, depth = plan["size_m"]
    rows, cols = np.indices((int(np.ceil(depth / STEP_M)) + 2 * PAD_CELLS + 1,
                             int(np.ceil(width / STEP_M)) + 2 * PAD_CELLS + 1))
    x, y = (cols - PAD_CELLS) * STEP_M, (rows - PAD_CELLS) * STEP_M
    height = float(np.median([slot["height_m"] for slot in plan["slots"]]))
    rotation, offset = pose
    local = np.column_stack((x.ravel(), y.ravel(), np.full(x.size, height)))
    pixels = geometry.project((local - offset) @ rotation.T).reshape((*x.shape, 2))
    visible = ((pixels >= 2) & (pixels < np.asarray(geometry.image_size_px) - 2)).all(axis=-1)
    mapping = np.where(visible[..., None], pixels, -10).astype(np.float32)
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    rectified = cv2.remap(gray, mapping[..., 0], mapping[..., 1], cv2.INTER_LINEAR)
    gy, gx = np.abs(np.gradient(rectified.astype(np.float32)))
    # Suppress contrast against the image border and prefer gradients normal to the planned edge.
    near_visible = (visible[1:-1, 1:-1] & visible[1:-1, :-2] & visible[1:-1, 2:]
                    & visible[:-2, 1:-1] & visible[2:, 1:-1])
    safe = np.pad(near_visible, 1)
    x_edges = safe & (gx >= 6) & (gx >= 1.5 * gy)
    y_edges = safe & (gy >= 6) & (gy >= 1.5 * gx)
    matches = set()
    for slot in plan["slots"]:
        if abs(slot["height_m"] - height) > 0.001:
            continue
        x0, y0, x1, y1 = np.rint(np.asarray(slot["bounds_m"]) / STEP_M).astype(int) + PAD_CELLS
        if (edge_supported(x_edges, pixels, x0, y0, y1) and edge_supported(x_edges, pixels, x1, y0, y1)
                and edge_supported(y_edges.T, pixels.transpose(1, 0, 2), y0, x0, x1)
                and edge_supported(y_edges.T, pixels.transpose(1, 0, 2), y1, x0, x1)):
            matches.add(slot["id"])
    return matches


def edge_supported(edges, pixels, column, start, stop):
    span = np.linalg.norm(pixels[stop, column] - pixels[start, column])
    if not np.isfinite(span) or span < 14:
        return False
    trim = max(1, round((stop - start) * 0.12))
    # Allow an 8 mm registration error, while requiring the response to follow a single straight edge.
    search = 3
    stripe = edges[start + trim:stop - trim + 1, column - search:column + search + 1]
    return bool(stripe.size and stripe.mean(axis=0).max() >= 0.68)
