"""Brick detection on one captured O3R frame (top-down / close-up view from the wrist).

OpenCV proposes top-face regions from the image (amplitude edges, depth edges, surface
normals); the matching XYZ points of the SAME frame then give each candidate's centre,
top-face height, yaw angle and tilt. Every candidate carries its own warnings, so uncertain or
incomplete ones are shown to the operator instead of being silently dropped.

Pure numpy + OpenCV, no server or camera code: this module can later run on the VPU.
All results are in the camera (O3R user) frame, mm / deg.
"""
import math
from dataclasses import dataclass, field

import cv2
import numpy as np

HARD = 'reject'
SOFT = 'uncertain'


@dataclass
class Candidate:
    index: int
    status: str                       # ok | uncertain | reject
    warnings: list                    # [(level, code, text)]
    outline_px: list                  # polygon [[u, v], ...] (minimum-area rectangle of the top face)
    contour_px: list                  # traced outline of the region
    centre_px: list
    axis_px: list                     # [[u, v], [u, v]] centre -> along the long side
    cam_T_brick: np.ndarray           # 4x4 mm: top-face centre, z out of the face (toward camera), x along long side
    length_mm: float
    width_mm: float
    height_above_table_mm: float      # nan when the table is not visible
    tilt_deg: float                   # top face vs table normal (or vs camera axis without table)
    plane_rms_mm: float
    valid_depth: float                # share of the outline with valid depth
    edge_support: float               # share of the outline backed by an image or depth edge
    n_points: int
    area_px: int
    touches_border: bool
    score: float = 0.0
    yolo: dict = None                 # cross-check with the YOLO detector (None = YOLO off)

    def to_json(self):
        T = self.cam_T_brick
        return {
            'index': self.index, 'status': self.status,
            'warnings': [{'level': l, 'code': c, 'text': t} for l, c, t in self.warnings],
            'outline_px': self.outline_px, 'contour_px': self.contour_px,
            'centre_px': self.centre_px, 'axis_px': self.axis_px,
            'centre_cam_mm': _r(T[:3, 3]), 'normal_cam': _r(T[:3, 2], 4), 'long_axis_cam': _r(T[:3, 0], 4),
            'cam_T_brick': [_r(row, 5) for row in T],
            'length_mm': round(self.length_mm, 1), 'width_mm': round(self.width_mm, 1),
            'height_above_table_mm': None if math.isnan(self.height_above_table_mm) else round(self.height_above_table_mm, 1),
            'tilt_deg': round(self.tilt_deg, 2), 'plane_rms_mm': round(self.plane_rms_mm, 2),
            'valid_depth': round(self.valid_depth, 3), 'edge_support': round(self.edge_support, 3),
            'n_points': self.n_points, 'area_px': self.area_px, 'touches_border': self.touches_border,
            'score': round(self.score, 3), 'yolo': self.yolo,
        }


@dataclass
class DetectionResult:
    candidates: list
    table_visible: bool
    table: dict = field(default_factory=dict)       # point / normal (camera frame mm), rms, inlier share
    image_warnings: list = field(default_factory=list)
    valid_share: float = 0.0
    debug: dict = field(default_factory=dict)
    yolo: dict = None                 # YOLO status, boxes and matches (None = not run)

    def to_json(self):
        return {'candidates': [c.to_json() for c in self.candidates], 'table_visible': self.table_visible,
                'table': self.table, 'image_warnings': [{'level': l, 'code': c, 'text': t} for l, c, t in self.image_warnings],
                'valid_share': round(self.valid_share, 3), 'yolo': self.yolo,
                'frame': 'camera (O3R head frame)', 'units': 'mm, deg'}


def _r(v, nd=2):
    return [round(float(x), nd) for x in np.asarray(v, float).reshape(-1)]


# --------------------------------------------------------------------------------- helpers
def _pixel_angle(P, valid):
    """Angle between neighbouring pixel rays, measured from the data (no lens model needed)."""
    ok = valid[:, 1:] & valid[:, :-1]
    if ok.sum() < 20:
        return math.radians(60.0 / 224)
    a, b = P[:, 1:][ok], P[:, :-1][ok]
    c = np.einsum('ij,ij->i', a, b) / (np.linalg.norm(a, axis=1) * np.linalg.norm(b, axis=1))
    return float(np.median(np.arccos(np.clip(c, -1, 1))))


def fit_plane(P):
    c = P.mean(0)
    _, s, Vt = np.linalg.svd(P - c, full_matrices=False)
    return c, Vt[2], float(s[2] / math.sqrt(max(1, len(P))))


def ransac_plane(P, thresh_mm=6.0, iters=250, seed=0):
    rng = np.random.default_rng(seed)
    n = len(P)
    best, best_n = None, 0
    for _ in range(iters):
        a, b, c = P[rng.choice(n, 3, replace=False)]
        nrm = np.cross(b - a, c - a)
        L = np.linalg.norm(nrm)
        if L < 1e-6:
            continue
        nrm /= L
        cnt = int((np.abs((P - a) @ nrm) < thresh_mm).sum())
        if cnt > best_n:
            best, best_n = (a, nrm), cnt
    if best is None:
        return None
    a, nrm = best
    inl = np.abs((P - a) @ nrm) < thresh_mm
    c0, nrm, rms = fit_plane(P[inl])
    return c0, nrm, rms


def amplitude_u8(amp, valid):
    """Amplitude -> 8-bit image for display and edges (log scale, robust range)."""
    a = np.where(valid, np.log1p(np.maximum(np.nan_to_num(amp), 0) * 1000.0), 0.0)
    if valid.any():
        lo, hi = np.percentile(a[valid], [2, 98])
    else:
        lo, hi = 0.0, 1.0
    return np.clip((a - lo) / max(hi - lo, 1e-9) * 255, 0, 255).astype(np.uint8)


def depth_u8(rng_mm, valid):
    if not valid.any():
        return np.zeros(rng_mm.shape, np.uint8)
    lo, hi = np.percentile(rng_mm[valid], [2, 98])
    img = np.clip((hi - rng_mm) / max(hi - lo, 1e-9) * 255, 0, 255)       # near = bright
    return np.where(valid, img, 0).astype(np.uint8)


def _fill_invalid(img, valid):
    """Nearest-ish fill of invalid pixels so gradients don't jump at holes."""
    out = img.astype(np.float32).copy()
    if valid.all() or not valid.any():
        return out
    inv = (~valid).astype(np.uint8)
    return cv2.inpaint(np.nan_to_num(out), inv, 2, cv2.INPAINT_NS) if out.dtype == np.uint8 else _fill_f(out, valid)


def _fill_f(out, valid):
    med = float(np.median(out[valid]))
    o = np.where(valid, out, med).astype(np.float32)
    blur = cv2.blur(np.where(valid, out, 0).astype(np.float32), (5, 5))
    wsum = cv2.blur(valid.astype(np.float32), (5, 5))
    est = np.where(wsum > 0.05, blur / np.maximum(wsum, 1e-6), med)
    return np.where(valid, o, est).astype(np.float32)


def surface_normals(P, valid):
    """Per-pixel normals (camera frame) from neighbouring XYZ points."""
    Q = np.stack([_fill_f(P[..., k], valid) for k in range(3)], -1)
    Q = cv2.blur(Q, (3, 3))
    du = np.zeros_like(Q)
    dv = np.zeros_like(Q)
    du[:, 1:-1] = Q[:, 2:] - Q[:, :-2]
    dv[1:-1] = Q[2:] - Q[:-2]
    n = np.cross(du, dv)
    L = np.linalg.norm(n, axis=2, keepdims=True)
    return n / np.maximum(L, 1e-9)


def _edge_support(poly, edges, shape, samples=120, tol_px=2):
    H, W = shape
    dil = cv2.dilate(edges.astype(np.uint8), np.ones((2 * tol_px + 1, 2 * tol_px + 1), np.uint8))
    pts = np.asarray(poly, float)
    hits = tot = 0
    per = sum(np.linalg.norm(pts[(i + 1) % len(pts)] - pts[i]) for i in range(len(pts)))
    for i in range(len(pts)):
        a, b = pts[i], pts[(i + 1) % len(pts)]
        k = max(2, int(samples * np.linalg.norm(b - a) / max(per, 1e-9)))
        for s in np.linspace(0, 1, k, endpoint=False):
            u, v = a + (b - a) * s
            ui, vi = int(round(u)), int(round(v))
            if 0 <= ui < W and 0 <= vi < H:
                tot += 1
                hits += int(dil[vi, ui] > 0)
    return hits / tot if tot else 0.0


# ------------------------------------------------------------------------------------ main
def detect(xyz_m, amplitude, confidence, brick, det, unit='m'):
    """xyz_m: HxWx3 (O3R user frame), amplitude HxW, confidence HxW (bit 0 = invalid).
    brick: dict(length_mm, width_mm, height_mm); det: detection settings dict."""
    scale = {'m': 1000.0, 'mm': 1.0}[unit]
    P = np.nan_to_num(np.asarray(xyz_m, float)) * scale
    H, W = P.shape[:2]
    valid = np.all(np.isfinite(np.asarray(xyz_m, float)), axis=2) & (np.linalg.norm(P, axis=2) > 1.0)
    if confidence is not None:
        valid &= (np.asarray(confidence).astype(np.int64) & 1) == 0
    image_warnings = []
    valid_share = float(valid.mean())
    if valid.sum() < 200:
        return DetectionResult([], False, {}, [(HARD, 'no_depth', f'only {int(valid.sum())} valid depth pixels: '
                                                 'check the camera is in RUN state and not too close')], valid_share)
    if valid_share < 0.5:
        image_warnings.append((SOFT, 'low_depth', f'only {valid_share:.0%} of the pixels have valid depth'))

    rng = np.linalg.norm(P, axis=2)
    Lb, Wb, Hb = float(brick['length_mm']), float(brick['width_mm']), float(brick['height_mm'])

    # ---- table: the farthest large plane (the dominant plane may be a brick top when close)
    idx = np.flatnonzero(valid.reshape(-1))
    sub = P.reshape(-1, 3)[idx[np.random.default_rng(1).permutation(len(idx))[:6000]]]
    planes = []
    rest = sub
    for k in range(3):
        if len(rest) < 150:
            break
        pl = ransac_plane(rest, seed=k)
        if pl is None:
            break
        c0, nrm, rms = pl
        if nrm @ (-c0) < 0:
            nrm = -nrm                                    # normal toward the camera
        on = np.abs((rest - c0) @ nrm) < 8.0
        share = on.sum() / len(sub)
        if share < 0.06:
            break
        planes.append({'point': c0, 'normal': nrm, 'rms': rms, 'share': float(share),
                       'dist': float(abs(c0 @ nrm))})
        rest = rest[~on]
    table = None
    if planes:
        # the farthest large plane is the table (when close, the biggest plane can be a brick top)
        table = max(planes, key=lambda p: p['dist'])
    h = np.full((H, W), np.nan)
    table_visible = False
    if table is not None:
        h = (P - table['point']) @ table['normal']
        h[~valid] = np.nan
        above = valid & (h > float(det['min_height_above_table_mm']))
        table_visible = len(planes) > 1 or above.sum() > float(det['min_area_px'])
    normals = surface_normals(P, valid)

    # ---- edges
    a8 = amplitude_u8(amplitude, valid)
    a8b = cv2.GaussianBlur(_fill_f(a8.astype(np.float32), valid).astype(np.uint8), (3, 3), 0)
    med = float(np.median(a8b[valid])) if valid.any() else 100.0
    canny = cv2.Canny(a8b, int(max(10, 0.66 * med)), int(min(255, max(30, 1.33 * med)))) > 0
    rf = _fill_f(rng, valid)
    dj = float(det['depth_edge_mm'])
    dedge = np.zeros((H, W), bool)
    dedge[:, 1:] |= np.abs(rf[:, 1:] - rf[:, :-1]) > dj
    dedge[1:] |= np.abs(rf[1:] - rf[:-1]) > dj
    dedge |= ~valid & cv2.dilate(valid.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)
    edges = canny | dedge

    # ---- top-face pixels
    if table_visible:
        up = table['normal']
        cos_n = np.abs(normals @ up)
        top = valid & (h > float(det['min_height_above_table_mm'])) & (cos_n > math.cos(math.radians(30)))
    else:
        image_warnings.append((SOFT, 'no_table', 'table not visible: top-face height above the table is unknown '
                                                 'and tilt is measured against the camera axis'))
        up = np.array([-1.0, 0.0, 0.0])
        if table is not None:
            # the only plane we see: take its inliers as the top-face candidates
            top = valid & (np.abs((P - table['point']) @ table['normal']) < 8.0)
            up = table['normal']
        else:
            top = valid.copy()
    seg = top & ~cv2.dilate(dedge.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)
    seg &= ~canny
    seg = cv2.morphologyEx(seg.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)).astype(bool)
    n_lab, lab, stats, _ = cv2.connectedComponentsWithStats(seg.astype(np.uint8), connectivity=4)

    cands = []
    bp = int(det['border_px'])
    for li in range(1, n_lab):
        if stats[li, cv2.CC_STAT_AREA] < int(det['min_area_px']) * 0.5:
            continue
        comp = lab == li
        comp = (cv2.dilate(comp.astype(np.uint8), np.ones((3, 3), np.uint8), iterations=2).astype(bool) & top) | comp
        area = int(comp.sum())
        if area < int(det['min_area_px']):
            continue
        c = _measure(comp, P, valid, h, up, edges, (H, W), Lb, Wb, Hb, det, bp, table_visible)
        if c is None:
            continue
        if not table_visible and (area > 0.6 * H * W or (Lb and c.length_mm > 2.5 * Lb and c.width_mm > 2.5 * Wb)):
            # one large plane filling the view with nothing on it: background, not a brick
            image_warnings.append((SOFT, 'single_plane', 'only one flat surface in view and nothing on it: '
                                                         'empty table, or the camera is too close to a brick'))
            continue
        cands.append(c)
    # order: ok first, then uncertain, then rejected; within a status by score
    rank = {'ok': 0, SOFT: 1, HARD: 2}
    cands.sort(key=lambda c: (rank[c.status], -c.score))
    for i, c in enumerate(cands):
        c.index = i
    if not cands:
        image_warnings.append((HARD, 'no_candidates', 'no brick top face found in this frame'))
    tinfo = {}
    if table is not None:
        tinfo = {'point_cam_mm': _r(table['point']), 'normal_cam': _r(table['normal'], 4),
                 'rms_mm': round(table['rms'], 2), 'share': round(table['share'], 3),
                 'distance_mm': round(table['dist'], 1), 'is_table': table_visible}
    return DetectionResult(cands, table_visible, tinfo, image_warnings, valid_share,
                           {'edges': edges, 'top': top, 'amp8': a8})


def _measure(comp, P, valid, h, up, edges, shape, Lb, Wb, Hb, det, bp, table_visible):
    H, W = shape
    warns = []
    m = comp & valid
    S = P[m]
    if len(S) < 30:
        return None
    c, nrm, rms = fit_plane(S)
    # second pass: drop outliers (edge pixels mixing with the table)
    keep = np.abs((S - c) @ nrm) < max(6.0, 3 * rms)
    if keep.sum() > 30:
        S = S[keep]
        c, nrm, rms = fit_plane(S)
    if nrm @ up < 0:
        nrm = -nrm
    # grow back to the true face boundary: points near the fitted plane around the region
    # (the normal / edge filters above erode the face by 1-3 pixels)
    grow = cv2.dilate(comp.astype(np.uint8), np.ones((3, 3), np.uint8), iterations=3).astype(bool) & valid
    G = P[grow]
    on = np.abs((G - c) @ nrm) < max(5.0, 3 * rms)
    # stay connected to the region: keep only pixels of the grown mask that are on the plane
    gm = np.zeros(comp.shape, bool)
    gm[grow] = on
    n_g, lab_g = cv2.connectedComponents(gm.astype(np.uint8), connectivity=4)
    if n_g > 1:
        ids, cnt = np.unique(lab_g[comp & gm], return_counts=True)
        ids, cnt = ids[ids > 0], cnt[ids > 0]
        if len(ids):
            comp = lab_g == ids[np.argmax(cnt)]
            m = comp & valid
            S = P[m]
    tilt = math.degrees(math.acos(min(1.0, abs(float(nrm @ up)))))
    # in-plane basis, PCA for the long axis
    e1 = np.cross(up if abs(up @ nrm) < 0.99 else np.array([0, 0, 1.0]), nrm)
    if np.linalg.norm(e1) < 1e-6:
        e1 = np.cross([0, 1.0, 0], nrm)
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(nrm, e1)
    Q = np.column_stack([(S - c) @ e1, (S - c) @ e2])
    ev, V = np.linalg.eigh(Q.T @ Q)
    major = V[:, 1]
    xa = major[0] * e1 + major[1] * e2
    ya = np.cross(nrm, xa)
    lu, lv = (S - c) @ xa, (S - c) @ ya
    # extents: robust ends plus one pixel footprint (points sit at pixel centres)
    pix = float(np.median(np.linalg.norm(S, axis=1))) * _pixel_angle(P, valid)
    lo_u, hi_u = np.percentile(lu, [0.5, 99.5])
    lo_v, hi_v = np.percentile(lv, [0.5, 99.5])
    length = float(hi_u - lo_u + pix)
    width = float(hi_v - lo_v + pix)
    centre = c + xa * (hi_u + lo_u) / 2 + ya * (hi_v + lo_v) / 2
    # make x point to the image right-ish half consistently (yaw is mod 180 anyway)
    if xa[1] > 0:                      # camera +Y is image left; prefer x toward image right
        xa, ya = -xa, -ya
    T = np.eye(4)
    T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = xa, np.cross(nrm, xa), nrm, centre
    hgt = float(np.nanmedian(h[m])) if table_visible else float('nan')

    # image geometry
    cnts, _ = cv2.findContours(comp.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    cnt = max(cnts, key=cv2.contourArea)
    rect = cv2.minAreaRect(cnt)
    box = cv2.boxPoints(rect)
    poly = cv2.approxPolyDP(cnt, 1.5, True).reshape(-1, 2)
    vs, us = np.nonzero(comp)
    touches = bool(us.min() <= bp or vs.min() <= bp or us.max() >= W - 1 - bp or vs.max() >= H - 1 - bp)
    rect_mask = np.zeros((H, W), np.uint8)
    cv2.fillPoly(rect_mask, [np.round(box).astype(np.int32)], 1)
    rect_mask = rect_mask.astype(bool)
    vd = float(valid[rect_mask].mean()) if rect_mask.any() else 0.0
    es = _edge_support(box, edges, (H, W))

    # pixel of the centre and of a point along the long axis
    idx = np.flatnonzero(m.reshape(-1))
    Pm = P.reshape(-1, 3)[idx]

    def px_of(X):
        j = idx[int(np.argmin(np.linalg.norm(Pm - X, axis=1)))]
        return [int(j % W), int(j // W)]
    cpx = px_of(centre)
    apx = px_of(centre + xa * length * 0.35)

    # ---- checks
    tol = float(det['size_tol_mm'])
    if touches:
        warns.append((SOFT, 'incomplete', 'top face is cut off by the image edge: size and centre may be wrong'))
    if vd < float(det['min_valid_depth']):
        warns.append((HARD, 'insufficient_depth', f'only {vd:.0%} of the outline has valid depth'))
    if len(S) < 60:
        warns.append((HARD, 'few_points', f'only {len(S)} depth points on the top face'))
    if rms > float(det['max_plane_rms_mm']):
        warns.append((SOFT, 'uneven_top', f'top face is not flat ({rms:.1f} mm rms): noisy depth or not one brick'))
    if tilt > float(det['max_tilt_deg']):
        warns.append((SOFT, 'tilt', f'top face tilted {tilt:.1f} deg (limit {det["max_tilt_deg"]:g})'))
    if es < float(det['min_edge_support']):
        warns.append((SOFT, 'unclear_edges', f'only {es:.0%} of the outline is backed by a visible edge'))
    if Lb and Wb:
        dl, dw = length - Lb, width - Wb
        if abs(dl) > tol or abs(dw) > tol:
            if length > 1.6 * Lb or width > 1.6 * Wb:
                why = 'larger than one brick: maybe several bricks touching'
            elif length < Lb - tol or width < Wb - tol:
                why = 'smaller than a brick: partly hidden, cut off, or not a brick'
            else:
                why = 'size differs from the configured brick'
            warns.append((SOFT, 'size', f'top face {length:.0f} x {width:.0f} mm vs brick {Lb:g} x {Wb:g} mm: {why}'))
    if table_visible and Hb and abs(hgt - Hb) > tol:
        warns.append((SOFT, 'height', f'top face {hgt:.0f} mm above the table, a brick is {Hb:g} mm '
                                      '(stacked, tilted, or not a brick)'))
    status = 'ok'
    if any(l == SOFT for l, _, _ in warns):
        status = SOFT
    if any(l == HARD for l, _, _ in warns):
        status = HARD
    score = (min(1.0, es / 0.8) * 0.35 + vd * 0.25 + max(0.0, 1 - rms / 6) * 0.15
             + max(0.0, 1 - tilt / 20) * 0.1
             + (max(0.0, 1 - (abs(length - Lb) + abs(width - Wb)) / 100) if Lb and Wb else 0.5) * 0.15)
    if touches:
        score *= 0.7
    return Candidate(0, status, warns, [[round(float(x), 1), round(float(y), 1)] for x, y in box],
                     [[int(x), int(y)] for x, y in poly], cpx, [cpx, apx], T, length, width, hgt, tilt,
                     rms, vd, es, int(len(S)), int(comp.sum()), touches, float(score))
