#!/usr/bin/env python3
"""ifm O3R225 (3D time-of-flight head on the O3R VPU / Jetson) -> brick pose for cam2robot.

The O3R gives a point cloud (XYZ image, metres, 224 x 172 for the O3R225) plus a confidence
image. This module turns that cloud into a brick pose:

    import cam2robot as c2r, o3r
    xyz, conf = o3r.grab_cloud(port='port2')      # needs ifm3dpy; IP from $IFM3D_IP
    det = o3r.find_brick(xyz, cfg, calib=calib, confidence=conf)      # base-frame pose of the brick top
    picker.pick_and_drop(base_T_obj=det.base_T_obj)

Without a calibration, find_brick_cam() finds the table plane itself and returns the brick's
top-centre in the CAMERA frame: that is what you record for the point calibration.

The cloud's frame is whatever the VPU outputs (the head frame changed by its
extrinsicHeadToUser setting). This code does not assume an axis convention: the calibration
absorbs it. Calibrate AFTER you have set extrinsicHeadToUser, and do not change it afterwards.
"""
import math
from dataclasses import dataclass

import numpy as np

import cam2robot as c2r


@dataclass
class Detection:
    T: np.ndarray            # 4x4 mm: brick top-centre, z up (away from table), x along the long side
    frame: str               # 'base' or 'camera'
    n_points: int            # top-face points used
    size_mm: tuple           # measured top-face length, width (mm)
    tilt_deg: float          # top face tilt from the table plane
    height_mm: float         # top face height above the table
    n_candidates: int        # how many brick-sized blobs were seen
    table_tilt_deg: float = float('nan')   # base frame only: how tilted the table looks (calibration check)
    table_dz_mm: float = float('nan')      # base frame only: measured minus configured table height
    T_table: np.ndarray = None             # camera frame only: brick pose in a frame on the table plane
                                           # (z up); use it to compare two placements in mm / deg

    @property
    def base_T_obj(self):
        if self.frame != 'base':
            raise ValueError('this detection is in the camera frame; use find_brick() with a calibration')
        return self.T

    @property
    def point(self):
        return [float(v) for v in self.T[:3, 3]]

    def __str__(self):
        p = self.point
        return (f'brick top in {self.frame} frame at ({p[0]:.1f}, {p[1]:.1f}, {p[2]:.1f}) mm, '
                f'{self.size_mm[0]:.0f} x {self.size_mm[1]:.0f} mm, {self.height_mm:.0f} mm above table, '
                f'tilt {self.tilt_deg:.1f} deg, {self.n_points} pts, {self.n_candidates} blob(s)'
                + (f'; table {self.table_tilt_deg:.1f} deg / {self.table_dz_mm:+.1f} mm' if self.frame == 'base' else ''))


class NotFound(RuntimeError):
    pass


# ------------------------------------------------------------------------------------------
# Camera access (ifm3dpy); everything else works on plain numpy arrays.
# ------------------------------------------------------------------------------------------
def grab_cloud(ip=None, port='port2', timeout_ms=3000):
    """One frame from an O3R head: (xyz HxWx3 metres, confidence HxW). Needs `pip install ifm3dpy`
    on the machine that can reach the VPU (the Jetson or a PC on its network). port is the VPU
    port the O3R225 is plugged into (port2 / port3 for 3D heads)."""
    from ifm3dpy.device import O3R
    from ifm3dpy.framegrabber import FrameGrabber, buffer_id
    ip = ip or c2r.CAMERA_IP
    dev = O3R(ip)
    fg = FrameGrabber(dev, pcic_port=dev.port(port).pcic_port)
    fg.start([buffer_id.XYZ, buffer_id.CONFIDENCE_IMAGE])
    try:
        res = fg.wait_for_frame().wait_for(timeout_ms)      # ifm3dpy 1.6: (ok, frame)
        ok, frame = res if isinstance(res, tuple) else (res, None)
        if not ok:
            raise TimeoutError(f'no frame from the O3R on {ip} {port} within {timeout_ms} ms '
                               '(is the head in RUN state?)')
        return np.asarray(frame.get_buffer(buffer_id.XYZ)), np.asarray(frame.get_buffer(buffer_id.CONFIDENCE_IMAGE))
    finally:
        fg.stop().wait()


def clean_cloud(xyz, confidence=None, unit='m', max_range_mm=4000.0):
    """HxWx3 or Nx3 -> Nx3 mm of valid points (drops NaN, zeros, out of range, and pixels whose
    confidence bit 0 is set, which the O3R uses for 'invalid')."""
    P = np.asarray(xyz, float).reshape(-1, 3) * {'m': 1000.0, 'mm': 1.0}[unit]
    ok = np.all(np.isfinite(P), axis=1) & (np.linalg.norm(P, axis=1) > 1.0)
    ok &= np.linalg.norm(P, axis=1) < max_range_mm
    if confidence is not None:
        ok &= (np.asarray(confidence).reshape(-1).astype(np.int64) & 1) == 0
    return P[ok]


# ------------------------------------------------------------------------------------------
# Geometry
# ------------------------------------------------------------------------------------------
def fit_plane(P):
    """Least-squares plane: (centroid, unit normal, rms mm)."""
    c = P.mean(0)
    _, s, Vt = np.linalg.svd(P - c, full_matrices=False)
    return c, Vt[2], float(s[2] / math.sqrt(len(P)))


def ransac_plane(P, thresh_mm=8.0, iters=300, seed=0):
    """Dominant plane (the table). Returns (point, unit normal, inlier mask)."""
    rng = np.random.default_rng(seed)
    best = None
    n = len(P)
    if n < 50:
        raise NotFound(f'only {n} valid points in the cloud')
    for _ in range(iters):
        a, b, c = P[rng.choice(n, 3, replace=False)]
        nrm = np.cross(b - a, c - a)
        L = np.linalg.norm(nrm)
        if L < 1e-6:
            continue
        nrm /= L
        inl = np.abs((P - a) @ nrm) < thresh_mm
        if best is None or inl.sum() > best.sum():
            best = inl
    c0, nrm, _ = fit_plane(P[best])
    inl = np.abs((P - c0) @ nrm) < thresh_mm
    c0, nrm, _ = fit_plane(P[inl])
    return c0, nrm, inl


def _clusters_2d(xy, cell_mm=10.0, min_pts=20):
    """Connected blobs on an occupancy grid. Returns a list of index arrays, largest first."""
    if len(xy) == 0:
        return []
    ij = np.floor((xy - xy.min(0)) / cell_mm).astype(np.int64)
    keys = ij[:, 0] * 1_000_003 + ij[:, 1]
    cells = {}
    for idx, k in enumerate(keys):
        cells.setdefault(int(k), []).append(idx)
    seen, out = set(), []
    for k in cells:
        if k in seen:
            continue
        stack, members = [k], []
        seen.add(k)
        while stack:
            q = stack.pop()
            members.extend(cells[q])
            i, j = divmod(q, 1_000_003)
            for di in (-1, 0, 1):
                for dj in (-1, 0, 1):
                    nb = (i + di) * 1_000_003 + (j + dj)
                    if nb in cells and nb not in seen:
                        seen.add(nb)
                        stack.append(nb)
        if len(members) >= min_pts:
            out.append(np.array(members))
    return sorted(out, key=len, reverse=True)


def _top_face(Q, table_z, cfg, region=None, size_tol_mm=40.0):
    """Q: Nx3 mm in a frame with z up and the table at z=table_z. Finds the brick's top face."""
    h = cfg.brick_height_mm
    band = (Q[:, 2] > table_z + 0.5 * h) & (Q[:, 2] < table_z + h + cfg.z_tolerance_mm)
    if region is not None:
        (x0, y0), r = region
        band &= (np.abs(Q[:, 0] - x0) <= r) & (np.abs(Q[:, 1] - y0) <= r)
    top = Q[band]
    if len(top) < 20:
        raise NotFound(f'no brick: only {len(top)} points between {0.5 * h:.0f} and '
                       f'{h + cfg.z_tolerance_mm:.0f} mm above the table' + (' in the pick region' if region else ''))
    blobs = _clusters_2d(top[:, :2])
    if not blobs:
        raise NotFound('points above the table, but no blob big enough to be a brick')
    S = top[blobs[0]]
    # keep the highest layer of the blob (sides of the brick seen at an angle sit lower)
    zt = np.percentile(S[:, 2], 90)
    S = S[S[:, 2] > zt - 15.0]
    c, nrm, _ = fit_plane(S)
    if nrm[2] < 0:
        nrm = -nrm
    tilt = math.degrees(math.acos(min(1.0, abs(nrm[2]))))
    xy = S[:, :2] - S[:, :2].mean(0)
    w, V = np.linalg.eigh(xy.T @ xy)
    major = V[:, 1]
    yaw = math.atan2(major[1], major[0])
    u = np.array([math.cos(yaw), math.sin(yaw)])
    v = np.array([-u[1], u[0]])
    lu, lv = xy @ u, xy @ v
    length, width = float(np.ptp(lu)), float(np.ptp(lv))
    # centre of the face = middle of its extent (robust to uneven point density)
    centre_xy = S[:, :2].mean(0) + u * (lu.max() + lu.min()) / 2 + v * (lv.max() + lv.min()) / 2
    centre = np.array([centre_xy[0], centre_xy[1], float(np.median(S[:, 2]))])
    x_ax = np.array([u[0], u[1], 0.0])
    x_ax -= nrm * (x_ax @ nrm)
    x_ax /= np.linalg.norm(x_ax)
    R = np.column_stack([x_ax, np.cross(nrm, x_ax), nrm])
    L, W = cfg.brick_length_mm, cfg.brick_width_mm
    if L and W and (abs(length - L) > size_tol_mm or abs(width - W) > size_tol_mm):
        raise NotFound(f'blob is {length:.0f} x {width:.0f} mm, a brick is {L:g} x {W:g}: not a (single, whole) brick')
    return c2r.to_T(R, centre), len(S), (length, width), tilt, float(centre[2] - table_z), len(blobs)


# ------------------------------------------------------------------------------------------
# Public
# ------------------------------------------------------------------------------------------
def check_table(Q, cfg, max_tilt_deg=3.0, max_dz_mm=15.0):
    """The table seen through the calibration must be level and at its configured height. A
    calibration rotation error shows up as a tilted table, a translation error as a height
    offset. Returns (tilt_deg, dz_mm); raises NotFound with the reason if off."""
    z0, h = cfg.pick_surface_z_mm, cfg.brick_height_mm
    (x0, y0), r = cfg.pick_xy_mm, cfg.pick_region_mm + 150.0
    m = (Q[:, 2] > z0 - 100) & (Q[:, 2] < z0 + 0.4 * h) & (np.abs(Q[:, 0] - x0) <= r) & (np.abs(Q[:, 1] - y0) <= r)
    if m.sum() < 100:
        raise NotFound(f'cannot see the table around the pick area ({int(m.sum())} points): '
                       'check the calibration and that the camera looks at the pick table')
    c0, nrm, inl = ransac_plane(Q[m], thresh_mm=8.0, iters=150)
    tilt = math.degrees(math.acos(min(1.0, abs(float(nrm[2])))))
    near = np.array([x0, y0])
    dz = float(c0[2] + (nrm[0] * (c0[0] - near[0]) + nrm[1] * (c0[1] - near[1])) / nrm[2] - z0) if abs(nrm[2]) > 1e-6 else 1e9
    if tilt > max_tilt_deg or abs(dz) > max_dz_mm:
        raise NotFound(f'the table looks {tilt:.1f} deg tilted and {dz:+.0f} mm off its height '
                       f'(limits {max_tilt_deg:g} deg, {max_dz_mm:g} mm): the camera calibration looks wrong')
    return tilt, dz


def find_brick(xyz, cfg, calib, flange_posx=None, confidence=None, unit='m', table_check=True):
    """Brick top-face pose in the robot BASE frame, searched in the pick region on the known
    table height. eye_in_hand: flange_posx is the robot pose when the frame was captured.
    table_check: refuse (NotFound) when the table itself looks tilted or at the wrong height,
    which means the calibration is off."""
    P = clean_cloud(xyz, confidence, unit)
    Tb = c2r.cam_to_base(np.eye(4), calib, flange_posx)
    Q = (Tb[:3, :3] @ P.T).T + Tb[:3, 3]
    tt, dz = check_table(Q, cfg) if table_check else (float('nan'), float('nan'))
    T, n, size, tilt, height, nb = _top_face(Q, cfg.pick_surface_z_mm, cfg,
                                             region=(cfg.pick_xy_mm, cfg.pick_region_mm))
    return Detection(T, 'base', n, size, tilt, height, nb, tt, dz)


def find_brick_cam(xyz, cfg, confidence=None, unit='m'):
    """Brick top-face pose in the CAMERA frame, without any calibration: the table is the
    dominant plane in view. Use it to record calibration points (Detection.point)."""
    P = clean_cloud(xyz, confidence, unit)
    c0, nrm, _ = ransac_plane(P)
    if nrm @ (np.zeros(3) - c0) < 0:      # normal toward the camera side = up
        nrm = -nrm
    x = np.cross([0.0, 1.0, 0.0], nrm)
    if np.linalg.norm(x) < 1e-6:
        x = np.cross([1.0, 0.0, 0.0], nrm)
    x /= np.linalg.norm(x)
    T_cam_tab = c2r.to_T(np.column_stack([x, np.cross(nrm, x), nrm]), c0)
    T_tab_cam = c2r.inv_T(T_cam_tab)
    Q = (T_tab_cam[:3, :3] @ P.T).T + T_tab_cam[:3, 3]
    T, n, size, tilt, height, nb = _top_face(Q, 0.0, cfg)
    return Detection(T_cam_tab @ T, 'camera', n, size, tilt, height, nb, T_table=T)


# ------------------------------------------------------------------------------------------
# Simulated camera (for the simulator and tests): ray-cast a table with one brick.
# ------------------------------------------------------------------------------------------
FOV = {'O3R225': (60.0, 45.0), 'O3R222': (105.0, 78.0)}     # datasheet fields of view, deg


def synthetic_cloud(T_base_cam, brick_xy, brick_yaw, size=(200.0, 100.0, 80.0), table_z=300.0,
                    noise_mm=2.0, w=224, h=172, fov=(60.0, 45.0), seed=None):
    """O3R-like cloud (metres, camera frame; the camera looks along its own +X, ifm style) of a
    flat table at table_z with one brick. Returns (xyz HxWx3, confidence HxW)."""
    rng = np.random.default_rng(seed)
    u = np.tan(np.radians(np.linspace(-fov[0] / 2, fov[0] / 2, w)))
    v = np.tan(np.radians(np.linspace(-fov[1] / 2, fov[1] / 2, h)))
    U, V = np.meshgrid(u, v)
    d = np.stack([np.ones_like(U), -U, -V], -1).reshape(-1, 3) @ np.asarray(T_base_cam)[:3, :3].T
    o = np.asarray(T_base_cam)[:3, 3]
    t = np.full(len(d), np.inf)
    with np.errstate(divide='ignore', invalid='ignore'):
        tt = (table_z - o[2]) / d[:, 2]
        t = np.where(tt > 0, tt, t)
        Rb = c2r.rot_z(brick_yaw)
        ob = Rb.T @ (o - np.array([brick_xy[0], brick_xy[1], table_z]))
        db = d @ Rb
        lo = np.array([-size[0] / 2, -size[1] / 2, 0.0])
        hi = np.array([size[0] / 2, size[1] / 2, size[2]])
        t1, t2 = (lo - ob) / db, (hi - ob) / db
        tn = np.nanmax(np.minimum(t1, t2), axis=1)
        tf = np.nanmin(np.maximum(t1, t2), axis=1)
    hit = (tn <= tf) & (tn > 0)
    t = np.where(hit & (tn < t), tn, t)
    ok = np.isfinite(t)
    P = o + d * np.where(ok, t, 0)[:, None] + rng.normal(size=d.shape) * noise_mm
    Ti = c2r.inv_T(T_base_cam)
    cam = (Ti[:3, :3] @ P.T).T + Ti[:3, 3]
    cam[~ok] = 0
    return (cam / 1000.0).reshape(h, w, 3), np.where(ok, 0, 1).reshape(h, w)
