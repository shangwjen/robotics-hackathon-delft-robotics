"""2D + 3D fusion for the O3R222: the 3D brick estimate is projected into the head's 2D image with
the camera's own calibration (RGB_INFO: intrinsic model + extrinsicOpticToUser), then refined
against the 2D image edges (the 2D sensor has ~2.5x finer angular resolution than the 3D one).

Deductions made from both:
  * registration quality: do the 3D brick edges land on 2D image edges?
  * refined brick yaw / centre in the brick's top plane (the plane itself stays from 3D)
  * agreement check 2D vs 3D (flagged when they differ)

Frames: 3D XYZ in the head frame (this app removes the 3D port's extrinsicHeadToUser), m.
        The 2D port has its OWN extrinsicHeadToUser (usually zero) and its extrinsicOpticToUser refers to
        that port's user frame:  p_user2d = T_user2d_head p_head ; p_optic2d = inv(T_user2d_optic) p_user2d
"""
import math

import cv2
import numpy as np

from . import transforms as tf


# ------------------------------------------------------------------------- ifm camera models
def intrinsic_projection(model_id, p, X):
    """ifm intrinsic models (as in the ifm3d 2D-3D registration example). X: Nx3 in the optical
    frame (z forward), metres. Returns u, v (pixels)."""
    x, y, z = X[:, 0], X[:, 1], X[:, 2]
    fx, fy, mx, my, alpha = p[0], p[1], p[2], p[3], p[4]
    if int(model_id) == 2:                                    # fisheye
        k1, k2, k3, k4, theta_max = p[5], p[6], p[7], p[8], p[9]
        lxy = np.sqrt(x * x + y * y)
        theta = np.arctan2(lxy, z)
        phi = np.minimum(theta, theta_max) ** 2
        p_rad = 1 + phi * (k1 + phi * (k2 + phi * (k3 + phi * k4)))
        theta_s = p_rad * theta
        f_rad = np.where(lxy > 1e-12, theta_s / np.maximum(lxy, 1e-12), 0.0)
        xd, yd = f_rad * x, f_rad * y
    else:                                                     # 0: Bouguet (pinhole + distortion)
        k1, k2, k3, k4, k5 = p[5], p[6], p[7], p[8], p[9]
        xn, yn = x / z, y / z
        r2 = xn * xn + yn * yn
        rad = 1 + r2 * (k1 + r2 * (k2 + r2 * k5))
        xd, yd = xn * rad, yn * rad
        if k3 or k4:
            h2 = 2 * xn * yn
            xd = xd + k3 * h2 + k4 * (r2 + 2 * xn * xn)
            yd = yd + k3 * (r2 + 2 * yn * yn) + k4 * h2
    u = fx * (xd + alpha * yd) + mx - 0.5
    v = fy * yd + my - 0.5
    return u, v


def ext_to_T(e, order='xyz'):
    """extrinsicOpticToUser dict (transX..Z m, rotX..Z rad) -> T_user_optic (m).
    order 'xyz': R = Rx Ry Rz (ifm convention, verified on a live O3R222); 'zyx': R = Rz Ry Rx (fallback check)."""
    rx, ry, rz = (math.degrees(e.get(k, 0.0)) for k in ('rotX', 'rotY', 'rotZ'))
    R = tf.rot_x(rx) @ tf.rot_y(ry) @ tf.rot_z(rz) if order == 'xyz' else tf.rot_z(rz) @ tf.rot_y(ry) @ tf.rot_x(rx)
    return tf.to_T(R, [e.get('transX', 0.0), e.get('transY', 0.0), e.get('transZ', 0.0)])


def T_to_ext(T):
    """Inverse of ext_to_T(order='xyz'): R = Rx Ry Rz (used by the simulator)."""
    R = T[:3, :3]
    ry = math.asin(max(-1.0, min(1.0, R[0, 2])))
    if abs(R[0, 2]) < 0.999999:
        rx = math.atan2(-R[1, 2], R[2, 2])
        rz = math.atan2(-R[0, 1], R[0, 0])
    else:                                        # gimbal lock: put the whole turn into rx
        rz = 0.0
        M = R @ tf.rot_y(math.degrees(ry)).T
        rx = math.atan2(M[2, 1], M[1, 1])
    return {'transX': float(T[0, 3]), 'transY': float(T[1, 3]), 'transZ': float(T[2, 3]),
            'rotX': rx, 'rotY': ry, 'rotZ': rz}


def calib_from_rgb_info(info):
    """Plain dict from an ifm3dpy RGBInfoV1 object (field names differ a little between versions)."""
    ic = getattr(info, 'intrinsic_calibration', None) or getattr(info, 'intrinsic_calib', None)
    ex = getattr(info, 'extrinsic_optic_to_user', None) or getattr(info, 'extrinsic_optic_to_user_calib', None)
    params = list(getattr(ic, 'parameters', None) or getattr(ic, 'model_parameters', None) or [])
    def g(o, *names):
        for n in names:
            if hasattr(o, n):
                return float(getattr(o, n))
        return 0.0
    return {'model_id': int(getattr(ic, 'model_id', 0)), 'params': [float(v) for v in params],
            'ext': {'transX': g(ex, 'trans_x', 'transX'), 'transY': g(ex, 'trans_y', 'transY'),
                    'transZ': g(ex, 'trans_z', 'transZ'), 'rotX': g(ex, 'rot_x', 'rotX'),
                    'rotY': g(ex, 'rot_y', 'rotY'), 'rotZ': g(ex, 'rot_z', 'rotZ')}}


def project_head_points(P_head_m, calib, T_user_head, order='xyz'):
    T = tf.inv_T(ext_to_T(calib['ext'], order)) @ T_user_head
    X = P_head_m @ T[:3, :3].T + T[:3, 3]
    u, v = intrinsic_projection(calib['model_id'], calib['params'], X)
    return u, v, X[:, 2] > 0.01


# ------------------------------------------------------------------------- refinement
def _rect_samples(L, W, n=30):
    """Points along the 4 edges of an L x W rectangle (mm, brick top frame)."""
    s = np.linspace(-0.5, 0.5, n)
    e = [np.c_[s * L, np.full(n, W / 2)], np.c_[s * L, np.full(n, -W / 2)],
         np.c_[np.full(n, L / 2), s * W], np.c_[np.full(n, -L / 2), s * W]]
    q = np.vstack(e)
    return np.c_[q, np.zeros(len(q))]


def _edge_distance(gray):
    g = cv2.GaussianBlur(gray, (5, 5), 1.2)
    hi = max(30.0, float(np.percentile(cv2.Sobel(g, cv2.CV_32F, 1, 0) ** 2 + cv2.Sobel(g, cv2.CV_32F, 0, 1) ** 2, 97)) ** 0.5)
    edges = cv2.Canny(g, 0.4 * hi, hi)
    return cv2.distanceTransform((edges == 0).astype(np.uint8), cv2.DIST_L2, 3), edges


def refine(image, cam_T_brick_mm, brick, calib, T_user_head, settings=None):
    """Register the 3D brick top into the 2D image and refine its yaw / centre from the image edges.
    image: HxW(x3) uint8. Returns a dict (see keys) or {'error': ...}."""
    st = {'max_shift_mm': 20.0, 'max_yaw_deg': 6.0, 'good_mean_px': 2.5, 'good_share': 0.6,
          'agree_mm': 10.0, 'agree_deg': 3.0, **(settings or {})}
    if not calib or not calib.get('params') or len(calib['params']) < 10:
        return {'error': '2D calibration (RGB_INFO intrinsic / extrinsic) not available'}
    gray = image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    H, W = gray.shape
    dist, edges = _edge_distance(gray)
    Q = _rect_samples(float(brick['length_mm']), float(brick['width_mm']))
    T0 = np.asarray(cam_T_brick_mm, float)

    def pose(dyaw, dx, dy):
        return T0 @ tf.to_T(tf.rot_z(dyaw), [dx, dy, 0.0])

    def score_many(poses, order):
        pts = np.stack([(Q @ T[:3, :3].T + T[:3, 3]) / 1000.0 for T in poses])     # K x N x 3 (m)
        u, v, front = project_head_points(pts.reshape(-1, 3), calib, T_user_head, order)
        u, v, front = u.reshape(pts.shape[:2]), v.reshape(pts.shape[:2]), front.reshape(pts.shape[:2])
        inside = front & (u >= 0) & (u < W - 1) & (v >= 0) & (v < H - 1)
        d = np.full(u.shape, 15.0)
        ui, vi = np.clip(np.round(u).astype(int), 0, W - 1), np.clip(np.round(v).astype(int), 0, H - 1)
        d[inside] = np.minimum(dist[vi[inside], ui[inside]], 15.0)
        return d.mean(axis=1), (d <= 2.0).mean(axis=1), inside.mean(axis=1), u, v

    best = None
    for order in ('xyz', 'zyx'):
        cur = (0.0, 0.0, 0.0)
        for yaw_r, yaw_s, xy_r, xy_s in ((st['max_yaw_deg'], 1.0, st['max_shift_mm'], 4.0), (1.2, 0.2, 4.0, 0.8)):
            ys = cur[0] + np.arange(-yaw_r, yaw_r + 1e-9, yaw_s)
            xs = cur[1] + np.arange(-xy_r, xy_r + 1e-9, xy_s)
            zs = cur[2] + np.arange(-xy_r, xy_r + 1e-9, xy_s)
            grid = [(a, b, c) for a in ys for b in xs for c in zs]
            m, _, _, _, _ = score_many([pose(*g) for g in grid], order)
            cur = grid[int(np.argmin(m))]
        m, share, vis, u, v = score_many([pose(*cur), pose(0, 0, 0)], order)
        cand = {'order': order, 'delta': cur, 'mean_px': float(m[0]), 'share': float(share[0]), 'visible': float(vis[0]),
                'mean0_px': float(m[1]), 'share0': float(share[1]), 'uv': (u[0], v[0]), 'uv0': (u[1], v[1])}
        if best is None or cand['mean_px'] < best['mean_px']:
            best = cand
    dyaw, dx, dy = best['delta']
    T1 = pose(dyaw, dx, dy)
    # texture guard: on a real brick edge the image gradient points across the side; on bubble wrap,
    # cables or texture it points anywhere. Share of outline samples with a strong, perpendicular gradient.
    g = cv2.GaussianBlur(gray, (5, 5), 1.2).astype(np.float32)
    gx, gy = cv2.Sobel(g, cv2.CV_32F, 1, 0), cv2.Sobel(g, cv2.CV_32F, 0, 1)
    mag = np.hypot(gx, gy)
    thr = float(np.percentile(mag, 90))
    u, v = best['uv']
    n = len(Q) // 4
    hits = []
    for i in range(4):
        su, sv = u[i * n:(i + 1) * n], v[i * n:(i + 1) * n]
        t = np.array([su[-1] - su[0], sv[-1] - sv[0]], float)
        t /= max(np.linalg.norm(t), 1e-9)
        for a, b in zip(su[2:-2], sv[2:-2]):             # skip the corners
            ui, vi = int(round(a)), int(round(b))
            if not (2 <= ui < W - 2 and 2 <= vi < H - 2):
                hits.append(False)
                continue
            win = (slice(vi - 2, vi + 3), slice(ui - 2, ui + 3))
            k = np.unravel_index(np.argmax(mag[win]), (5, 5))
            gxv, gyv, m_ = gx[win][k], gy[win][k], mag[win][k]
            hits.append(bool(m_ > thr and abs(gxv * t[0] + gyv * t[1]) / max(m_, 1e-6) < 0.35))
    dir_share = float(np.mean(hits)) if hits else 0.0
    shift = float(np.linalg.norm(T1[:3, 3] - T0[:3, 3]))
    good = (best['mean_px'] <= st['good_mean_px'] and best['share'] >= st['good_share'] and best['visible'] > 0.9
            and dir_share >= st.get('min_edge_direction_share', 0.35))
    agree = shift <= st['agree_mm'] and abs(dyaw) <= st['agree_deg']
    # a result on the edge of the search window did not converge
    at_edge = (abs(dyaw) >= st['max_yaw_deg'] + 1.0 or abs(dx) >= st['max_shift_mm'] + 3.5
               or abs(dy) >= st['max_shift_mm'] + 3.5)

    def polys(uv):
        u, v = uv
        return [[[round(float(a), 1), round(float(b), 1)] for a, b in zip(u[i * n:(i + 1) * n:n - 1], v[i * n:(i + 1) * n:n - 1])]
                for i in range(4)]
    return {
        'registration_order': best['order'],
        'edge_fit_3d_px': round(best['mean0_px'], 2), 'edge_share_3d': round(best['share0'], 3),
        'edge_fit_refined_px': round(best['mean_px'], 2), 'edge_share_refined': round(best['share'], 3),
        'visible_share': round(best['visible'], 3), 'edge_direction_share': round(dir_share, 3),
        'delta_yaw_deg': round(dyaw, 2), 'delta_xy_mm': [round(dx, 1), round(dy, 1)], 'shift_mm': round(shift, 1),
        'good_fit': bool(good), 'agrees_with_3d': bool(agree), 'at_search_edge': bool(at_edge),
        'use_refined': bool(good and not at_edge),
        'cam_T_brick_refined': [tf.rounded(r, 5) for r in T1],
        'edges_3d_px': polys(best['uv0']), 'edges_refined_px': polys(best['uv']),
        'image_size': [W, H],
    }


# ------------------------------------------------------------------------- simulator 2D camera
SIM_2D = {'size': (640, 400), 'fov_deg': (128.0, 80.0),
          # optic frame (x right, y down, z forward) placed 20 mm beside the 3D optic, in the head frame
          'T_head_optic': None}


def sim_calib():
    W, H = SIM_2D['size']
    f = (W / 2) / math.radians(SIM_2D['fov_deg'][0] / 2)       # equidistant fisheye
    R = np.column_stack([[0, -1.0, 0], [0, 0, -1.0], [1.0, 0, 0]])   # optic axes in head coords
    T = tf.to_T(R, [0.0, 0.020, 0.004])
    return {'model_id': 2, 'params': [f, f, W / 2, H / 2, 0.0, 0.0, 0.0, 0.0, 0.0, math.radians(89)],
            'ext': T_to_ext(T)}, T


def sim_render_2d(T_base_head_mm, bricks, table_z, brick_size, seed=0):
    """Simulated 2D image (uint8 gray) of the scene from the 2D optic, plus its calibration."""
    from .camera import cast_rays
    calib, T_head_optic = sim_calib()
    W, H = SIM_2D['size']
    f, mx, my = calib['params'][0], calib['params'][2], calib['params'][3]
    uu, vv = np.meshgrid(np.arange(W) + 0.5, np.arange(H) + 0.5)
    xd, yd = (uu - mx) / f, (vv - my) / f
    th = np.hypot(xd, yd)
    ph = np.arctan2(yd, xd)
    d_opt = np.stack([np.sin(th) * np.cos(ph), np.sin(th) * np.sin(ph), np.cos(th)], -1).reshape(-1, 3)
    T_bo = np.asarray(T_base_head_mm, float) @ tf.to_T(T_head_optic[:3, :3], T_head_optic[:3, 3] * 1000.0)
    t, nrm, refl, d = cast_rays(T_bo, d_opt, bricks, table_z, brick_size)
    rng = np.random.default_rng(seed)
    ok = np.isfinite(t)
    shade = np.where(ok, refl * (0.55 + 0.45 * np.abs(np.sum(nrm * d, axis=1))), 0.05)
    img = np.clip(shade * 230 + rng.normal(scale=4, size=shade.shape), 0, 255).astype(np.uint8).reshape(H, W)
    return img, calib
