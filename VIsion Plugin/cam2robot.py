#!/usr/bin/env python3
"""cam2robot: turn an object pose seen by a camera into safe M1013 moves.

Three layers, usable on their own:

1. Transform math (numpy only): 4x4 poses in mm, Doosan posx [x, y, z, A, B, C] (ZYZ Euler,
   deg), quaternions, OpenCV rotation vectors.
2. Calibration: where the camera is relative to the robot, for both mountings
       mount='fixed'        camera on a stand, looking at the table   -> T_base_cam
       mount='eye_in_hand'  camera on the wrist / flange              -> T_flange_cam
   Two methods: hand-eye with a calibration target (AX = XB, Park & Martin), or the simpler
   point method (touch a few points with the cup that the camera also sees).
3. Pick planning + execution: camera pose of a brick -> base-frame pose -> pick / drop
   waypoints -> safety checks (nothing moves if any check fails) -> m1013_api moves.

    import cam2robot as c2r
    calib = c2r.Calibration.load('calib.json')
    cfg = c2r.PickConfig.from_yaml('../../src/m1013_brick/config/brick_task.yaml')
    T_cam_obj = c2r.pose(t=[0.05, -0.02, 0.61], rvec=[0.1, 3.1, 0.0], unit='m')   # e.g. solvePnP
    picker = c2r.Picker(cfg, calib)                       # uses m1013_api (panel) by default
    plan = picker.plan(T_cam_obj)                         # checks only, moves nothing
    print(plan)
    picker.pick_and_drop(T_cam_obj)                       # plan + check + move

Units: everything inside is mm and degrees. Camera poses are converted with unit='m' or 'mm'.
"""
import json
import math
import os
import sys
import time
from dataclasses import dataclass, field, asdict

import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
_REPO = os.path.dirname(_HERE)                       # robotics-hackathon-delft-robotics
# Where m1013_api.py may live (first hit wins). Override with $M1013_API_DIR.
_API_DIRS = [os.environ.get('M1013_API_DIR', ''),
             os.path.join(_REPO, 'doosan', 'ros2_ws', 'tools', 'robot_gui'),
             os.path.join(os.path.dirname(_REPO), 'Individual', 'ros2_ws', 'tools', 'robot_gui'),
             os.path.join(os.path.dirname(_HERE), 'robot_gui')]
_YAML_PATHS = [os.environ.get('BRICK_TASK_YAML', ''),
               os.path.join(_REPO, 'doosan', 'ros2_ws', 'src', 'm1013_brick', 'config', 'brick_task.yaml'),
               os.path.join(os.path.dirname(_REPO), 'Individual', 'ros2_ws', 'src', 'm1013_brick', 'config', 'brick_task.yaml')]
CAMERA_IP = os.environ.get('IFM3D_IP', '192.168.0.69')   # same variable as brick-vision


def brick_task_yaml():
    """Path of brick_task.yaml ($BRICK_TASK_YAML, else the doosan package in this repo)."""
    for p in _YAML_PATHS:
        if p and os.path.isfile(p):
            return p
    raise FileNotFoundError('brick_task.yaml not found; set $BRICK_TASK_YAML. Looked in: '
                            + ', '.join(p for p in _YAML_PATHS if p))

MOUNTS = ('fixed', 'eye_in_hand')


class Unsafe(RuntimeError):
    """A cam2robot safety check refused the plan. NOTHING MOVED. .reasons lists every problem."""

    def __init__(self, reasons):
        self.reasons = list(reasons)
        self.reason = '; '.join(self.reasons)
        super().__init__('not moving: ' + self.reason)


# =====================================================================================
# 1. Transform math
# =====================================================================================
def to_T(R=None, t=None):
    """4x4 homogeneous transform from a 3x3 rotation and a translation."""
    T = np.eye(4)
    if R is not None:
        T[:3, :3] = np.asarray(R, float)
    if t is not None:
        T[:3, 3] = np.asarray(t, float).reshape(3)
    return T


def inv_T(T):
    """Inverse of a rigid transform (no general matrix inverse)."""
    T = np.asarray(T, float)
    R, t = T[:3, :3], T[:3, 3]
    return to_T(R.T, -R.T @ t)


def rot_x(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rot_y(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rot_z(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def zyz_to_R(a, b, c):
    """Doosan posx orientation (A, B, C) in degrees, ZYZ Euler: R = Rz(A) Ry(B) Rz(C)."""
    return rot_z(a) @ rot_y(b) @ rot_z(c)


def R_to_zyz(R, c_hint=0.0):
    """Rotation matrix -> Doosan (A, B, C) degrees, B in [0, 180]. When B is 0 or 180 only A-C
    (or A+C) is defined; then C = c_hint and A takes the rest."""
    R = np.asarray(R, float)
    b = math.degrees(math.atan2(math.hypot(R[0, 2], R[1, 2]), R[2, 2]))
    if math.hypot(R[0, 2], R[1, 2]) > 1e-9:
        a = math.degrees(math.atan2(R[1, 2], R[0, 2]))
        c = math.degrees(math.atan2(R[2, 1], -R[2, 0]))
    elif R[2, 2] > 0:                       # B = 0: R = Rz(A + C)
        c = c_hint
        a = math.degrees(math.atan2(R[1, 0], R[0, 0])) - c
    else:                                   # B = 180: R = Rz(A - C) Ry(180)
        c = c_hint
        a = math.degrees(math.atan2(-R[0, 1], -R[0, 0])) + c
        b = 180.0
    return [wrap180(a), b, wrap180(c)]


def wrap180(deg):
    return (deg + 180.0) % 360.0 - 180.0


def posx_to_T(posx):
    """Doosan posx [x, y, z mm, A, B, C deg] -> 4x4 (mm)."""
    p = [float(v) for v in posx]
    return to_T(zyz_to_R(*p[3:6]), p[:3])


def T_to_posx(T, c_hint=0.0):
    """4x4 (mm) -> Doosan posx [x, y, z, A, B, C]."""
    T = np.asarray(T, float)
    return [float(v) for v in T[:3, 3]] + R_to_zyz(T[:3, :3], c_hint)


def quat_to_R(q):
    """Quaternion [x, y, z, w] (ROS order) -> 3x3."""
    x, y, z, w = (float(v) for v in q)
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-12:
        raise ValueError('zero quaternion')
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def R_to_quat(R):
    """3x3 -> quaternion [x, y, z, w] with w >= 0."""
    R = np.asarray(R, float)
    tr = np.trace(R)
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        w, x, y, z = 0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        w, x, y, z = (R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        w, x, y, z = (R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        w, x, y, z = (R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s
    q = np.array([x, y, z, w])
    return list(-q if w < 0 else q)


def rvec_to_R(rvec):
    """Rotation vector (axis * angle in rad, as OpenCV's solvePnP / estimatePoseSingleMarkers) -> 3x3."""
    return so3_exp(np.asarray(rvec, float).reshape(3))


def R_to_rvec(R):
    return list(so3_log(R))


def so3_exp(w):
    th = float(np.linalg.norm(w))
    K = np.array([[0, -w[2], w[1]], [w[2], 0, -w[0]], [-w[1], w[0], 0]])
    if th < 1e-12:
        return np.eye(3) + K
    return np.eye(3) + math.sin(th) / th * K + (1 - math.cos(th)) / th ** 2 * K @ K


def so3_log(R):
    R = np.asarray(R, float)
    cos = max(-1.0, min(1.0, (np.trace(R) - 1) / 2))
    th = math.acos(cos)
    if th < 1e-9:
        return np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / 2
    if math.pi - th < 1e-6:                 # 180 deg: axis from the symmetric part
        M = (R + np.eye(3)) / 2
        axis = M[:, int(np.argmax(np.diag(M)))]
        return axis / np.linalg.norm(axis) * th
    return th / (2 * math.sin(th)) * np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])


def angle_between(R1, R2):
    """Rotation angle between two orientations, degrees."""
    return math.degrees(float(np.linalg.norm(so3_log(np.asarray(R1).T @ np.asarray(R2)))))


def pose(t, quat=None, rvec=None, R=None, unit='m'):
    """Build a 4x4 pose in mm from what a camera / detector gives you.

        pose(t=[x, y, z], quat=[qx, qy, qz, qw])   # ROS geometry_msgs/Pose, RealSense, ...
        pose(t=tvec, rvec=rvec)                    # OpenCV solvePnP / ArUco
        pose(t=[x, y, z], R=R3x3)
    unit is the unit of t: 'm' (default, ROS / most SDKs) or 'mm'.
    """
    scale = {'m': 1000.0, 'mm': 1.0, 'cm': 10.0}[unit]
    given = [v is not None for v in (quat, rvec, R)]
    if sum(given) > 1:
        raise ValueError('give only one of quat, rvec, R')
    Rm = quat_to_R(quat) if quat is not None else rvec_to_R(rvec) if rvec is not None else (
        np.asarray(R, float) if R is not None else np.eye(3))
    return to_T(Rm, np.asarray(t, float).reshape(3) * scale)


def as_T(p, unit='mm'):
    """Accept a 4x4, a posx list of 6 or a point list of 3 and return a 4x4 (mm)."""
    a = np.asarray(p, float)
    if a.shape == (4, 4):
        return a.copy()
    if a.shape == (6,):
        return posx_to_T(a)
    if a.shape == (3,):
        return to_T(None, a * {'m': 1000.0, 'mm': 1.0}[unit])
    raise ValueError(f'expected a 4x4 matrix, a posx [x,y,z,a,b,c] or a point [x,y,z], got shape {a.shape}')


def is_rigid(T, tol=1e-4):
    T = np.asarray(T, float)
    if T.shape != (4, 4) or not np.all(np.isfinite(T)):
        return False
    R = T[:3, :3]
    return (np.allclose(R.T @ R, np.eye(3), atol=tol) and abs(np.linalg.det(R) - 1) < tol
            and np.allclose(T[3], [0, 0, 0, 1], atol=tol))


# =====================================================================================
# 2. Calibration
# =====================================================================================
@dataclass
class Calibration:
    """Where the camera is.

    mount='fixed':       T is T_base_cam    (camera frame in the robot base frame)
    mount='eye_in_hand': T is T_flange_cam  (camera frame in the flange frame)
    T is a 4x4 in mm. residual_mm is the calibration's own consistency error.
    """
    mount: str
    T: np.ndarray
    method: str = 'manual'
    residual_mm: float = float('nan')
    residual_deg: float = float('nan')
    n_samples: int = 0
    created: str = ''
    note: str = ''

    def __post_init__(self):
        if self.mount not in MOUNTS:
            raise ValueError(f'mount must be one of {MOUNTS}, got {self.mount!r}')
        self.T = np.asarray(self.T, float)
        if not is_rigid(self.T):
            raise ValueError('calibration T is not a rigid transform (check rotation / units)')
        if not self.created:
            self.created = time.strftime('%Y-%m-%d %H:%M:%S')

    @classmethod
    def manual(cls, mount, posx=None, T=None, note=''):
        """A calibration you measured by hand, e.g. Calibration.manual('fixed',
        posx=[600, 0, 1400, 0, 180, 0]) for a camera 1.4 m above the table looking straight down."""
        return cls(mount, as_T(posx) if posx is not None else T, 'manual', note=note)

    def save(self, path):
        d = asdict(self)
        d['T'] = self.T.tolist()
        d['posx'] = T_to_posx(self.T)
        for k in ('residual_mm', 'residual_deg'):
            d[k] = None if math.isnan(d[k]) else d[k]
        with open(path, 'w') as f:
            json.dump(d, f, indent=2)
        return path

    @classmethod
    def load(cls, path):
        with open(path) as f:
            d = json.load(f)
        d.pop('posx', None)
        for k in ('residual_mm', 'residual_deg'):
            if d.get(k) is None:
                d[k] = float('nan')
        return cls(**d)

    def __str__(self):
        frame = 'base->camera' if self.mount == 'fixed' else 'flange->camera'
        p = T_to_posx(self.T)
        return (f'Calibration({self.mount}, {frame} posx=[{", ".join(f"{v:.1f}" for v in p)}], '
                f'method={self.method}, n={self.n_samples}, residual={self.residual_mm:.2f} mm / '
                f'{self.residual_deg:.2f} deg)')


def _proj_so3(M):
    U, _, Vt = np.linalg.svd(M)
    D = np.diag([1, 1, np.sign(np.linalg.det(U @ Vt))])
    return U @ D @ Vt


def solve_ax_xb(As, Bs):
    """Solve A_i X = X B_i for a rigid X (Park & Martin 1994; rotation by SVD, translation by
    least squares). As, Bs: lists of 4x4 relative motions."""
    if len(As) < 2:
        raise ValueError('need at least 2 relative motions (3 poses)')
    M = np.zeros((3, 3))
    for A, B in zip(As, Bs):
        M += np.outer(so3_log(B[:3, :3]), so3_log(A[:3, :3]))
    Rx = _proj_so3(M.T)                      # best rotation with alpha_i = Rx beta_i
    C = np.vstack([A[:3, :3] - np.eye(3) for A in As])
    d = np.concatenate([Rx @ B[:3, 3] - A[:3, 3] for A, B in zip(As, Bs)])
    tx, *_ = np.linalg.lstsq(C, d, rcond=None)
    return to_T(Rx, tx)


def calibrate_hand_eye(flange_posx, cam_T_target, mount):
    """Hand-eye calibration with a calibration target (checkerboard / ChArUco / ArUco board).

    flange_posx:  robot flange poses (posx lists or 4x4, mm) at each capture
    cam_T_target: target pose in the camera frame at each capture (4x4, mm; use pose(...))
    mount='eye_in_hand': target fixed on the table, camera on the flange -> returns T_flange_cam
    mount='fixed':       target fixed on the flange, camera fixed       -> returns T_base_cam

    Use 8-15 captures with big rotations (>= 30 deg) about different axes; pure translations
    tell nothing about the rotation.
    """
    if mount not in MOUNTS:
        raise ValueError(f'mount must be one of {MOUNTS}')
    F = [as_T(p) for p in flange_posx]
    C = [as_T(c) for c in cam_T_target]
    if len(F) != len(C) or len(F) < 3:
        raise ValueError('need the same number (>= 3) of robot poses and target poses')
    # eye_in_hand: F_i X C_i = const       fixed: inv(F_i) X C_i = const  (X = T_base_cam)
    G = F if mount == 'eye_in_hand' else [inv_T(f) for f in F]
    As, Bs = [], []
    for i in range(len(G)):
        for j in range(i + 1, len(G)):
            As.append(inv_T(G[j]) @ G[i])
            Bs.append(C[j] @ inv_T(C[i]))
    X = solve_ax_xb(As, Bs)
    # residual: how much the "constant" frame moves between captures
    K = [G[i] @ X @ C[i] for i in range(len(G))]
    pos = np.array([k[:3, 3] for k in K])
    res_mm = float(np.sqrt(np.mean(np.sum((pos - pos.mean(0)) ** 2, axis=1))))
    Rm = _proj_so3(sum(k[:3, :3] for k in K))
    res_deg = float(np.sqrt(np.mean([angle_between(Rm, k[:3, :3]) ** 2 for k in K])))
    return Calibration(mount, X, 'hand_eye_park_martin', res_mm, res_deg, len(F))


def kabsch(P, Q):
    """Rigid T with Q ~ R P + t (least squares). P, Q: Nx3."""
    P, Q = np.asarray(P, float), np.asarray(Q, float)
    pc, qc = P.mean(0), Q.mean(0)
    R = _proj_so3((Q - qc).T @ (P - pc))
    return to_T(R, qc - R @ pc)


def calibrate_points(cam_points, base_points, mount, flange_posx=None, unit='mm'):
    """Point calibration: no calibration board needed.

    For each sample give the same physical point seen by the camera (cam_points, camera frame)
    and in the robot base frame (base_points, e.g. touched with the cup tip: use cup_point()).

    mount='fixed':       >= 3 non-collinear points (better 6+ spread over the table) -> T_base_cam
    mount='eye_in_hand': also give flange_posx at each capture (the robot pose when the
                         picture was taken). The point(s) may stay the same while the robot
                         moves; use >= 4 captures from different positions -> T_flange_cam
    unit: unit of cam_points ('m' or 'mm'). base_points are mm.
    """
    s = {'m': 1000.0, 'mm': 1.0}[unit]
    P = np.asarray(cam_points, float).reshape(-1, 3) * s
    Qb = np.asarray(base_points, float).reshape(-1, 3)
    if len(P) != len(Qb) or len(P) < 3:
        raise ValueError('need the same number (>= 3) of camera and base points')
    if mount == 'eye_in_hand':
        if flange_posx is None or len(flange_posx) != len(P):
            raise ValueError('eye_in_hand needs flange_posx for every sample')
        Q = np.array([(inv_T(as_T(f)) @ np.append(q, 1))[:3] for f, q in zip(flange_posx, Qb)])
    elif mount == 'fixed':
        Q = Qb
    else:
        raise ValueError(f'mount must be one of {MOUNTS}')
    if np.linalg.matrix_rank(P - P.mean(0), tol=5.0) < 2:
        raise ValueError('camera points are (nearly) collinear: the rotation is undefined')
    X = kabsch(P, Q)
    err = np.linalg.norm((X[:3, :3] @ P.T).T + X[:3, 3] - Q, axis=1)
    return Calibration(mount, X, 'points_kabsch', float(np.sqrt(np.mean(err ** 2))), float('nan'), len(P))


def point_errors(calib, cam_points, base_points, flange_posx=None, unit='mm'):
    """Per-sample error (mm) of a calibration on points (use points NOT used to calibrate)."""
    s = {'m': 1000.0, 'mm': 1.0}[unit]
    out = []
    for i, (p, q) in enumerate(zip(np.asarray(cam_points, float).reshape(-1, 3) * s,
                                   np.asarray(base_points, float).reshape(-1, 3))):
        f = flange_posx[i] if flange_posx is not None else None
        out.append(float(np.linalg.norm(cam_to_base(to_T(None, p), calib, f)[:3, 3] - q)))
    return out


def cam_to_base(cam_T_obj, calib, flange_posx=None):
    """Object pose in the camera frame (4x4 mm) -> object pose in the robot base frame.
    eye_in_hand needs the flange pose AT THE MOMENT THE IMAGE WAS TAKEN."""
    cam_T_obj = as_T(cam_T_obj)
    if calib.mount == 'fixed':
        return calib.T @ cam_T_obj
    if flange_posx is None:
        raise ValueError('eye_in_hand: give the flange pose at capture time (robot.position() '
                         'while the robot is standing still)')
    return as_T(flange_posx) @ calib.T @ cam_T_obj


def cup_point(flange_posx, tool_length_mm=150.0, tcp_mm=None):
    """Base-frame position of the tool centre point (cup face, or the midpoint between the two
    cup faces) for a flange pose. tcp_mm: flange->TCP posx; default: straight out along flange
    +Z by tool_length_mm."""
    X = as_T(tcp_mm) if tcp_mm is not None else to_T(None, [0, 0, tool_length_mm])
    return [float(v) for v in (as_T(flange_posx) @ X)[:3, 3]]


def tcp_down_R(yaw_deg):
    """TCP orientation for a pick: TCP z (out of the cups) pointing straight down, TCP x (the
    line through the cups) at yaw_deg in the base XY plane."""
    return rot_z(yaw_deg) @ rot_y(180.0)      # cups and brick are symmetric: yaw counts mod 180


def calibrate_tcp_pivot(flange_posx):
    """TCP position from the pivot method: jog the robot so the tool point (e.g. the midpoint
    between the two cup faces) touches ONE fixed marked point, from 4-6 clearly different wrist
    orientations, and record the flange pose each time. Solves R_i p + t_i = q for p (the TCP
    in the flange frame) and q (the marked point in base).
    Returns (tcp_xyz_in_flange, point_in_base, rms_mm)."""
    F = [as_T(f) for f in flange_posx]
    if len(F) < 3:
        raise ValueError('need >= 3 flange poses (better 4-6, with 30+ deg between them)')
    A = np.vstack([np.hstack([f[:3, :3], -np.eye(3)]) for f in F])
    b = np.concatenate([-f[:3, 3] for f in F])
    x, *_ = np.linalg.lstsq(A, b, rcond=None)
    if np.linalg.matrix_rank(A, tol=1e-3) < 6:
        raise ValueError('orientations too similar: rotate the wrist more between samples')
    res = A @ x - b
    rms = float(np.sqrt(np.mean(np.sum(res.reshape(-1, 3) ** 2, axis=1))))
    return [float(v) for v in x[:3]], [float(v) for v in x[3:]], rms


def tcp_from_flat(flange_posx, tcp_xyz, cup_line_yaw_deg=0.0):
    """TCP orientation: put the cups flat on the table (both touching, TCP pointing straight
    down) with the line through the cups along a known base direction (cup_line_yaw_deg,
    0 = along base +X; line them up with a ruler), record the flange pose. Returns the
    flange->TCP posx [x, y, z, A, B, C] to use as PickConfig.tcp_mm."""
    R_f = as_T(flange_posx)[:3, :3]
    R_ft = R_f.T @ tcp_down_R(cup_line_yaw_deg)
    return T_to_posx(to_T(R_ft, tcp_xyz))


# =====================================================================================
# 3. Pick planning, safety checks, execution
# =====================================================================================
@dataclass
class PickConfig:
    """Brick task geometry and the extra safety limits for camera-guided picks (mm / deg)."""
    tool_length_mm: float = 150.0
    brick_height_mm: float = 80.0
    brick_length_mm: float = 0.0        # top face size for the O3R brick finder; 0 = don't check
    brick_width_mm: float = 0.0
    pick_xy_mm: list = field(default_factory=lambda: [550.0, -350.0])
    pick_surface_z_mm: float = 300.0
    drop_xy_mm: list = field(default_factory=lambda: [550.0, 350.0])
    drop_surface_z_mm: float = 300.0
    release_gap_mm: float = 20.0
    approach_mm: float = 100.0
    travel_z_mm: float = 600.0
    tool_yaw_deg: float = 0.0
    home_joints_deg: list = field(default_factory=lambda: [0.0, 0.0, 90.0, 0.0, 90.0, 0.0])
    # Tool centre point (TCP), flange -> TCP as posx [x, y, z mm, A, B, C deg] in the flange frame.
    # TCP z points out of the cup face(s) toward the brick; TCP x runs along the line through the
    # cups (two-cup bracket: aligned with the brick's long side). None = one cup straight out
    # along flange +Z by tool_length_mm (the simulator's tool). Teach it: calibrate_tcp_pivot()
    # and tcp_from_flat().
    tcp_mm: list = None
    ready_joints_deg: list = None       # joints where the cups point down (None = home_joints_deg)
    joint_vel_deg_s: float = 60.0
    linear_vel_mm_s: float = 250.0
    linear_acc_mm_s2: float = 250.0
    speed_scale: float = 1.0
    max_speed_scale: float = 1.0
    vacuum_settle_s: float = 0.6
    ws_min_mm: list = field(default_factory=lambda: [-1100.0, -1100.0, 100.0])
    ws_max_mm: list = field(default_factory=lambda: [1100.0, 1100.0, 1300.0])
    dry_run: bool = False
    # ---- camera-guided pick extras ----
    pick_region_mm: float = 300.0       # brick must be within this x/y distance of pick_xy (square)
    z_source: str = 'table'             # 'table': cup z from the known table height (camera z only checked)
                                        # 'camera': use the camera's z (stacks of unknown height)
    z_tolerance_mm: float = 40.0        # camera z may differ this much from the expected brick top
    object_point: str = 'top'           # what the detected pose's origin is: 'top' face centre or 'center'
    max_tilt_deg: float = 15.0          # brick top face must be this flat (suction needs a flat face)
    align_yaw: bool = True              # rotate the tool to the brick's yaw (mod 180)
    max_yaw_change_deg: float = 120.0   # largest tool rotation from tool_yaw_deg
    min_radius_mm: float = 250.0        # flange must stay this far from the base axis (singularity)
    max_reach_mm: float = 1200.0        # flange distance from the shoulder (M1013 reach 1300 mm)
    shoulder_z_mm: float = 152.5
    touch_vel_mm_s: float = 40.0        # last approach to the brick and first lift, slow
    max_step_mm: float = 0.0            # split moves into steps of at most this; 0 = from robot.limits()

    def T_flange_tcp(self):
        if self.tcp_mm is None:
            return to_T(None, [0.0, 0.0, float(self.tool_length_mm)])
        return as_T([float(v) for v in self.tcp_mm])

    def ready_joints(self):
        return [float(j) for j in (self.ready_joints_deg or self.home_joints_deg)]

    @classmethod
    def from_yaml(cls, path, **overrides):
        """Load brick_task.yaml (the /**: ros__parameters: layout) plus keyword overrides."""
        with open(path) as f:
            text = f.read()
        try:
            import yaml
            d = yaml.safe_load(text)
        except ImportError:
            d = _tiny_yaml(text)
        if isinstance(d, dict) and '/**' in d:
            d = d['/**'].get('ros__parameters', {})
        names = set(cls.__dataclass_fields__)
        kw = {k: v for k, v in (d or {}).items() if k in names}
        kw.update(overrides)
        return cls(**kw)


def _tiny_yaml(text):
    """Enough YAML for brick_task.yaml when PyYAML is missing."""
    out = {}
    for line in text.splitlines():
        line = line.split('#', 1)[0].rstrip()
        if ':' not in line or line.strip().endswith(':'):
            continue
        k, v = (s.strip() for s in line.split(':', 1))
        try:
            out[k] = json.loads(v.replace("'", '"'))
        except ValueError:
            out[k] = {'true': True, 'false': False}.get(v.lower(), v)
    return {'/**': {'ros__parameters': out}}


@dataclass
class Step:
    name: str
    kind: str                   # 'move', 'joints' (movej to posx = joint angles) or 'vacuum'
    posx: list = None           # flange target (move)
    vel: float = 0.0
    on: bool = None             # vacuum
    phase: str = ''             # 'go' (to the brick), 'pick' (grab + lift), 'drop'

    def __str__(self):
        if self.kind == 'vacuum':
            return f'{self.name:<26} vacuum {"ON" if self.on else "OFF"}'
        if self.kind == 'joints':
            return f'{self.name:<26} joints [{" ".join(f"{v:.0f}" for v in self.posx)}] deg @ {self.vel:.0f} deg/s'
        x, y, z, a, b, c = self.posx
        return f'{self.name:<26} flange [{x:7.1f} {y:7.1f} {z:7.1f} | {a:6.1f} {b:6.1f} {c:6.1f}] @ {self.vel:.0f} mm/s'


@dataclass
class Plan:
    brick_base: list            # brick grasp point in base frame (cup target), mm
    brick_yaw_deg: float
    tool_yaw_deg: float
    steps: list
    warnings: list

    def __str__(self):
        b = self.brick_base
        head = (f'Brick at x={b[0]:.1f} y={b[1]:.1f} z={b[2]:.1f} mm (base), yaw {self.brick_yaw_deg:.1f} deg, '
                f'tool yaw {self.tool_yaw_deg:.1f} deg')
        lines = [head] + [f'  WARNING: {w}' for w in self.warnings] + [f'  {i + 1:2d}. {s}' for i, s in enumerate(self.steps)]
        return '\n'.join(lines)


def _robot_api():
    for d in _API_DIRS:
        if d and os.path.isfile(os.path.join(d, 'm1013_api.py')):
            if d not in sys.path:
                sys.path.insert(0, d)
            import m1013_api
            return m1013_api
    raise ImportError('m1013_api.py not found; set $M1013_API_DIR to the folder that has it '
                      '(doosan/ros2_ws/tools/robot_gui). Looked in: ' + ', '.join(d for d in _API_DIRS if d))


class Picker:
    """Camera pose of a brick -> checked pick-and-drop moves through m1013_api.

    robot: the m1013_api module (default) or anything with the same functions
           (position, status, limits, movel, vacuum, is_ready).
    """

    def __init__(self, cfg, calib, robot=None, log=print):
        self.cfg, self.calib = cfg, calib
        self.robot = robot if robot is not None else _robot_api()
        self.log = log

    # ---------------------------------------------------------------- perception -> base
    def brick_in_base(self, cam_T_obj, flange_posx=None):
        """Base-frame pose of the detected brick. For eye_in_hand, flange_posx is the robot pose
        when the image was taken (default: the current pose; the robot must be standing still)."""
        if self.calib.mount == 'eye_in_hand' and flange_posx is None:
            s = self.robot.status()
            if s.get('state_name') != 'STANDBY':
                raise Unsafe([f'eye_in_hand: robot is {s.get("state_name")}, not standing still; give '
                              'the flange pose at capture time'])
            flange_posx = s['posx']
        return cam_to_base(cam_T_obj, self.calib, flange_posx)

    # ---------------------------------------------------------------- planning + checks
    def plan(self, cam_T_obj=None, flange_posx=None, base_T_obj=None, current_posx=None):
        """Plan pick at the detected brick and drop at drop_xy. Raises Unsafe (nothing moved)
        if any check fails. Give cam_T_obj (camera frame) or base_T_obj (already in base)."""
        cfg, reasons, warnings = self.cfg, [], []
        if base_T_obj is None:
            if cam_T_obj is None:
                raise ValueError('give cam_T_obj or base_T_obj')
            cT = as_T(cam_T_obj)
            if not is_rigid(cT):
                raise Unsafe(['camera pose is not a valid rigid transform (NaN, or bad rotation)'])
            base_T_obj = self.brick_in_base(cT, flange_posx)
        T = as_T(base_T_obj)
        if not is_rigid(T):
            raise Unsafe(['object pose is not a valid rigid transform'])
        p, R = T[:3, 3].copy(), T[:3, :3]

        # flatness: object z axis near base +Z or -Z (sign depends on the detector)
        tilt = math.degrees(math.acos(min(1.0, abs(float(R[2, 2])))))
        if tilt > cfg.max_tilt_deg:
            reasons.append(f'brick is tilted {tilt:.0f} deg (limit {cfg.max_tilt_deg:g}); suction needs a flat top')

        # grasp height
        if cfg.object_point == 'center':
            p[2] += cfg.brick_height_mm / 2
        expected_top = cfg.pick_surface_z_mm + cfg.brick_height_mm
        dz = p[2] - expected_top
        if cfg.z_source == 'table':
            if abs(dz) > cfg.z_tolerance_mm:
                reasons.append(f'camera says the brick top is at z={p[2]:.0f} mm but the table says {expected_top:.0f} '
                               f'(off by {dz:+.0f}, limit {cfg.z_tolerance_mm:g}); check the calibration')
            elif abs(dz) > cfg.z_tolerance_mm / 2:
                warnings.append(f'camera z is {dz:+.0f} mm off the table height; using the table height')
            p[2] = expected_top
        elif cfg.z_source == 'camera':
            if p[2] < expected_top - cfg.z_tolerance_mm:
                reasons.append(f'brick top z={p[2]:.0f} mm is below the expected {expected_top:.0f} mm '
                               f'(more than {cfg.z_tolerance_mm:g} mm): the cup would be driven into the table')
        else:
            raise ValueError("z_source must be 'table' or 'camera'")

        # pick region
        off = [p[0] - cfg.pick_xy_mm[0], p[1] - cfg.pick_xy_mm[1]]
        if max(abs(off[0]), abs(off[1])) > cfg.pick_region_mm:
            reasons.append(f'brick at x={p[0]:.0f} y={p[1]:.0f} is outside the pick region '
                           f'({cfg.pick_region_mm:g} mm around {cfg.pick_xy_mm})')

        # yaw
        brick_yaw = math.degrees(math.atan2(R[1, 0], R[0, 0]))
        tool_yaw = cfg.tool_yaw_deg
        if cfg.align_yaw:
            # suction cup + brick are symmetric under 180 deg: pick the closest equivalent yaw
            cands = [brick_yaw + k * 180.0 for k in range(-3, 4)]
            tool_yaw = min(cands, key=lambda v: abs(v - cfg.tool_yaw_deg))
            if abs(tool_yaw - cfg.tool_yaw_deg) > cfg.max_yaw_change_deg:
                reasons.append(f'tool would rotate {tool_yaw - cfg.tool_yaw_deg:.0f} deg (limit {cfg.max_yaw_change_deg:g})')

        s = max(0.01, min(1.0, float(cfg.speed_scale), float(cfg.max_speed_scale)))
        v, vt = cfg.linear_vel_mm_s * s, min(cfg.touch_vel_mm_s, cfg.linear_vel_mm_s) * s
        release_z = cfg.drop_surface_z_mm + cfg.brick_height_mm + cfg.release_gap_mm
        travel = max(cfg.travel_z_mm, p[2] + cfg.approach_mm, release_z + cfg.approach_mm)

        def fl(x, y, cup_z, yaw):
            return self.flange_for([x, y, cup_z], yaw)

        steps = []
        cur = current_posx if current_posx is not None else self.robot.position()
        if cur is None:
            reasons.append('current robot position unknown')
        else:
            cur = [float(c) for c in cur]
            inside = all(l <= q <= h for q, l, h in zip(cur[:3], cfg.ws_min_mm, cfg.ws_max_mm))
            tilt = self.tcp_tilt_deg(cur)
            if not (inside and tilt < 5.0):
                # e.g. the arm standing straight up after start: straight-line moves from there would
                # leave the box or swing the tool. Go to the ready joints first.
                why = 'outside the workspace box' if not inside else f'cups not pointing down ({tilt:.0f} deg off)'
                warnings.append(f'robot is {why}: first a joint move to the ready pose {cfg.ready_joints()}')
                steps.append(Step('Joint move to ready pose', 'joints', cfg.ready_joints(),
                                  min(cfg.joint_vel_deg_s * s, 30.0), phase='go'))
            else:
                tcp_z = float((as_T(cur) @ cfg.T_flange_tcp())[2, 3])
                if tcp_z < travel - 1:
                    steps.append(Step('Lift to travel height', 'move',
                                      [cur[0], cur[1], cur[2] + travel - tcp_z] + cur[3:6], v, phase='go'))
        dx, dy = cfg.drop_xy_mm
        steps += [
            Step('Above brick', 'move', fl(p[0], p[1], travel, tool_yaw), v, phase='go'),
            Step('Hover over brick', 'move', fl(p[0], p[1], p[2] + cfg.approach_mm, tool_yaw), v, phase='go'),
            Step('Touch brick', 'move', fl(p[0], p[1], p[2], tool_yaw), vt, phase='pick'),
            Step('Suction on', 'vacuum', on=True, phase='pick'),
            Step('Lift brick', 'move', fl(p[0], p[1], p[2] + cfg.approach_mm, tool_yaw), vt, phase='pick'),
            Step('Up to travel height', 'move', fl(p[0], p[1], travel, tool_yaw), v, phase='pick'),
            Step('Above drop', 'move', fl(dx, dy, travel, cfg.tool_yaw_deg), v, phase='drop'),
            Step('Lower to release height', 'move', fl(dx, dy, release_z, cfg.tool_yaw_deg), v, phase='drop'),
            Step('Suction off', 'vacuum', on=False, phase='drop'),
            Step('Retreat', 'move', fl(dx, dy, release_z + cfg.approach_mm, cfg.tool_yaw_deg), v, phase='drop'),
        ]

        # every flange point: workspace box, reach, distance from base axis
        lo, hi = cfg.ws_min_mm, cfg.ws_max_mm
        for st in steps:
            if st.kind != 'move':
                continue
            x, y, z = st.posx[:3]
            out = max([0.0] + [max(l - q, q - h) for q, l, h in zip((x, y, z), lo, hi)])
            if out > 0:
                reasons.append(f'{st.name}: flange ({x:.0f}, {y:.0f}, {z:.0f}) is {out:.0f} mm outside the workspace box')
            r = math.hypot(x, y)
            if r < cfg.min_radius_mm:
                reasons.append(f'{st.name}: flange only {r:.0f} mm from the base axis (min {cfg.min_radius_mm:g})')
            reach = math.dist((x, y, z), (0, 0, cfg.shoulder_z_mm))
            if reach > cfg.max_reach_mm:
                reasons.append(f'{st.name}: {reach:.0f} mm from the shoulder, beyond the {cfg.max_reach_mm:g} mm reach limit')
            table = min(cfg.pick_surface_z_mm, cfg.drop_surface_z_mm)
            cz = self.tcp_of(st.posx)[2, 3]
            if cz < table - 1e-6:
                reasons.append(f'{st.name}: cup z {cz:.0f} mm is below the table')
            if z < table + 20.0:
                reasons.append(f'{st.name}: flange z {z:.0f} mm would be within 20 mm of the table')
        if reasons:
            raise Unsafe(reasons)
        return Plan([float(q) for q in p], brick_yaw, wrap180(tool_yaw), steps, warnings)

    # ---------------------------------------------------------------- tool geometry
    def flange_for(self, tcp_xyz, yaw_deg, c_hint=0.0):
        """Flange posx that puts the TCP at tcp_xyz (base, mm), cups down, cup line at yaw_deg."""
        T = to_T(tcp_down_R(yaw_deg), [float(v) for v in tcp_xyz]) @ inv_T(self.cfg.T_flange_tcp())
        return T_to_posx(T, c_hint)

    def tcp_of(self, flange_posx):
        """Base-frame TCP pose (4x4) for a flange posx."""
        return as_T(flange_posx) @ self.cfg.T_flange_tcp()

    def tcp_tilt_deg(self, flange_posx):
        """How far the cups are from pointing straight down, degrees."""
        z = self.tcp_of(flange_posx)[:3, 2]
        return math.degrees(math.acos(max(-1.0, min(1.0, -float(z[2])))))

    def ensure_ready_pose(self):
        """If the robot is outside the box or the cups don't point down, joint-move to the ready
        pose first (checked afterwards). Returns True if it moved."""
        cfg = self.cfg
        cur = [float(v) for v in self.robot.position()]
        inside = all(l <= q <= h for q, l, h in zip(cur[:3], cfg.ws_min_mm, cfg.ws_max_mm))
        if inside and self.tcp_tilt_deg(cur) < 5.0:
            return False
        s = max(0.01, min(1.0, float(cfg.speed_scale), float(cfg.max_speed_scale)))
        st = Step('Joint move to ready pose', 'joints', cfg.ready_joints(), min(cfg.joint_vel_deg_s * s, 30.0), phase='go')
        self.execute(Plan([0, 0, 0], 0.0, 0.0, [st], []), ('go',))
        return True

    # ---------------------------------------------------------------- execution
    def _max_step(self):
        if self.cfg.max_step_mm > 0:
            return self.cfg.max_step_mm
        try:
            lim = self.robot.limits()
            return float(lim[lim.get('target') or 'sim']['max_step_mm'])
        except Exception:
            return 150.0      # the real robot's cap; safe default

    def _segments(self, start, goal, max_step):
        """Split a move into flange poses at most max_step mm apart (the real robot refuses longer
        moves). The TCP goes in a straight line and the orientation turns evenly (so the
        cups, not the flange, follow the line)."""
        X = self.cfg.T_flange_tcp()
        Ts, Tg = as_T(start) @ X, as_T(goal) @ X
        w = so3_log(Ts[:3, :3].T @ Tg[:3, :3])
        n = max(1, math.ceil(math.dist(Ts[:3, 3], Tg[:3, 3]) / max_step - 1e-9))
        Xi = inv_T(X)
        while True:
            out, prev, ok = [], list(start), True
            for k in range(1, n + 1):
                f = k / n
                Tt = to_T(Ts[:3, :3] @ so3_exp(w * f), Ts[:3, 3] + (Tg[:3, 3] - Ts[:3, 3]) * f)
                p = T_to_posx(Tt @ Xi, goal[5])
                if math.dist(prev[:3], p[:3]) > max_step + 1e-6:
                    ok = False
                    break
                out.append(p)
                prev = p
            if ok or n > 400:
                break
            n += 1
        out[-1] = list(goal)
        return out

    def execute(self, plan, phases=('go', 'pick', 'drop')):
        """Run a checked plan (or only some of its phases). Stops at the first error and leaves
        the vacuum as it is (a held brick would fall)."""
        r, cfg = self.robot, self.cfg
        steps = [s for s in plan.steps if s.phase in phases]
        if cfg.dry_run:
            self.log('DRY RUN, nothing moves:\n' + '\n'.join(f'  {s}' for s in steps))
            return plan
        if not r.is_ready():
            raise Unsafe([f'robot not ready (state {r.status().get("state_name")}); reset() first'])
        max_step = self._max_step()
        acc = cfg.linear_acc_mm_s2 * max(0.01, min(1.0, cfg.speed_scale, cfg.max_speed_scale))
        pos = [float(v) for v in r.position()]
        for st in steps:
            self.log(f'[cam2robot] {st}')
            if st.kind == 'vacuum':
                r.vacuum(st.on)
                time.sleep(cfg.vacuum_settle_s)
                continue
            if st.kind == 'joints':
                r.movej(st.posx, vel=st.vel, acc=st.vel * 2)
                if hasattr(r, 'joints'):
                    j0 = r.joints()
                    span = max(abs(a - b) for a, b in zip(j0, st.posx)) if j0 else 180.0
                    self._wait_arrived(lambda: r.joints(), st.posx, 0.5, span / st.vel * 1.5 + 5.0, 'deg')
                pos = [float(v) for v in r.position()]
                tilt = self.tcp_tilt_deg(pos)
                if not (tilt < 5.0 and all(l <= q <= h for q, l, h in zip(pos[:3], cfg.ws_min_mm, cfg.ws_max_mm))):
                    raise Unsafe([f'after the joint move to the ready pose the flange is at {[round(v) for v in pos]} '
                                  f'and the cups are {tilt:.0f} deg from pointing down: set ready_joints_deg '
                                  '(joints where the cups point down, inside the box)'])
                continue
            for seg in self._segments(pos, st.posx, max_step):
                r.movel(seg, vel=st.vel, acc=acc)
                d = math.dist(pos[:3], seg[:3])
                self._wait_arrived(lambda: r.position()[:3], seg[:3], 3.0, d / st.vel * 1.5 + 5.0, 'mm')
                pos = seg
        return plan

    def _wait_arrived(self, read, want, tol, timeout, unit):
        """Wait until the robot reports it is at `want` (within tol). The panel can report a move
        as finished before the arm gets there (the emulator never reports MOVING), so the next
        command (or the vacuum) must not be sent until the arm has actually arrived."""
        t0 = time.time()
        while True:
            now = read()
            err = max(abs(float(a) - float(b)) for a, b in zip(now, want)) if now else float('inf')
            if err <= tol:
                return
            if time.time() - t0 > timeout:
                raise Unsafe([f'move did not arrive: still {err:.1f} {unit} from the target after '
                              f'{timeout:.0f} s (now {[round(float(v), 1) for v in now]})'])
            time.sleep(0.1)

    # ---------------------------------------------------------------- step by step
    # go_to_brick() -> (look, check) -> pick() -> drop(). Each checks the robot is where the
    # previous step left it, so a jog or a protective stop in between makes it refuse.
    plan_now = None
    holding = False

    def go_to_brick(self, cam_T_obj=None, flange_posx=None, base_T_obj=None):
        """Find the brick's base pose, check the whole pick-and-drop plan, then move the cup to
        hover approach_mm above the brick and STOP there. The controller works out the joint
        angles (straight-line moves). Returns the plan; nothing is grabbed yet."""
        plan = self.plan(cam_T_obj, flange_posx, base_T_obj)
        self.log(str(plan))
        self.execute(plan, ('go',))
        self.plan_now, self.holding = plan, False
        return plan

    def _expect_at(self, step_name, tol_mm=5.0):
        if self.plan_now is None:
            raise Unsafe(['no brick targeted: call go_to_brick() first'])
        if self.cfg.dry_run:
            return
        want = [s for s in self.plan_now.steps if s.name == step_name][0].posx
        now = self.robot.position()
        d = math.dist(now[:3], want[:3])
        if d > tol_mm:
            raise Unsafe([f'robot is {d:.0f} mm away from "{step_name}" (moved since?); call go_to_brick() again'])

    def pick(self):
        """From the hover pose: down to the brick, suction on, lift to travel height."""
        self._expect_at('Hover over brick')
        self.execute(self.plan_now, ('pick',))
        self.holding = True
        return self.plan_now

    def drop(self):
        """Carry the held brick to drop_xy, release it, retreat."""
        if not self.holding:
            raise Unsafe(['not holding a brick: call pick() first'])
        self._expect_at('Up to travel height')
        self.execute(self.plan_now, ('drop',))
        self.holding, self.plan_now = False, None

    def pick_and_drop(self, cam_T_obj=None, flange_posx=None, base_T_obj=None):
        """All three in one go. Raises Unsafe before anything moves if a check fails;
        m1013_api errors (Blocked / Failed / Timeout) during the run."""
        plan = self.go_to_brick(cam_T_obj, flange_posx, base_T_obj)
        self.pick()
        self.drop()
        return plan

    def move_cup_to(self, base_xyz, yaw_deg=None, vel=None):
        """Move the cup face to a base-frame point with the tool pointing down (for calibration:
        touch a point, or check a calibration by pointing at a detected brick). Same box /
        reach / table checks as a pick; split into allowed step sizes."""
        cfg = self.cfg
        yaw = cfg.tool_yaw_deg if yaw_deg is None else yaw_deg
        x, y, z = (float(v) for v in base_xyz)
        goal = self.flange_for([x, y, z], yaw)
        reasons = []
        out = max([0.0] + [max(l - q, q - h) for q, l, h in zip(goal[:3], cfg.ws_min_mm, cfg.ws_max_mm)])
        if out > 0:
            reasons.append(f'flange target is {out:.0f} mm outside the workspace box')
        if math.hypot(x, y) < cfg.min_radius_mm:
            reasons.append('too close to the base axis')
        if math.dist(goal[:3], (0, 0, cfg.shoulder_z_mm)) > cfg.max_reach_mm:
            reasons.append('beyond the reach limit')
        if z < min(cfg.pick_surface_z_mm, cfg.drop_surface_z_mm) - 1e-6:
            reasons.append(f'cup z {z:.0f} mm is below the table')
        if reasons:
            raise Unsafe(reasons)
        if cfg.dry_run:
            self.log(f'DRY RUN: would move flange to {goal}')
            return goal
        self.ensure_ready_pose()
        pos = [float(v) for v in self.robot.position()]
        v = vel or cfg.touch_vel_mm_s
        for seg in self._segments(pos, goal, self._max_step()):
            self.robot.movel(seg, vel=v, acc=v * 2)
            self._wait_arrived(lambda: self.robot.position()[:3], seg[:3], 3.0,
                               math.dist(pos[:3], seg[:3]) / v * 1.5 + 5.0, 'mm')
            pos = seg
        return goal


# =====================================================================================
# Calibration helper that reads the robot pose for you
# =====================================================================================
class Recorder:
    """Collect calibration samples while you move the robot (panel, jog or movel).

        rec = Recorder('fixed', robot)                 # or 'eye_in_hand'
        # point method: touch a marker with the cup, then lift and photograph it
        rec.add_point(cam_xyz=[0.01, 0.02, 0.9], unit='m')   # base point = cup now (touching)
        ...
        calib = rec.solve(); calib.save('calib.json')
        # hand-eye method: rec.add_target(cam_T_target) at each robot pose, then rec.solve()
    """

    def __init__(self, mount, robot=None, tool_length_mm=150.0, tcp_mm=None):
        if mount not in MOUNTS:
            raise ValueError(f'mount must be one of {MOUNTS}')
        self.mount, self.L, self.tcp = mount, tool_length_mm, tcp_mm
        self.robot = robot if robot is not None else _robot_api()
        self.flange, self.cam_pts, self.base_pts, self.targets = [], [], [], []

    def _still_pose(self):
        s = self.robot.status()
        if s.get('state_name') != 'STANDBY':
            raise Unsafe([f'robot is {s.get("state_name")}: take samples only while it stands still'])
        return [float(v) for v in s['posx']]

    def add_point(self, cam_xyz, base_xyz=None, unit='mm', flange_posx=None):
        """One point sample. base_xyz default: where the cup face is now. For eye_in_hand,
        flange_posx is the pose when the image was taken (default: now)."""
        f = flange_posx if flange_posx is not None else self._still_pose()
        b = base_xyz if base_xyz is not None else cup_point(f, self.L, self.tcp)
        s = {'m': 1000.0, 'mm': 1.0}[unit]
        self.cam_pts.append([float(v) * s for v in cam_xyz])
        self.base_pts.append([float(v) for v in b])
        self.flange.append(list(f))
        return len(self.cam_pts)

    def add_target(self, cam_T_target, flange_posx=None):
        """One hand-eye sample: calibration target pose in the camera frame (4x4 mm)."""
        f = flange_posx if flange_posx is not None else self._still_pose()
        self.targets.append(as_T(cam_T_target))
        self.flange.append(list(f))
        return len(self.targets)

    def solve(self):
        if self.targets:
            return calibrate_hand_eye(self.flange, self.targets, self.mount)
        return calibrate_points(self.cam_pts, self.base_pts, self.mount,
                                self.flange if self.mount == 'eye_in_hand' else None)

    def save_samples(self, path):
        with open(path, 'w') as f:
            json.dump({'mount': self.mount, 'flange': self.flange, 'cam_points': self.cam_pts,
                       'base_points': self.base_pts, 'targets': [t.tolist() for t in self.targets]}, f, indent=1)
        return path


__all__ = ['Unsafe', 'to_T', 'inv_T', 'rot_x', 'rot_y', 'rot_z', 'zyz_to_R', 'R_to_zyz', 'posx_to_T',
           'T_to_posx', 'quat_to_R', 'R_to_quat', 'rvec_to_R', 'R_to_rvec', 'pose', 'as_T', 'is_rigid',
           'angle_between', 'Calibration', 'calibrate_hand_eye', 'calibrate_points', 'point_errors',
           'solve_ax_xb', 'kabsch', 'cam_to_base', 'cup_point', 'tcp_down_R', 'calibrate_tcp_pivot', 'tcp_from_flat', 'PickConfig', 'Step', 'Plan', 'Picker',
           'Recorder', 'MOUNTS']
