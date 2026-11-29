"""Rigid-transform helpers. Everything is mm and degrees; 4x4 homogeneous matrices.

Doosan posx = [x, y, z (mm), A, B, C (deg)], orientation as ZYZ Euler: R = Rz(A) Ry(B) Rz(C).
(Same convention as the M1013 controller and the VIsion Plugin's cam2robot.py.)
"""
import math

import numpy as np


def to_T(R=None, t=None):
    T = np.eye(4)
    if R is not None:
        T[:3, :3] = np.asarray(R, float)
    if t is not None:
        T[:3, 3] = np.asarray(t, float).reshape(3)
    return T


def inv_T(T):
    T = np.asarray(T, float)
    R, t = T[:3, :3], T[:3, 3]
    return to_T(R.T, -R.T @ t)


def rot_x(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]], float)


def rot_y(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]], float)


def rot_z(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]], float)


def wrap180(deg):
    return (deg + 180.0) % 360.0 - 180.0


def zyz_to_R(a, b, c):
    return rot_z(a) @ rot_y(b) @ rot_z(c)


def R_to_zyz(R, c_hint=0.0):
    """Rotation -> Doosan (A, B, C) deg with B in [0, 180]. At B = 0 / 180 only A+C / A-C is
    defined; then C = c_hint."""
    R = np.asarray(R, float)
    sb = math.hypot(R[0, 2], R[1, 2])
    b = math.degrees(math.atan2(sb, R[2, 2]))
    if sb > 1e-9:
        a = math.degrees(math.atan2(R[1, 2], R[0, 2]))
        c = math.degrees(math.atan2(R[2, 1], -R[2, 0]))
    elif R[2, 2] > 0:
        c = c_hint
        a = math.degrees(math.atan2(R[1, 0], R[0, 0])) - c
    else:
        c = c_hint
        a = math.degrees(math.atan2(-R[0, 1], -R[0, 0])) + c
        b = 180.0
    return [wrap180(a), b, wrap180(c)]


def posx_to_T(posx):
    p = [float(v) for v in posx]
    if len(p) != 6:
        raise ValueError(f'posx needs 6 numbers [x, y, z, A, B, C], got {len(p)}')
    return to_T(zyz_to_R(*p[3:6]), p[:3])


def T_to_posx(T, c_hint=0.0):
    T = np.asarray(T, float)
    return [float(v) for v in T[:3, 3]] + R_to_zyz(T[:3, :3], c_hint)


def as_T(p):
    """4x4, posx (6) or point (3) -> 4x4 mm."""
    a = np.asarray(p, float)
    if a.shape == (4, 4):
        return a.copy()
    if a.shape == (6,):
        return posx_to_T(a)
    if a.shape == (3,):
        return to_T(None, a)
    raise ValueError(f'expected a 4x4 matrix, a posx [x,y,z,A,B,C] or a point [x,y,z]; got shape {a.shape}')


def is_rigid(T, tol=1e-4):
    T = np.asarray(T, float)
    if T.shape != (4, 4) or not np.all(np.isfinite(T)):
        return False
    R = T[:3, :3]
    return bool(np.allclose(R.T @ R, np.eye(3), atol=tol) and abs(np.linalg.det(R) - 1) < tol
                and np.allclose(T[3], [0, 0, 0, 1], atol=tol))


def rotvec(R):
    """Rotation matrix -> rotation vector (axis * angle), degrees."""
    R = np.asarray(R, float)
    cos = max(-1.0, min(1.0, (np.trace(R) - 1) / 2))
    ang = math.acos(cos)
    if ang < 1e-9:
        return np.zeros(3)
    if abs(ang - math.pi) < 1e-6:
        # 180 deg: axis from the diagonal
        M = (R + np.eye(3)) / 2
        ax = np.sqrt(np.clip(np.diag(M), 0, None))
        i = int(np.argmax(ax))
        ax = M[:, i] / math.sqrt(M[i, i])
        return ax / np.linalg.norm(ax) * math.degrees(ang)
    ax = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / (2 * math.sin(ang))
    return ax * math.degrees(ang)


def angle_deg(R):
    return float(np.linalg.norm(rotvec(R)))


def rpy_deg(R):
    """Fixed-axis roll/pitch/yaw (X, then Y, then Z) in degrees: R = Rz(y) Ry(p) Rx(r)."""
    R = np.asarray(R, float)
    p = math.degrees(math.asin(max(-1.0, min(1.0, -R[2, 0]))))
    r = math.degrees(math.atan2(R[2, 1], R[2, 2]))
    y = math.degrees(math.atan2(R[1, 0], R[0, 0]))
    return [r, p, y]


def rounded(v, nd=2):
    return [round(float(x), nd) for x in np.asarray(v, float).reshape(-1)]


def R_to_quat(R):
    """Rotation -> quaternion [x, y, z, w] (ROS order), w >= 0."""
    R = np.asarray(R, float)
    t = np.trace(R)
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        q = [(R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s]
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        q = [0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s, (R[2, 1] - R[1, 2]) / s]
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        q = [(R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s, (R[0, 2] - R[2, 0]) / s]
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        q = [(R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s, (R[1, 0] - R[0, 1]) / s]
    q = np.asarray(q)
    q /= np.linalg.norm(q)
    return (q if q[3] >= 0 else -q).tolist()


def quat_to_R(q):
    x, y, z, w = (float(v) for v in q)
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-9:
        raise ValueError('zero quaternion')
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def parse_tf_echo(text):
    """Pose from `ros2 run tf2_ros tf2_echo base_link link_6` output (Translation in m, Quaternion
    [x, y, z, w]) -> posx [mm, deg]."""
    import re
    def vec(label):
        m = re.search(label + r'[^\[]*\[([^\]]+)\]', text)
        return [float(v) for v in m.group(1).split(',')] if m else None
    t = vec('Translation')
    q = vec('Quaternion')
    if t is None or q is None or len(t) != 3 or len(q) != 4:
        raise ValueError('could not find "Translation: [x, y, z]" and "Rotation: in Quaternion [x, y, z, w]" in the pasted text')
    return T_to_posx(to_T(quat_to_R(q), np.asarray(t) * 1000.0))
