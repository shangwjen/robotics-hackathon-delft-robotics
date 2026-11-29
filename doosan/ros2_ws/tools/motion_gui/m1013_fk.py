# [Written by Claude, 2026-11-29]
"""Forward kinematics of the Doosan M1013, pure Python (no ROS, no numpy), for the motion panel's 3D view.

The joint origins are copied from Doosan's m1013.urdf (dsr_description2), so the drawn arm matches what
MoveIt plans with. fk(q) gives every joint origin in base_link (metres) plus the flange (link_6) rotation.
"""
import math

# (name, xyz, rpy) of joint_1..joint_6; every joint turns about its own z axis.
M1013_JOINTS = [
    ('joint_1', (0.0, 0.0, 0.1525), (0.0, 0.0, 0.0)),
    ('joint_2', (0.0, 0.0345, 0.0), (0.0, -1.571, -1.571)),
    ('joint_3', (0.62, 0.0, 0.0), (0.0, 0.0, 1.571)),
    ('joint_4', (0.0, -0.559, 0.0), (1.571, 0.0, 0.0)),
    ('joint_5', (0.0, 0.0, 0.0), (-1.571, 0.0, 0.0)),
    ('joint_6', (0.0, -0.121, 0.0), (1.571, 0.0, 0.0)),
]
JOINT_NAMES = [j[0] for j in M1013_JOINTS]


def _matmul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def _origin(xyz, rpy):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    # URDF: R = Rz(yaw) * Ry(pitch) * Rx(roll)
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, xyz[0]],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, xyz[1]],
            [-sp, cp * sr, cp * cr, xyz[2]],
            [0.0, 0.0, 0.0, 1.0]]


def _rotz(q):
    c, s = math.cos(q), math.sin(q)
    return [[c, -s, 0.0, 0.0], [s, c, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]]


_ORIGINS = [_origin(xyz, rpy) for _, xyz, rpy in M1013_JOINTS]


def fk(q):
    """q: 6 joint angles (rad). Returns (points, flange_rot): points = [base, j1..j6 origins] as [x, y, z] in
    metres in base_link (the last one is the flange), flange_rot = 3x3 rotation of link_6 (columns = its axes)."""
    t = [[1.0, 0, 0, 0], [0, 1.0, 0, 0], [0, 0, 1.0, 0], [0, 0, 0, 1.0]]
    pts = [[0.0, 0.0, 0.0]]
    for origin, angle in zip(_ORIGINS, q):
        t = _matmul(_matmul(t, origin), _rotz(angle))
        pts.append([t[0][3], t[1][3], t[2][3]])
    return pts, [row[:3] for row in t[:3]]


def tool_box_corners(points, rot, box_mm):
    """8 corners (m) of the tool collision box: box_mm = [a, b, depth], centred on the flange axis,
    from the flange face to depth in front of it (as robot_motion attaches it)."""
    a, b, d = (v / 1000.0 for v in box_mm)
    f = points[-1]
    out = []
    for x in (-a / 2, a / 2):
        for y in (-b / 2, b / 2):
            for z in (0.0, d):
                out.append([f[i] + rot[i][0] * x + rot[i][1] * y + rot[i][2] * z for i in range(3)])
    return out


def joints_from_names(names, positions):
    """joint_1..joint_6 in order from a JointState / trajectory (None if one is missing)."""
    pos = dict(zip(names, positions))
    q = [pos.get(n) for n in JOINT_NAMES]
    return None if None in q else q
