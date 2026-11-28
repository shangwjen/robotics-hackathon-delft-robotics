"""Observation-only wrist-camera transform and correction calculations.

All transforms are homogeneous 4x4 matrices with translations in metres.
The name A_T_B means coordinates in B are mapped into A. No function in
this module connects to a robot or sends motion commands.
"""
import math
import numpy as np


class GeometryError(ValueError):
    """Inputs cannot produce a trustworthy geometric proposal."""


def rigid_transform(value, name):
    """Validate a finite, right-handed rigid transform without modifying it."""
    try:
        matrix = np.asarray(value, dtype=float)
    except (TypeError, ValueError) as error:
        raise GeometryError(f'{name} must be a numeric 4x4 matrix') from error
    if matrix.shape != (4, 4) or not np.isfinite(matrix).all():
        raise GeometryError(f'{name} must be a finite 4x4 matrix')
    rotation = matrix[:3, :3]
    if (not np.allclose(matrix[3], [0, 0, 0, 1], atol=1e-6, rtol=0)
            or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-5, rtol=0)
            or not np.isclose(np.linalg.det(rotation), 1.0, atol=1e-5, rtol=0)):
        raise GeometryError(f'{name} is not a right-handed rigid transform')
    return matrix


def invert_transform(matrix):
    matrix = rigid_transform(matrix, 'transform')
    result = np.eye(4)
    result[:3, :3] = matrix[:3, :3].T
    result[:3, 3] = -result[:3, :3] @ matrix[:3, 3]
    return result


def rotation_vector_degrees(rotation):
    """Shortest rotation vector in degrees, including the 180-degree case."""
    cosine = float(np.clip((np.trace(rotation) - 1) / 2, -1, 1))
    angle = math.acos(cosine)
    if angle < 1e-9:
        return [0.0, 0.0, 0.0]
    if math.pi - angle < 1e-5:
        # The skew formula is undefined at pi; use the unit eigenvector.
        values, vectors = np.linalg.eigh((rotation + rotation.T) / 2)
        axis = vectors[:, np.argmax(values)]
    else:
        axis = np.array([rotation[2, 1] - rotation[1, 2],
                         rotation[0, 2] - rotation[2, 0],
                         rotation[1, 0] - rotation[0, 1]]) / (2 * math.sin(angle))
    return (axis * math.degrees(angle)).tolist()


def compute_correction(camera_T_brick, flange_T_camera, flange_T_tcp,
                       base_T_flange, brick_T_tcp_target, *, capture_time,
                       pose_time, stationary, camera_frame, calibration_frame,
                       max_skew_s=0.1):
    """Calculate a proposal, with no reachability, collision, or motion check.

    `brick_T_tcp_target` is the explicitly supplied desired TCP pose in the
    observed brick frame. It must be derived from the real suction tool and
    task; this module does not infer cup orientation or an approach height.
    capture_time and pose_time must use the same seconds-based clock. The
    caller must attest the robot was stationary during image and pose capture.
    A matching frame identifier binds camera calibration to its XYZ frame and
    current ifm user-frame extrinsic settings.
    """
    if stationary is not True:
        raise GeometryError('Stationary capture must be explicitly confirmed')
    if not isinstance(camera_frame, str) or not camera_frame.strip() or camera_frame != calibration_frame:
        raise GeometryError('Camera frame and calibration frame must be specified and match')
    try:
        capture, pose, skew = float(capture_time), float(pose_time), float(max_skew_s)
    except (TypeError, ValueError) as error:
        raise GeometryError('Capture time, pose time and skew must be numeric seconds') from error
    if not all(math.isfinite(t) for t in (capture, pose, skew)) or skew < 0 or abs(capture-pose) > skew:
        raise GeometryError('Robot pose and image timestamps do not match within the allowed skew')
    cam_brick = rigid_transform(camera_T_brick, 'camera_T_brick')
    flange_cam = rigid_transform(flange_T_camera, 'flange_T_camera')
    flange_tcp = rigid_transform(flange_T_tcp, 'flange_T_tcp')
    base_flange = rigid_transform(base_T_flange, 'base_T_flange')
    brick_target = rigid_transform(brick_T_tcp_target, 'brick_T_tcp_target')
    base_brick = base_flange @ flange_cam @ cam_brick
    current_tcp = base_flange @ flange_tcp
    target_tcp = base_brick @ brick_target
    target_flange = target_tcp @ invert_transform(flange_tcp)
    rot_delta = target_tcp[:3, :3] @ current_tcp[:3, :3].T
    return {
        'units': {'translation': 'm', 'rotation': 'deg', 'timestamps': 's'},
        'camera_frame': camera_frame,
        'timestamp_skew_s': abs(capture-pose),
        'base_T_brick': base_brick.tolist(),
        'base_T_tcp_current': current_tcp.tolist(),
        'base_T_tcp_target': target_tcp.tolist(),
        'base_T_flange_target': target_flange.tolist(),
        'tcp_translation_delta_base_m': (target_tcp[:3, 3] - current_tcp[:3, 3]).tolist(),
        'tcp_rotation_delta_base_deg': rotation_vector_degrees(rot_delta),
        'warning': 'Geometric proposal only. No reachability, collision, tool clearance or robot motion is checked.',
    }
