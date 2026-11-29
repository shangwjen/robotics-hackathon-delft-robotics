"""Fine-alignment calculation: detected brick (camera frame) -> robot base frame -> the
translation and rotation that would put the suction-tool TCP on the brick's top face.

    base_T_cam   = base_T_flange(capture-time pose) @ T_flange_cam      (wrist calibration)
    base_T_brick = base_T_cam @ cam_T_brick                             (detection)
    base_T_tcp   = base_T_flange @ T_flange_tcp                         (suction-tool TCP)

The result is a PROPOSAL for review. Nothing here talks to the robot.
TCP convention: TCP z points out of the cup face (toward the brick), TCP x along the cup line
(aligned with the brick's long side). A brick is symmetric, so yaw is taken modulo 180 deg and
the smaller rotation is proposed.
"""
import math
import time

import numpy as np

from . import transforms as tf


class Refused(ValueError):
    """The conversion cannot be made (missing calibration, TCP or capture-time pose)."""

    def __init__(self, reasons):
        self.reasons = list(reasons)
        super().__init__('; '.join(self.reasons))


def _target_R(n_base, x_base, R_cur):
    z = -np.asarray(n_base, float)
    z /= np.linalg.norm(z)
    best = None
    for s in (1.0, -1.0):
        x = s * np.asarray(x_base, float)
        x = x - z * (x @ z)
        x /= np.linalg.norm(x)
        R = np.column_stack([x, np.cross(z, x), z])
        ang = tf.angle_deg(R_cur.T @ R)
        if best is None or ang < best[1]:
            best = (R, ang)
    return best[0]


def correction(cand, calib, tcp, flange_posx, settings, capture_meta=None):
    """cand: detect.Candidate (or its JSON with 'cam_T_brick'); calib: config.load_calibration()
    result or None; tcp: config.load_tcp() result or None; flange_posx: [x,y,z,A,B,C] at capture
    time or None. Raises Refused when the conversion is impossible; otherwise returns a dict with
    the proposed correction and a 'suitable' flag + reasons."""
    meta = capture_meta or {}
    refuse = []
    if calib is None:
        refuse.append('no wrist-camera calibration loaded (config/calib_wrist.json): cannot convert camera to robot coordinates')
    if tcp is None:
        refuse.append('no suction-tool TCP loaded (config/tcp.json)')
    if flange_posx is None:
        refuse.append('no robot flange pose for this capture: enter the pose the robot had (standing still) when the frame was taken')
    else:
        try:
            fp = [float(v) for v in flange_posx]
            if len(fp) != 6 or not all(math.isfinite(v) for v in fp):
                raise ValueError
        except (TypeError, ValueError):
            refuse.append(f'flange pose must be 6 numbers [x, y, z mm, A, B, C deg], got {flange_posx!r}')
    if refuse:
        raise Refused(refuse)
    c = settings['correction']
    T_cb = np.asarray(cand['cam_T_brick'] if isinstance(cand, dict) else cand.cam_T_brick, float)
    status = cand['status'] if isinstance(cand, dict) else cand.status
    cwarn = cand['warnings'] if isinstance(cand, dict) else [{'level': l, 'code': k, 'text': t} for l, k, t in cand.warnings]

    T_bf = tf.posx_to_T(fp)
    T_fc = calib['T_flange_cam']
    T_ft = tcp['T_flange_tcp']
    T_bc = T_bf @ T_fc
    T_bb = T_bc @ T_cb
    T_bt = T_bf @ T_ft
    p_brick = T_bb[:3, 3]
    n_brick = T_bb[:3, 2]
    x_brick = T_bb[:3, 0]
    R_t = _target_R(n_brick, x_brick, T_bt[:3, :3])
    p_t = p_brick + n_brick * float(c['standoff_mm'])
    T_target = tf.to_T(R_t, p_t)

    dp = p_t - T_bt[:3, 3]
    R_db = R_t @ T_bt[:3, :3].T
    T_tool = tf.inv_T(T_bt) @ T_target
    rv_tool = tf.rotvec(T_tool[:3, :3])
    z_tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(T_bt[:3, 2] @ R_t[:, 2])))))
    # yaw about the tool axis after removing the tilt part
    yaw_tool = math.degrees(math.atan2(T_tool[1, 0], T_tool[0, 0]))
    T_flange_target = T_target @ tf.inv_T(T_ft)
    c_hint = fp[5]
    brick_yaw = math.degrees(math.atan2(x_brick[1], x_brick[0]))
    brick_yaw = (brick_yaw + 90.0) % 180.0 - 90.0
    brick_tilt_base = math.degrees(math.acos(max(-1.0, min(1.0, float(n_brick[2])))))

    flags = []
    if status != 'ok':
        flags.append(f'selected detection is {status}: ' + '; '.join(w['text'] for w in cwarn))
    if calib['info'].get('example'):
        flags.append('the wrist calibration is the EXAMPLE file, not a measured calibration')
    if calib['info'].get('estimate'):
        flags.append('the wrist calibration is a rough ESTIMATE (scan/photos), not measured on the robot')
    if tcp['info'].get('estimate'):
        flags.append('the suction-tool TCP is a rough ESTIMATE (scan/photos), not taught on the robot')
    if tcp['info'].get('example'):
        flags.append('the suction-tool TCP is the EXAMPLE file, not a taught TCP')
    res = calib['info'].get('residual_mm')
    if res is None:
        flags.append('calibration has no residual: its accuracy is unknown')
    elif res > float(c['max_calib_residual_mm']):
        flags.append(f'calibration residual {res:.1f} mm is above {c["max_calib_residual_mm"]:g} mm')
    dist = float(np.linalg.norm(dp))
    ang = tf.angle_deg(R_db)
    # split: along the brick normal (approach, expected) and across it (the alignment error)
    approach = float(-(dp @ n_brick))
    lateral_v = dp + n_brick * approach
    lateral = float(np.linalg.norm(lateral_v))
    if lateral > float(c['max_translation_mm']):
        flags.append(f'sideways offset {lateral:.0f} mm is more than a fine alignment ({c["max_translation_mm"]:g} mm): '
                     'check the pose / calibration, or re-centre over the brick first')
    if approach < -5.0:
        flags.append(f'the target is {-approach:.0f} mm ABOVE the current TCP along the brick normal: '
                     'TCP already below the brick top? check the TCP and the pose')
    if ang > float(c['max_rotation_deg']):
        flags.append(f'rotation {ang:.0f} deg is above {c["max_rotation_deg"]:g} deg')
    if brick_tilt_base > float(settings['detection']['max_tilt_deg']):
        flags.append(f'brick top face is {brick_tilt_base:.1f} deg from level in the robot base frame '
                     '(tilted brick, or calibration / pose wrong)')
    age = meta.get('pose_delay_s')
    if age is not None and age > float(c['pose_max_age_s']):
        flags.append(f'robot pose was entered {age:.0f} s after the capture: make sure the robot did not move in between')
    fwd = np.asarray(meta.get('view_axis_cam', [1.0, 0.0, 0.0]), float)
    if T_cb[:3, 3] @ fwd <= 0:
        flags.append('brick is behind the camera (along the viewing direction): wrong frame convention?')

    def pose_json(T, c_hint=0.0):
        return {'posx': tf.rounded(tf.T_to_posx(T, c_hint), 2), 'position_mm': tf.rounded(T[:3, 3], 2),
                'z_axis': tf.rounded(T[:3, 2], 4), 'x_axis': tf.rounded(T[:3, 0], 4)}

    stages = _stages(T_bt, T_ft, T_target, p_brick, yaw_tool, settings, flags, c_hint)
    return {
        'suitable': not flags,
        'stages': stages,
        'overlay_cam_mm': _overlay(T_bt, stages, p_brick, n_brick, tf.inv_T(T_bc), settings['brick']),
        'flags': flags,
        'motion_command_sent': False,
        'frames': {
            'camera': meta.get('frame_name', 'O3R user frame'), 'camera_axes': meta.get('frame_axes', ''),
            'base': 'robot base frame (Doosan), mm / deg, posx = [x, y, z, A, B, C] ZYZ Euler',
            'tool': 'suction-tool TCP frame: z out of the cups toward the brick, x along the cup line',
        },
        'units': {'length': 'mm', 'angle': 'deg'},
        'inputs': {
            'flange_posx_at_capture': tf.rounded(fp, 3),
            'pose_source': meta.get('pose_source', ''),
            'calibration': calib['info'], 'tcp': tcp['info'],
            'standoff_mm': float(c['standoff_mm']),
        },
        'brick_base': {**pose_json(T_bb), 'yaw_deg_mod180': round(brick_yaw, 2),
                       'tilt_from_level_deg': round(brick_tilt_base, 2)},
        'camera_base': pose_json(T_bc),
        'tcp_current': pose_json(T_bt, c_hint),
        'tcp_target': pose_json(T_target, c_hint),
        'flange_target': pose_json(T_flange_target, c_hint),
        'delta_base': {'translation_mm': tf.rounded(dp, 2), 'distance_mm': round(dist, 2),
                       'sideways_mm': tf.rounded(lateral_v, 2), 'sideways_distance_mm': round(lateral, 2),
                       'approach_along_normal_mm': round(approach, 2),
                       'rotation_vector_deg': tf.rounded(tf.rotvec(R_db), 3), 'rotation_deg': round(ang, 3),
                       'note': 'translate the TCP by translation_mm, rotate about the TCP point by rotation_vector_deg (base axes)'},
        'delta_tool': {'translation_mm': tf.rounded(T_tool[:3, 3], 2),
                       'rotation_vector_deg': tf.rounded(rv_tool, 3),
                       'rpy_deg': tf.rounded(tf.rpy_deg(T_tool[:3, :3]), 3),
                       'yaw_about_tool_z_deg': round(yaw_tool, 3), 'tilt_change_deg': round(z_tilt, 3),
                       'note': 'the same correction in the current TCP frame (relative move in tool coordinates)'},
        'computed_at': time.strftime('%Y-%m-%d %H:%M:%S'),
    }


def _moveit_pose(T, frame_id):
    q = tf.R_to_quat(T[:3, :3])
    p = T[:3, 3] / 1000.0
    return {'header': {'frame_id': frame_id},
            'pose': {'position': {'x': round(float(p[0]), 5), 'y': round(float(p[1]), 5), 'z': round(float(p[2]), 5)},
                     'orientation': {'x': round(q[0], 6), 'y': round(q[1], 6), 'z': round(q[2], 6), 'w': round(q[3], 6)}}}


def _footprint(T, p_brick, n_brick, brick):
    """Tool footprint for the picture: a brick-sized rectangle in the brick top plane, centred where
    the tool axis meets that plane's level under the TCP, long side along the tool x axis projected
    into the plane. Points: 4 corners, centre, tip of the x direction."""
    L, W = float(brick['length_mm']) / 2, float(brick['width_mm']) / 2
    n = n_brick / np.linalg.norm(n_brick)
    c = T[:3, 3] + n * float((p_brick - T[:3, 3]) @ n)      # TCP dropped onto the brick plane
    x = T[:3, 0] - n * float(T[:3, 0] @ n)
    if np.linalg.norm(x) < 0.2:                             # tool x almost along the normal
        x = T[:3, 1] - n * float(T[:3, 1] @ n)
    x = x / np.linalg.norm(x)
    y = np.cross(n, x)
    return [c + x * a + y * b for a, b in ((L, W), (-L, W), (-L, -W), (L, -W), (0, 0), (L * 1.25, 0))]


def _overlay(T_bt, stages, p_brick, n_brick, T_cb_inv, brick):
    """Footprints of the current tool and of each stage, in the camera frame (mm), for drawing."""
    def cam(pts):
        return [tf.rounded((T_cb_inv @ np.r_[q, 1.0])[:3], 2) for q in pts]
    out = {'now': cam(_footprint(T_bt, p_brick, n_brick, brick))}
    for sg in stages:
        out[sg['stage']] = cam(_footprint(tf.posx_to_T(sg['tcp_posx']), p_brick, n_brick, brick))
    return out


def _stages(T_bt, T_ft, T_target, p_brick, yaw_tool, settings, flags, c_hint):
    """Proposed staged moves (TCP and flange targets), each a separate MoveIt goal:
      1 rotate only:   turn about the TCP's own z axis by the brick yaw; TCP position unchanged
      2 rotate + XY:   stage-1 orientation, TCP moved in base X/Y over the brick centre; height unchanged
    Approach / contact (Z) is deliberately not proposed yet."""
    st = settings['stages']
    T_inv_ft = tf.inv_T(T_ft)
    R1 = T_bt[:3, :3] @ tf.rot_z(yaw_tool)
    T1 = tf.to_T(R1, T_bt[:3, 3])
    p2 = np.array([T_target[0, 3], T_target[1, 3], T_bt[2, 3]])
    T2 = tf.to_T(R1, p2)
    out = []
    for name, T, what in (('1_rotate', T1, 'rotate about the tool axis only (TCP stays where it is)'),
                          ('2_rotate_xy', T2, 'same rotation, then move the TCP in base X/Y over the brick (height unchanged)')):
        F = T @ T_inv_ft
        d = T[:3, 3] - T_bt[:3, 3]
        rot = tf.angle_deg(T_bt[:3, :3].T @ T[:3, :3])
        lim = []
        if name == '1_rotate' and rot > float(st['max_stage1_rotation_deg']):
            lim.append(f'rotation {rot:.0f} deg is above the stage limit {st["max_stage1_rotation_deg"]:g} deg')
        if name == '2_rotate_xy' and math.hypot(d[0], d[1]) > float(st['max_stage2_xy_mm']):
            lim.append(f'XY move {math.hypot(d[0], d[1]):.0f} mm is above the stage limit {st["max_stage2_xy_mm"]:g} mm')
        out.append({
            'stage': name, 'what': what,
            'ok_to_review': not flags and not lim, 'limits': lim,
            'delta': {'translation_mm': tf.rounded(d, 2), 'xy_mm': round(float(math.hypot(d[0], d[1])), 2),
                      'rotation_about_tool_z_deg': round(float(yaw_tool), 2), 'total_rotation_deg': round(rot, 2)},
            'tcp_posx': tf.rounded(tf.T_to_posx(T, c_hint), 2),
            'flange_posx': tf.rounded(tf.T_to_posx(F, c_hint), 2),
            'moveit_flange': {'link': st['ee_link'], **_moveit_pose(F, st['frame_id'])},
            'moveit_tcp': _moveit_pose(T, st['frame_id']),
        })
    return out
