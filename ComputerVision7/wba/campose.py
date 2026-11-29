"""Camera-only correction: no robot flange pose needed.

From one depth frame we get, in the camera (O3R user) frame:
  * the table plane (RANSAC, normal toward the camera = "up"),
  * the selected brick's top face (centre, long axis), checked against the known brick size.
From those we build a BRICK frame W:
  origin = top-face centre of the brick, z = table normal (up), x = brick long axis in the table plane.
The camera pose in W follows directly (camera height above the table, tilt, yaw vs the brick).

With the fixed hardware mounting (T_flange_cam from calib_wrist.json, T_flange_tcp from tcp.json) the
tool pose in W is known too, so the staged moves can be given as RELATIVE moves of the flange
(link_6 frame) - the robot's absolute pose / flange angle is never used.

  stage 1  rotate:     turn about the vertical (table normal) through the TCP until the tool x axis
                       lines up with the brick long axis (mod 180, smallest turn). Height unchanged.
  stage 2  rotate+XY:  same, then move the TCP parallel to the table until it is over the brick centre.
                       Height above the table unchanged.
Nothing is ever sent to the robot.
"""
import math

import numpy as np

from . import transforms as tf


def _unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def _rot_axis(axis, deg):
    a = _unit(axis)
    t = math.radians(deg)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(t) * K + (1 - math.cos(t)) * K @ K


def _fold180(deg):
    """Angle mod 180 into (-90, 90]: a brick looks the same turned by 180 deg."""
    d = (deg + 90.0) % 180.0 - 90.0
    return 90.0 if d == -90.0 else d


def brick_frame(cand, table, brick, opts=None):
    """T_cam_W (4x4 mm) and notes. table: detection 'table' dict (may be empty)."""
    T_cb = np.asarray(cand['cam_T_brick'] if isinstance(cand, dict) else cand.cam_T_brick, float)
    top_n = T_cb[:3, 2]
    notes, flags = [], []
    if table and table.get('is_table'):
        n = _unit(table['normal_cam'])
        if n @ top_n < 0:
            n = -n
        p_table = np.asarray(table['point_cam_mm'], float)
        table_src = 'table plane fitted from depth'
    else:
        n = _unit(top_n)
        p_table = T_cb[:3, 3] - n * float(brick['height_mm'])
        table_src = f'no table in view: assumed {brick["height_mm"]:g} mm below the brick top (brick lying flat)'
        flags.append('table not visible: the table plane is assumed from the brick top and the brick height')
    # brick top centre, x = long axis projected into the table plane
    c = T_cb[:3, 3]
    x = T_cb[:3, 0] - n * float(T_cb[:3, 0] @ n)
    x = _unit(x)
    y = np.cross(n, x)
    T_cw = tf.to_T(np.column_stack([x, y, n]), c)
    h_top = float((c - p_table) @ n)
    tol = float((opts or {}).get('table_from_brick_tol_mm', 5.0))
    if table_src.startswith('table') and abs(h_top - float(brick['height_mm'])) > tol \
            and (opts or {}).get('anchor_on_brick', True):
        # the brick top (matt concrete) is the reliable surface; shiny / translucent table covers
        # (bubble wrap, foil) read too far in ToF. Keep the table's tilt, place it brick-height below the top.
        off = h_top - float(brick['height_mm'])
        flags.append(f'the table surface reads {off:+.0f} mm vs. a {brick["height_mm"]:g} mm brick '
                     f'(shiny / translucent cover such as bubble wrap?) - using brick top minus {brick["height_mm"]:g} mm as the table')
        info_table_measured = round(h_top, 1)
        p_table = c - n * float(brick['height_mm'])
        table_src = f'brick top minus {brick["height_mm"]:g} mm (measured table read {off:+.0f} mm off)'
        h_top = float(brick['height_mm'])
    else:
        info_table_measured = round(h_top, 1)
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(abs(top_n @ n))))))
    L = cand['length_mm'] if isinstance(cand, dict) else cand.length_mm
    W = cand['width_mm'] if isinstance(cand, dict) else cand.width_mm
    size_err = [round(L - float(brick['length_mm']), 1), round(W - float(brick['width_mm']), 1)]
    h_err = round(h_top - float(brick['height_mm']), 1)
    if max(abs(size_err[0]), abs(size_err[1])) > 20:
        flags.append(f'top face measures {L:.0f} x {W:.0f} mm, expected {brick["length_mm"]:g} x {brick["width_mm"]:g}')
    if table_src.startswith('table') and abs(h_err) > 15:
        flags.append(f'brick top is {h_top:.0f} mm above the table, expected {brick["height_mm"]:g} mm')
    h_err = round(info_table_measured - float(brick['height_mm']), 1)
    if tilt > 5:
        flags.append(f'brick top is {tilt:.1f} deg from parallel to the table')
    return T_cw, {'table_source': table_src, 'brick_top_above_table_mm': round(h_top, 1),
                  'brick_top_above_measured_table_mm': info_table_measured,
                  'brick_height_error_mm': h_err, 'top_size_error_mm': size_err,
                  'brick_tilt_vs_table_deg': round(tilt, 2), 'table_point_cam_mm': tf.rounded(p_table, 1),
                  'table_normal_cam': tf.rounded(n, 4)}, flags


def camera_pose(T_cw, info, optics=None):
    """Camera pose described in the brick frame W. optics: {'R': columns image-right, image-down,
    viewing direction (camera frame), 'o': optical centre in the camera frame, mm} - found from the
    data (camera.optical_axes / optical_centre); default = O3R X forward, Y left, Z up, origin."""
    T_wc = tf.inv_T(T_cw)
    R_opt = np.asarray((optics or {}).get('R', np.column_stack([[0, -1.0, 0], [0, 0, -1.0], [1.0, 0, 0]])), float)
    o = np.asarray((optics or {}).get('o', [0.0, 0.0, 0.0]), float)
    p = T_wc[:3, :3] @ o + T_wc[:3, 3]      # optical centre in W
    view = T_wc[:3, :3] @ R_opt[:, 2]
    up_cam = -(T_wc[:3, :3] @ R_opt[:, 1])  # image 'up'
    look_down = math.degrees(math.acos(max(-1.0, min(1.0, float(-view[2])))))
    # yaw of the camera 'up' axis (projected on the table) vs the brick long axis
    yaw = math.degrees(math.atan2(up_cam[1], up_cam[0]))
    h_table = float(p[2]) + info['brick_top_above_table_mm']
    return {
        'T_brick_cam': [tf.rounded(r, 4) for r in T_wc],
        'position_in_brick_frame_mm': tf.rounded(p, 1),
        'height_above_table_mm': round(h_table, 1),
        'height_above_brick_top_mm': round(float(p[2]), 1),
        'horizontal_offset_from_brick_centre_mm': round(float(math.hypot(p[0], p[1])), 1),
        'view_axis_from_straight_down_deg': round(look_down, 2),
        'camera_up_axis_yaw_vs_brick_deg': round(yaw, 2),
        'rpy_in_brick_frame_deg': tf.rounded(tf.rpy_deg(T_wc[:3, :3]), 2),
        'optical_centre_in_camera_frame_mm': tf.rounded(o, 1),
        'view_axis_in_camera_frame': tf.rounded(R_opt[:, 2], 3),
        'note': 'position / height of the optical centre (the point the depth image is measured from)',
    }


def _opt_json(optics):
    if not optics:
        return {'R': [[0, 0, 1], [-1, 0, 0], [0, -1, 0]], 'o': [0, 0, 0]}
    return {'R': [tf.rounded(r, 4) for r in np.asarray(optics['R'], float)], 'o': tf.rounded(optics['o'], 1)}


def _moveit_rel(T, link):
    q = tf.R_to_quat(T[:3, :3])
    return {'header': {'frame_id': link},
            'pose': {'position': {k: round(float(v) / 1000.0, 5) for k, v in zip('xyz', T[:3, 3])},
                     'orientation': {k: round(float(v), 6) for k, v in zip('xyzw', q)}}}


def base_partial(T_w, info, table_z_base=0.0):
    """The robot base stands on the same plane as the brick, so the table normal is base +Z and
    heights above the table are base Z values. Yaw about Z and X/Y stay unknown without the robot pose."""
    z = float(T_w[2, 3]) + info['brick_top_above_table_mm'] + table_z_base
    B = math.degrees(math.acos(max(-1.0, min(1.0, float(T_w[2, 2])))))    # ZYZ B: angle of the frame z from base +Z
    return {'z_base_mm': round(z, 1), 'zyz_B_deg': round(B, 2)}


def correction(cand, table, brick, calib, tcp, settings, flange_posx=None, optics=None):
    """Camera-only correction. Returns a dict; 'stages' is empty (with reasons) when the mounting is missing."""
    T_cw, info, flags = brick_frame(cand, table, brick, settings.get('campose', {}))
    cam = camera_pose(T_cw, info, optics)
    out = {
        'method': 'camera only: camera pose from the table plane and the brick top (no flange pose used)',
        'frames': {'W': 'brick frame: origin = brick top-face centre, z = table normal (up), '
                        'x = brick long axis, mm',
                   'camera': 'O3R head frame (live: Z = viewing direction; axes found from the data, see camera.optics)',
                   'relative_moves': 'goals are relative to the CURRENT link_6 (flange) frame at capture time'},
        'brick': info, 'camera': cam, 'flags': flags, 'stages': [], 'refused': [],
        'motion_command_sent': False,
    }
    status = cand['status'] if isinstance(cand, dict) else cand.status
    if status != 'ok':
        flags.append(f'selected detection is {status}')
    if calib is None or tcp is None:
        out['refused'].append('tool moves need the camera mounting (calib_wrist.json) and the TCP (tcp.json); '
                              'the camera pose above is still valid')
        out['view3d'] = {'T_W_cam': [tf.rounded(r, 3) for r in tf.inv_T(T_cw)], 'optics': _opt_json(optics)}
        return out
    for key, src in (('calibration', calib), ('tcp', tcp)):
        if src['info'].get('estimate') or src['info'].get('example'):
            flags.append(f'the {key} is an {"ESTIMATE" if src["info"].get("estimate") else "EXAMPLE"}, not measured')
    T_fc, T_ft = calib['T_flange_cam'], tcp['T_flange_tcp']
    T_wc = tf.inv_T(T_cw)
    T_wf = T_wc @ tf.inv_T(T_fc)                    # flange in W (from the camera, no robot pose)
    T_wt = T_wf @ T_ft                              # TCP in W
    p_t = T_wt[:3, 3]
    tool_z = T_wt[:3, 2]
    tool_tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(-tool_z[2])))))
    xt = T_wt[:3, 0] - np.array([0, 0, 1.0]) * T_wt[2, 0]
    if np.linalg.norm(xt) < 0.2:
        xt = T_wt[:3, 1] - np.array([0, 0, 1.0]) * T_wt[2, 1]
    yaw_tool = math.degrees(math.atan2(xt[1], xt[0]))    # tool x vs brick x, in the table plane
    turn = -_fold180(yaw_tool)                            # turn about +z (up) that lines them up
    st = settings.get('stages', {})
    lim_rot = float(st.get('max_stage1_rotation_deg', 45))
    lim_xy = float(st.get('max_stage2_xy_mm', 60))
    link = st.get('ee_link', 'link_6')
    if tool_tilt > 10:
        flags.append(f'tool axis is {tool_tilt:.1f} deg from vertical (pointing at the table): '
                     'stage 1 turns about the vertical, not about the tool axis')
    if p_t[2] < 0:
        flags.append(f'the TCP is {-p_t[2]:.0f} mm BELOW the brick top: check the TCP / calibration')

    R1 = _rot_axis([0, 0, 1.0], turn)
    T1 = tf.to_T(R1 @ T_wt[:3, :3], p_t)                       # rotate about the vertical through the TCP
    T2 = tf.to_T(T1[:3, :3], np.array([0.0, 0.0, p_t[2]]))     # then over the brick centre, same height
    stages = []
    for name, Tt, what in (('1_rotate', T1, 'turn about the vertical through the TCP to match the brick (TCP stays put)'),
                           ('2_rotate_xy', T2, 'same turn, then move parallel to the table until the TCP is over the brick centre')):
        F_tgt = Tt @ tf.inv_T(T_ft)
        rel_f = tf.inv_T(T_wf) @ F_tgt                 # flange target in the current flange frame
        rel_t = tf.inv_T(T_wt) @ Tt                    # TCP target in the current TCP frame
        d = Tt[:3, 3] - p_t
        lim = []
        if name == '1_rotate' and abs(turn) > lim_rot:
            lim.append(f'turn {turn:.0f} deg is above the stage limit {lim_rot:g} deg')
        if name == '2_rotate_xy' and math.hypot(d[0], d[1]) > lim_xy:
            lim.append(f'move {math.hypot(d[0], d[1]):.0f} mm is above the stage limit {lim_xy:g} mm')
        stages.append({
            'stage': name, 'what': what, 'ok_to_review': not flags and not lim, 'limits': lim,
            'turn_about_vertical_deg': round(turn, 2),
            'tcp_move_in_brick_frame_mm': tf.rounded(d, 1),
            'xy_move_mm': round(float(math.hypot(d[0], d[1])), 1),
            'relative_flange_move': {'translation_mm': tf.rounded(rel_f[:3, 3], 2),
                                     'rpy_deg': tf.rounded(tf.rpy_deg(rel_f[:3, :3]), 2)},
            'relative_tcp_move': {'translation_mm': tf.rounded(rel_t[:3, 3], 2),
                                  'rpy_deg': tf.rounded(tf.rpy_deg(rel_t[:3, :3]), 2)},
            'moveit_relative_flange_goal': _moveit_rel(rel_f, link),
            'T_W_tcp_target': [tf.rounded(r, 3) for r in Tt],
        })
    tz = float(settings.get('stages', {}).get('table_z_in_base_mm', 0.0))
    base = {'assumption': f'robot base and brick stand on the same plane: table = base Z {tz:g} mm, table normal = base +Z',
            'camera': base_partial(T_wc, info, tz), 'flange': base_partial(T_wf, info, tz),
            'tcp': base_partial(T_wt, info, tz),
            'note': 'B is the ZYZ B angle (tilt of the frame z axis from base +Z); A, C and X/Y need the robot pose'}
    if flange_posx is not None:
        F = tf.posx_to_T(flange_posx)
        dz = base['flange']['z_base_mm'] - float(F[2, 3])
        dB = base['flange']['zyz_B_deg'] - math.degrees(math.acos(max(-1.0, min(1.0, float(F[2, 2])))))
        base['check_vs_entered_pose'] = {'flange_z_diff_mm': round(dz, 1), 'flange_B_diff_deg': round(dB, 2)}
        if abs(dz) > 20 or abs(dB) > 3:
            flags.append(f'depth-based flange height / tilt disagree with the entered robot pose by {dz:.0f} mm / '
                         f'{dB:.1f} deg: check the calibration, the TCP or the table height')
    out['base_partial'] = base
    out.update({
        'tool': {'tcp_in_brick_frame_mm': tf.rounded(p_t, 1), 'tcp_height_above_brick_top_mm': round(float(p_t[2]), 1),
                 'tool_axis_from_vertical_deg': round(tool_tilt, 2), 'tool_x_yaw_vs_brick_deg': round(yaw_tool, 2),
                 'calibration': calib['info'].get('file'), 'tcp': tcp['info'].get('file')},
        'stages': stages,
        'view3d': {'T_W_cam': [tf.rounded(r, 3) for r in T_wc], 'T_W_tcp': [tf.rounded(r, 3) for r in T_wt],
                   'optics': _opt_json(optics),
                   'T_W_flange': [tf.rounded(r, 3) for r in T_wf]},
    })
    return out


def cloud_in_W(xyz_m, valid, T_cw, unit='m', n=3500):
    """Subsampled point cloud in the brick frame (mm, rounded) for the 3D view."""
    s = {'m': 1000.0, 'mm': 1.0}[unit]
    P = np.asarray(xyz_m, float)[valid] * s
    if len(P) > n:
        P = P[np.random.default_rng(0).choice(len(P), n, replace=False)]
    T_wc = tf.inv_T(T_cw)
    Q = P @ T_wc[:3, :3].T + T_wc[:3, 3]
    return np.round(Q).astype(int).tolist()
