"""Settings, wrist-camera calibration and suction-tool TCP: loading and validation.

Files (JSON, so no extra dependency):
  config/settings.json       camera, brick size, detection and correction limits
  config/calib_wrist.json    T_flange_cam: the O3R output frame in the robot flange frame
  config/tcp.json            T_flange_tcp: the suction-tool TCP in the flange frame
A missing or invalid calibration / TCP is reported, never guessed: the correction step refuses.
"""
import copy
import json
import math
import os

import numpy as np

from . import transforms as tf

HERE = os.path.dirname(os.path.abspath(__file__))
APP_DIR = os.path.dirname(HERE)

DEFAULTS = {
    'camera': {
        'model': 'O3R222',
        'ip': '192.168.0.69',          # VPU address ($IFM3D_IP overrides)
        'port': 'port4',               # VPU port of the O3R222 3D stream (its 2D stream is a separate port)
        'rgb_port': 'port2',           # the same head's 2D stream (JPEG + calibration), used for 2D + 3D fusion
        'undo_extrinsic': True,        # convert XYZ back to the head frame (origin = camera) using extrinsicHeadToUser
        'timeout_ms': 3000,
        # The XYZ buffer is in the O3R "user" frame: the head frame moved by the port's
        # extrinsicHeadToUser setting; the app removes it (head frame: Z out of the lens, X image right, Y image down).
        # Metres. The wrist calibration (config/calib_wrist.json) uses this head frame.
        'frame_name': 'O3R head frame (live XYZ with extrinsicHeadToUser removed; origin at the camera)',
        'frame_axes': 'O3R head frame: Z = viewing direction, X = image right (along the housing), Y = image down (verified on the live head; the app also finds the axes from the data)',
        'xyz_unit': 'm',
    },
    'brick': {'length_mm': 200.0, 'width_mm': 100.0, 'height_mm': 80.0},
    'detection': {
        'min_area_px': 150,            # smallest top-face region considered
        'size_tol_mm': 30.0,           # measured top face vs brick length / width
        'min_valid_depth': 0.6,        # share of the outline with valid depth
        'max_plane_rms_mm': 4.0,       # flatness of the top face
        'min_edge_support': 0.35,      # share of the outline backed by image / depth edges
        'max_tilt_deg': 8.0,           # top face vs table (or vs camera axis when no table)
        'min_height_above_table_mm': 30.0,
        'depth_edge_mm': 20.0,         # depth jump between neighbouring pixels that counts as an edge
        'border_px': 2,                # outline this close to the image border = cut off
    },
    'correction': {
        'standoff_mm': 0.0,            # 0 = TCP on the brick top face; >0 = hover point above it
        'max_translation_mm': 60.0,    # a fine alignment bigger than this is flagged
        'max_rotation_deg': 30.0,
        'max_calib_residual_mm': 3.0,
        'pose_max_age_s': 120.0,       # capture-time pose entered this long after the capture is flagged
    },
    'yolo': {                          # optional second detector + cross-check (needs ultralytics + a model)
        'enabled': True,
        'model': 'models/brick_obb.pt',
        'conf': 0.3,
        'imgsz': 256,
        'match_iou': 0.5,              # depth outline vs YOLO outline overlap that counts as agreement
        'partial_iou': 0.2,            # below this: YOLO does not see the brick
        'max_angle_diff_deg': 12.0,
        'yolo_only_min_conf': 0.5,     # YOLO box with no depth candidate is reported above this
        # the bundled model is trained on SIMULATED frames only and misses real bricks: its verdict is
        # shown but does not downgrade a detection until a model trained on real captures is in place
        'affects_status': False,
    },
    'campose': {
        'anchor_on_brick': True,         # if the table reads off vs. the 80 mm brick, trust the brick top
        'table_from_brick_tol_mm': 5.0,
    },
    'fusion': {                        # 2D + 3D: refine the brick from the 2D image edges
        'enabled': True,
        'use_refined': True,           # use the 2D-refined yaw / centre when the 2D edges fit well
        'max_shift_mm': 20.0, 'max_yaw_deg': 6.0,
        'good_mean_px': 2.5, 'good_share': 0.6,
        'min_edge_direction_share': 0.35,  # outline on edges running ALONG the sides (not texture / bubble wrap)
        'agree_mm': 10.0, 'agree_deg': 3.0,
    },
    'stages': {                        # staged moves proposed for MoveIt (never sent by this app)
        'frame_id': 'base_link',       # MoveIt planning frame = the robot base frame of the posx values
        'ee_link': 'link_6',           # the link MoveIt moves (the flange); the TCP pose is given too
        'max_stage1_rotation_deg': 45.0,
        'max_stage2_xy_mm': 60.0,
        'table_z_in_base_mm': 0.0,     # the robot base stands on the brick table: table plane = this base Z
    },
    'server': {'bind': '127.0.0.1', 'port': 8090},
    'calibration_file': 'config/calib_wrist.json',
    'tcp_file': 'config/tcp.json',
    'captures_dir': 'data/captures',
    'results_dir': 'results',
}


def _merge(base, over):
    out = copy.deepcopy(base)
    for k, v in (over or {}).items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = _merge(out[k], v)
        else:
            out[k] = v
    return out


def app_path(p):
    return p if os.path.isabs(p) else os.path.join(APP_DIR, p)


def load_settings(path=None):
    path = path or app_path('config/settings.json')
    over = {}
    if os.path.isfile(path):
        with open(path) as f:
            over = json.load(f)
    s = _merge(DEFAULTS, over)
    if os.environ.get('IFM3D_IP'):
        s['camera']['ip'] = os.environ['IFM3D_IP']
    s['_path'] = path
    return s


class ConfigError(ValueError):
    pass


def _T_from(d, what):
    if 'T' in d:
        T = np.asarray(d['T'], float)
    elif 'posx' in d:
        T = tf.posx_to_T(d['posx'])
    else:
        raise ConfigError(f'{what}: needs "T" (4x4, mm) or "posx" [x, y, z mm, A, B, C deg]')
    if not tf.is_rigid(T):
        raise ConfigError(f'{what}: not a rigid transform (check the rotation and that units are mm)')
    if np.linalg.norm(T[:3, 3]) > 1000:
        raise ConfigError(f'{what}: translation {np.linalg.norm(T[:3, 3]):.0f} mm is implausible (units must be mm)')
    return T


def load_calibration(path):
    """-> dict(T_flange_cam, info). Raises ConfigError with a plain reason."""
    if not path or not os.path.isfile(path):
        raise ConfigError(f'wrist calibration not found: {path}')
    with open(path) as f:
        d = json.load(f)
    mount = d.get('mount', 'eye_in_hand')
    if mount != 'eye_in_hand':
        raise ConfigError(f'{path}: mount is {mount!r}; this app needs a wrist (eye_in_hand) calibration')
    T = _T_from(d, path)
    res = d.get('residual_mm')
    return {
        'T_flange_cam': T,
        'info': {
            'file': path, 'mount': mount, 'method': d.get('method', 'unknown'),
            'residual_mm': None if res is None or (isinstance(res, float) and math.isnan(res)) else float(res),
            'n_samples': d.get('n_samples'), 'created': d.get('created', ''), 'note': d.get('note', ''),
            'camera_frame': d.get('camera_frame', ''), 'example': bool(d.get('example', False)),
            'estimate': bool(d.get('estimate', False)),
            'posx': tf.rounded(d['posx'] if 'posx' in d else tf.T_to_posx(T), 3),
        },
    }


def load_tcp(path):
    if not path or not os.path.isfile(path):
        raise ConfigError(f'suction-tool TCP not found: {path}')
    with open(path) as f:
        d = json.load(f)
    T = _T_from(d, path)
    return {'T_flange_tcp': T,
            'info': {'file': path, 'note': d.get('note', ''), 'example': bool(d.get('example', False)),
                     'estimate': bool(d.get('estimate', False)),
                     'posx': tf.rounded(d['posx'] if 'posx' in d else tf.T_to_posx(T), 3)}}
