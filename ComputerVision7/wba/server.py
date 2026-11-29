"""Local web app: http://localhost:8090 (Python standard library HTTP server, no Node.js).

    python3 -m wba.server --mode sim                 # simulated O3R222, no hardware
    python3 -m wba.server --mode replay --replay data/samples
    python3 -m wba.server --mode live --ip 169.254.139.12 --port port1 --rgb-port port3

This app NEVER sends a robot command. It shows a proposed correction only.
"""
import argparse
import json
import math
import os
import threading
import time
import traceback
import urllib.parse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np

from . import __version__, align, camera, campose, config, detect, fusion
from .status_feed import pickup_status
from . import transforms as tf
from . import yolo as yolo_mod

WEB = os.path.join(config.APP_DIR, 'web')


def _iso(t):
    if t is None:
        return None
    return time.strftime('%Y-%m-%dT%H:%M:%S', time.localtime(t)) + f'.{int((t % 1) * 1000):03d}'


def _jsonable(o):
    if isinstance(o, dict):
        return {str(k): _jsonable(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [_jsonable(v) for v in o]
    if isinstance(o, np.ndarray):
        return _jsonable(o.tolist())
    if isinstance(o, (np.floating, float)):
        f = float(o)
        return None if math.isnan(f) or math.isinf(f) else f
    if isinstance(o, (np.integer,)):
        return int(o)
    if isinstance(o, np.bool_):
        return bool(o)
    return o


def frame_png(frame, view='amplitude'):
    valid = frame.valid_mask()
    if view == 'depth':
        rng = np.linalg.norm(np.nan_to_num(frame.xyz), axis=2) * 1000.0
        img = cv2.applyColorMap(detect.depth_u8(rng, valid), cv2.COLORMAP_TURBO)
        img[~valid] = (40, 40, 40)
    else:
        g = detect.amplitude_u8(frame.amplitude, valid)
        img = cv2.cvtColor(g, cv2.COLOR_GRAY2BGR)
        img[~valid] = (60, 0, 60)
    ok, buf = cv2.imencode('.png', img)
    return buf.tobytes()


def _sim_check(frame, co, tcp):
    """Simulator only: apply the RELATIVE stage-2 flange move to the true simulated flange pose and
    compare with the true brick (the computation itself never saw the flange pose)."""
    m = frame.meta
    if not co.get('stages') or not m.get('sim_flange_posx'):
        return None
    F = tf.posx_to_T(m['sim_flange_posx'])
    T_cam_true = F @ tf.posx_to_T(m['sim_T_flange_cam_posx'])
    goal = co['stages'][1]['moveit_relative_flange_goal']['pose']
    rel = tf.to_T(tf.quat_to_R([goal['orientation'][k] for k in 'xyzw']),
                  [goal['position'][k] * 1000.0 for k in 'xyz'])
    tcp_after = F @ rel @ tcp['T_flange_tcp']
    tops = np.asarray(m['sim_truth_top_centres_base_mm'], float)
    k = int(np.argmin(np.linalg.norm(tops[:, :2] - tcp_after[:2, 3], axis=1)))
    yaw_true = m['sim_truth_yaw_deg'][k]
    yaw_tool = math.degrees(math.atan2(tcp_after[1, 0], tcp_after[0, 0]))
    return {'camera_height_true_mm': round(float(T_cam_true[2, 3] - m.get('sim_table_z_mm', 300.0)), 1),
            'tcp_after_stage2_xy_error_mm': round(float(np.linalg.norm(tcp_after[:2, 3] - tops[k, :2])), 2),
            'tool_yaw_error_after_stage2_deg': round(abs(campose._fold180(yaw_tool - yaw_true)), 2),
            'tcp_height_change_mm': round(float(tcp_after[2, 3] - (F @ tcp['T_flange_tcp'])[2, 3]), 2)}


def _pixel_model(frame, unit):
    """Fit pixel = cubic polynomial of the ray direction (tangent of the angles about the optical
    axes found from the data, from the optical centre). No intrinsics needed; any head frame convention."""
    xyz = np.asarray(frame.xyz, float) * 1000.0
    h, w = xyz.shape[:2]
    vv, uu = np.mgrid[0:h, 0:w]
    ok = frame.valid_mask()
    if ok.sum() < 50:
        return None
    R = camera.optical_axes(frame.xyz, ok)
    o = np.zeros(3)
    if frame.radial is not None:
        m = ok & np.isfinite(frame.radial) & (frame.radial > 1e-3)
        if m.sum() > 50:
            o, _ = camera.optical_centre(xyz[m], np.asarray(frame.radial)[m] * 1000.0)
    Q = (xyz[ok] - o) @ R                 # right, down, forward
    ok2 = Q[:, 2] > 1.0
    a, b = Q[ok2, 0] / Q[ok2, 2], Q[ok2, 1] / Q[ok2, 2]
    U, V = uu[ok][ok2], vv[ok][ok2]
    sel = np.linspace(0, len(a) - 1, min(len(a), 4000)).astype(int)
    A = _poly_terms(a[sel], b[sel])
    cu, *_ = np.linalg.lstsq(A, U[sel].astype(float), rcond=None)
    cv, *_ = np.linalg.lstsq(A, V[sel].astype(float), rcond=None)
    return cu, cv, (float(a.min()), float(a.max()), float(b.min()), float(b.max())), R, o


def _poly_terms(a, b):
    a, b = np.asarray(a, float), np.asarray(b, float)
    return np.stack([np.ones_like(a), a, b, a * a, a * b, b * b, a ** 3, a * a * b, a * b * b, b ** 3], -1)


def project_overlay(frame, pts_cam_mm, unit):
    """Camera-frame points (mm) -> image pixels, for the stage picture. Points far outside the
    field of view are clamped to the fit range (drawn at the edge) and marked."""
    model = _pixel_model(frame, unit)
    if model is None:
        return None
    cu, cv, (a0, a1, b0, b1), R, o = model
    out = {}
    for k, pts in pts_cam_mm.items():
        Q = (np.asarray(pts, float) - o) @ R
        X = np.maximum(Q[:, 2], 1e-3)
        a, b = Q[:, 0] / X, Q[:, 1] / X
        inside = bool(((a >= a0) & (a <= a1) & (b >= b0) & (b <= b1) & (Q[:, 2] > 0)).all())
        A = _poly_terms(np.clip(a, a0, a1), np.clip(b, b0, b1))
        out[k] = {'px': [[round(float(u), 2), round(float(v), 2)] for u, v in zip(A @ cu, A @ cv)], 'in_view': inside}
    return out


class App:
    """All state of the running app (one operator, one browser)."""

    def __init__(self, settings, mode='sim', replay=None, ip=None, port=None, rgb_port=None):
        self.s = settings
        self.lock = threading.RLock()
        self.source = None
        self.rgb_source = None
        self.captures = {}
        self.order = []
        self.pickup_capture_id = None
        self.calib = self.tcp = None
        self.calib_error = self.tcp_error = ''
        self.reload_config()
        if mode == 'live' and rgb_port is None:
            rgb_port = settings['camera'].get('rgb_port') or None      # 2D stream for fusion by default
        self.set_source(mode, replay=replay, ip=ip, port=port, rgb_port=rgb_port if mode == 'live' else None)

    # ---------------------------------------------------------------- config / source
    def reload_config(self):
        self.pickup_capture_id = None
        try:
            self.calib, self.calib_error = config.load_calibration(config.app_path(self.s['calibration_file'])), ''
        except (config.ConfigError, ValueError, OSError, json.JSONDecodeError) as e:
            self.calib, self.calib_error = None, str(e)
        try:
            self.tcp, self.tcp_error = config.load_tcp(config.app_path(self.s['tcp_file'])), ''
        except (config.ConfigError, ValueError, OSError, json.JSONDecodeError) as e:
            self.tcp, self.tcp_error = None, str(e)
        y = self.s['yolo']
        if y.get('enabled'):
            self.yolo = yolo_mod.YoloDetector(config.app_path(y['model']), y['conf'], y['imgsz'])
        else:
            self.yolo = None

    def yolo_status(self):
        if self.yolo is None:
            return {'available': False, 'enabled': False, 'error': 'YOLO cross-check is turned off in settings.json'}
        return {'enabled': True, **self.yolo.status()}

    def set_source(self, mode, replay=None, ip=None, port=None, scene=None, rgb_port=None):
        with self.lock:
            self.pickup_capture_id = None
            if self.source is not None:
                self.source.close()
            if self.rgb_source is not None:
                self.rgb_source.close(); self.rgb_source = None
            cam = self.s['camera']
            b = self.s['brick']
            if mode == 'live':
                if rgb_port and rgb_port == (port or cam['port']): raise ValueError('Choose different 2D and 3D ports')
                self.source = camera.O3RSource(ip or cam['ip'], port or cam['port'], cam['model'], cam['timeout_ms'],
                                               {'frame_name': cam['frame_name'], 'frame_axes': cam['frame_axes']},
                                               cam.get('undo_extrinsic', True))
                if rgb_port:
                    self.rgb_source = camera.O3R2DSource(ip or cam['ip'], rgb_port)
            elif mode == 'replay':
                self.source = camera.ReplaySource(config.app_path(replay or 'data/samples'))
            elif mode == 'sim':
                self.source = camera.SimSource(scene, (b['length_mm'], b['width_mm'], b['height_mm']),
                                               'O3R222' if 'O3R222' in cam['model'] else cam['model'])
            else:
                raise ValueError(f'unknown mode {mode!r} (live, replay, sim)')
            return self.source.status()

    def status(self):
        with self.lock:
            return _jsonable({
                'app': 'wrist-brick-alignment', 'version': __version__,
                'source': self.source.status(), 'rgb_source': self.rgb_source.status() if self.rgb_source else None,
                'calibration': self.calib['info'] if self.calib else None, 'calibration_error': self.calib_error,
                'tcp': self.tcp['info'] if self.tcp else None, 'tcp_error': self.tcp_error,
                'brick': self.s['brick'], 'camera': self.s['camera'], 'yolo': self.yolo_status(),
                'captures': [self.capture_summary(self.captures[i]) for i in self.order[-10:]],
                'motion_commands': 'never sent by this app',
            })

    # ---------------------------------------------------------------- captures
    def capture(self):
        with self.lock:
            f = self.source.latest()
            if f is None:
                raise LookupError('no frame from the source yet: ' + (self.source.status().get('error') or 'waiting'))
            cap = camera.new_capture(f)
            cap.rgb_snapshot = self.rgb_source.snapshot() if self.rgb_source else None
            if cap.rgb_snapshot:
                cap.frame.meta['rgb_host_received_at'] = cap.rgb_snapshot['timestamp']
                cap.frame.meta['rgb_port'] = self.rgb_source.port
                cap.frame.meta['rgb_sync'] = 'independent host receipt timestamps; not hardware synchronized or registered'
            if cap.rgb_snapshot is None and f.meta.get('rgb_snapshot'):
                cap.rgb_snapshot = f.meta['rgb_snapshot']          # saved with a replayed frame
            if f.source == 'simulated':
                # the simulator knows the robot pose; prefilled and labelled as simulated
                cap.flange_posx = list(f.meta['sim_flange_posx'])
                if cap.rgb_snapshot is None and self.s.get('fusion', {}).get('enabled', True):
                    sc = f.meta.get('sim_scene') or {}
                    src = camera.SimSource(sc, self.source.brick_size if hasattr(self.source, 'brick_size') else (200., 100., 80.))
                    T_bc, poses = src.truth()
                    img, cal = fusion.sim_render_2d(T_bc, poses, src.scene['table_z'], src.brick_size)
                    ok, enc = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 95])
                    cap.rgb_snapshot = {'jpeg': enc.tobytes(), 'calib': cal, 'timestamp': f.timestamp,
                                        'port': 'simulated 2D', 'source': 'simulated 2D camera'}
                cap.pose_source = 'simulated robot pose'
                cap.pose_entered_at = cap.captured_at
            elif f.meta.get('recorded_flange_posx'):
                cap.flange_posx = list(f.meta['recorded_flange_posx'])
                cap.pose_source = 'pose recorded with the frame file'
                cap.pose_entered_at = cap.captured_at
            self.captures[cap.id] = cap
            self.order.append(cap.id)
            self.pickup_capture_id = cap.id
            while len(self.order) > 30:
                self.captures.pop(self.order.pop(0), None)
            return cap

    def pickup_status(self):
        with self.lock:
            capture = self.captures.get(self.pickup_capture_id)
            return pickup_status(capture, self.s['stages']['frame_id'])

    def get(self, cid):
        cap = self.captures.get(cid)
        if cap is None:
            raise KeyError(f'no capture {cid}')
        return cap

    def capture_summary(self, cap):
        f = cap.frame
        meta = {k: v for k, v in f.meta.items() if k not in ('sim_scene', 'rgb_snapshot', 'T_user_head_m')}
        return {'id': cap.id, 'source': f.source, 'label': f.label, 'captured_at': _iso(cap.captured_at),
                'frame_timestamp': _iso(f.timestamp), 'rgb_frame_timestamp': _iso(cap.rgb_snapshot['timestamp']) if getattr(cap,'rgb_snapshot',None) else None, 'rgb_skew_s': abs(cap.rgb_snapshot['timestamp']-f.timestamp) if getattr(cap,'rgb_snapshot',None) and cap.rgb_snapshot.get('timestamp') is not None else None, 'frame_count': f.frame_count,
                'size': list(f.shape), 'valid_share': round(float(f.valid_mask().mean()), 3), 'meta': meta,
                'flange_posx': cap.flange_posx, 'pose_source': cap.pose_source,
                'detected': cap.detections is not None, 'selected': cap.selected,
                'has_result': cap.result is not None}

    def detect(self, cid):
        cap = self.get(cid)
        f = cap.frame
        r = detect.detect(f.xyz, f.amplitude, f.confidence, self.s['brick'], self.s['detection'])
        ys = self.yolo_status()
        if self.yolo is not None and self.yolo.available:
            try:
                boxes = self.yolo.predict(yolo_mod.yolo_image(f.amplitude, f.xyz, f.valid_mask()))
                r.yolo = {**ys, **yolo_mod.cross_check(r, boxes, self.s['yolo'])}
            except Exception as e:  # noqa: BLE001  (YOLO must never break the depth detection)
                r.yolo = {**ys, 'available': False, 'error': f'YOLO failed on this frame: {e}'}
        else:
            r.yolo = ys
        cap.detections = r
        cap.selected = 0 if r.candidates and r.candidates[0].status != detect.HARD else None
        cap.result = None
        return self.detection_json(cap)

    def detection_json(self, cap):
        return _jsonable({'capture': self.capture_summary(cap), 'detection': cap.detections.to_json(),
                          'selected': cap.selected})

    def set_pose(self, cid, posx, source='manual test input'):
        cap = self.get(cid)
        if posx in (None, '', []):
            cap.flange_posx, cap.pose_source, cap.pose_entered_at = None, '', None
        else:
            p = [float(v) for v in posx]
            if len(p) != 6 or not all(math.isfinite(v) for v in p):
                raise ValueError('flange pose must be 6 numbers: x, y, z (mm), A, B, C (deg)')
            cap.flange_posx, cap.pose_source, cap.pose_entered_at = p, source, time.time()
        cap.result = None
        return self.capture_summary(cap)

    def select(self, cid, index):
        cap = self.get(cid)
        if cap.detections is None:
            raise LookupError('detect bricks first')
        if index is not None and not 0 <= int(index) < len(cap.detections.candidates):
            raise ValueError(f'no candidate {index}')
        cap.selected = None if index is None else int(index)
        cap.result = None
        return {'selected': cap.selected}

    def correct(self, cid):
        cap = self.get(cid)
        if cap.detections is None:
            raise LookupError('detect bricks first')
        if cap.selected is None:
            raise LookupError('select a brick first')
        cand = cap.detections.candidates[cap.selected]
        f = cap.frame
        meta = {'frame_name': self.s['camera']['frame_name'], 'frame_axes': self.s['camera']['frame_axes'],
                'pose_source': cap.pose_source,
                'pose_delay_s': None if cap.pose_entered_at is None else max(0.0, cap.pose_entered_at - cap.captured_at)}
        cap.optics = self.optics(f)
        meta['view_axis_cam'] = cap.optics['R'][:, 2].tolist()
        calib, tcp = self.calib, self.tcp
        if f.source == 'simulated':
            # simulated frames: always the simulator's own camera mounting and straight 150 mm tool
            # (the simulated scene is rendered with them; the real bracket files would not match it)
            if True:
                calib = {'T_flange_cam': tf.posx_to_T(f.meta['sim_T_flange_cam_posx']),
                         'info': {'file': '(simulator)', 'mount': 'eye_in_hand', 'method': 'simulator mounting',
                                  'residual_mm': 0.0, 'example': True, 'posx': f.meta['sim_T_flange_cam_posx'],
                                  'note': 'simulated frames only'}}
            if True:
                tcp = {'T_flange_tcp': tf.to_T(None, [0, 0, 150.0]),
                       'info': {'file': '(simulator)', 'example': True, 'posx': [0, 0, 150.0, 0, 0, 0],
                                'note': 'simulated frames only'}}
        cap.fusion = self.fuse(cap, cand)
        if cap.fusion and cap.fusion.get('use_refined') and self.s.get('fusion', {}).get('use_refined', True):
            cj = cand.to_json()
            cj['cam_T_brick'] = cap.fusion['cam_T_brick_refined']
            cand = cj                                    # 2D-refined yaw / centre, 3D plane
        try:
            corr = align.correction(cand, calib, tcp, cap.flange_posx, self.s, meta)
            refused = None
        except align.Refused as e:
            corr, refused = None, e.reasons
        if corr is not None:
            corr['overlay_px'] = project_overlay(f, corr.pop('overlay_cam_mm'), self.s['camera']['xyz_unit'])
        cap.result = self.full_result(cap, corr, refused)
        cap.result['camera_only'] = _jsonable(self.camera_only(cap, cand, calib, tcp))
        cap.result['fusion'] = _jsonable(cap.fusion)
        os.makedirs(config.app_path(self.s['results_dir']), exist_ok=True)
        with open(os.path.join(config.app_path(self.s['results_dir']), f'{time.strftime("%Y%m%d-%H%M%S")}_{cap.id}.json'), 'w') as fh:
            json.dump(cap.result, fh, indent=2)
        return cap.result

    def optics(self, f):
        """Optical axes and optical centre of the 3D camera, from the frame itself."""
        ok = f.valid_mask()
        R = camera.optical_axes(f.xyz, ok)
        o = np.zeros(3)
        if f.radial is not None:
            m = ok & np.isfinite(f.radial) & (np.asarray(f.radial) > 1e-3)
            if m.sum() > 50:
                o, res = camera.optical_centre(np.asarray(f.xyz)[m] * 1000.0, np.asarray(f.radial)[m] * 1000.0)
                if np.percentile(np.abs(res), 90) > 5.0 or np.linalg.norm(o) > 60.0:
                    o = np.zeros(3)                 # depth image does not fit: keep the XYZ origin
        return {'R': R, 'o': o}

    def fuse(self, cap, cand):
        """2D + 3D: register the 3D brick in the 2D image and refine it from the 2D edges."""
        rgb = getattr(cap, 'rgb_snapshot', None)
        if not self.s.get('fusion', {}).get('enabled', True):
            return {'status': 'off', 'text': 'fusion disabled in settings'}
        if not rgb:
            return {'status': 'no_2d', 'text': 'no 2D image with this capture (set the 2D port to use 2D + 3D)'}
        img = cv2.imdecode(np.frombuffer(rgb['jpeg'], np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            return {'status': 'error', 'text': '2D image could not be decoded'}
        # the 2D port's own head->user transform (its extrinsicOpticToUser refers to it); usually identity
        T_uh = np.asarray(rgb.get('T_user_head_m') or np.eye(4), float)
        try:
            out = fusion.refine(img, np.asarray(cand.cam_T_brick, float), self.s['brick'], rgb.get('calib'), T_uh,
                                self.s.get('fusion', {}))
        except Exception as e:  # noqa: BLE001
            traceback.print_exc()
            return {'status': 'error', 'text': f'2D + 3D registration failed: {e}'}
        if 'error' in out:
            return {'status': 'no_calib', 'text': out['error'] + ' - showing 3D only'}
        out['status'] = 'refined' if out['use_refined'] else ('poor_fit' if not out['good_fit'] else 'not_converged')
        out['source_2d'] = rgb.get('source') or rgb.get('port')
        out['text'] = (f"2D edges fit the brick to {out['edge_fit_refined_px']} px; 2D moved the 3D estimate by "
                       f"{out['shift_mm'] + 0.0:.1f} mm and {out['delta_yaw_deg'] + 0.0:.1f} deg")
        if not out['agrees_with_3d']:
            out['warning'] = 'the 2D and 3D estimates differ by more than the agreement limit: check the frames'
        if not out['good_fit']:
            out['warning'] = 'the 2D image edges do not line up with the brick: 2D/3D registration or image quality is off; using 3D only'
        return out

    def camera_only(self, cap, cand, calib, tcp):
        """Correction from the depth frame alone (no flange pose), plus the 3D check view."""
        f = cap.frame
        try:
            s = self.s
            if f.source == 'simulated':          # the simulated table is not at base Z 0
                s = {**s, 'stages': {**s['stages'], 'table_z_in_base_mm': float(f.meta.get('sim_table_z_mm', 300.0))}}
            co = campose.correction(cand, cap.detections.table, self.s['brick'], calib, tcp, s, cap.flange_posx,
                                    getattr(cap, 'optics', None) or self.optics(f))
            T_cw = tf.inv_T(np.asarray(co['view3d']['T_W_cam'], float))
            co['view3d']['points_mm'] = campose.cloud_in_W(f.xyz, f.valid_mask(), T_cw, self.s['camera']['xyz_unit'])
            co['view3d']['brick_mm'] = [self.s['brick'][k] for k in ('length_mm', 'width_mm', 'height_mm')]
            co['view3d']['fov_deg'] = camera.O3R_MODELS.get(self.s['camera']['model'], {}).get('fov_deg', (60.0, 45.0))
            dc = camera.depth_check(f)
            co['depth_check'] = dc
            if dc.get('agree') is False:
                co['flags'].append(f'XYZ and the camera depth image disagree by {dc["xyz_minus_depth_median_mm"]:.0f} mm '
                                   '(median): the point cloud is not in the camera frame - check extrinsicHeadToUser')
            if dc.get('radial_available') is False and f.source == 'live':
                co['flags'].append('no depth (radial distance) image from the camera: XYZ could not be cross-checked')
            if f.source == 'simulated':
                co['sim_check'] = _sim_check(f, co, tcp)
            return co
        except Exception as e:                      # never break the main result
            traceback.print_exc()
            return {'error': f'camera-only correction failed: {e}', 'stages': [], 'flags': [], 'refused': [str(e)]}

    def full_result(self, cap, corr, refused):
        f = cap.frame
        sel = cap.detections.candidates[cap.selected]
        res = {
            'app': 'wrist-brick-alignment', 'version': __version__,
            'result_type': f'{f.label} result',
            'source': f.source, 'source_label': f.label,
            'motion_command_sent': False,
            'capture': self.capture_summary(cap),
            'camera_frame': {'name': self.s['camera']['frame_name'], 'axes': self.s['camera']['frame_axes'],
                             'xyz_unit_from_camera': self.s['camera']['xyz_unit'],
                             'extrinsicHeadToUser': f.meta.get('extrinsicHeadToUser')},
            'units': {'length': 'mm', 'angle': 'deg', 'pose': 'posx [x, y, z, A, B, C], ZYZ Euler'},
            'brick_config': self.s['brick'],
            'selected_index': cap.selected,
            'selected_candidate': sel.to_json(),
            'detection': cap.detections.to_json(),
            'refused': refused,
            'correction': corr,
        }
        if f.source == 'simulated':
            res['sim_truth'] = {'top_centres_base_mm': f.meta.get('sim_truth_top_centres_base_mm'),
                                'yaw_deg': f.meta.get('sim_truth_yaw_deg')}
        return _jsonable(res)

    LOG_FIELDS = ['saved_at', 'npz', 'image_2d', 'source', 'port_3d', 'port_2d', 'tape_height_mm', 'note',
                  'camera_height_above_table_mm', 'height_minus_tape_mm', 'table_distance_mm', 'table_rms_mm',
                  'table_share', 'centre_distance_depth_mm', 'centre_distance_xyz_mm', 'xyz_minus_depth_median_mm',
                  'xyz_depth_agree', 'xyz_frame', 'extrinsicHeadToUser', 'valid_share', 'n_candidates',
                  'selected', 'status', 'length_mm', 'width_mm', 'brick_height_mm', 'brick_tilt_deg',
                  'view_axis_from_down_deg', 'tool_axis_from_vertical_deg', 'stage1_turn_deg', 'stage2_xy_mm',
                  'fusion_status', 'fusion_edge_fit_3d_px', 'fusion_edge_fit_refined_px', 'fusion_shift_mm',
                  'fusion_yaw_deg', 'flange_posx', 'pose_source', 'flags']

    def log_row(self, cap, saved, tape_mm=None, note=''):
        """One row per saved frame: what the camera saw and what the app made of it."""
        f = cap.frame
        if cap.detections is None:
            try:
                self.detect(cap.id)
            except Exception:  # noqa: BLE001
                pass
        dc = camera.depth_check(f)
        det = cap.detections
        tb = (det.table if det else {}) or {}
        cand = det.candidates[cap.selected] if det and cap.selected is not None else None
        res = cap.result or {}
        co = res.get('camera_only') or {}
        fu = res.get('fusion') or {}
        st = co.get('stages') or []
        cam_h = (co.get('camera') or {}).get('height_above_table_mm')
        if cam_h is None and tb.get('distance_mm') is not None:
            cam_h = tb['distance_mm']                      # no brick selected: camera-to-table distance
        rgb = getattr(cap, 'rgb_snapshot', None) or {}
        row = {
            'saved_at': time.strftime('%Y-%m-%d %H:%M:%S'), 'npz': os.path.basename(saved['saved']),
            'image_2d': os.path.basename(saved['saved_2d']) if saved.get('saved_2d') else '',
            'source': f.source, 'port_3d': f.meta.get('port', ''), 'port_2d': rgb.get('port', '') or '',
            'tape_height_mm': tape_mm, 'note': note or '',
            'camera_height_above_table_mm': cam_h,
            'height_minus_tape_mm': round(cam_h - tape_mm, 1) if (cam_h is not None and tape_mm is not None) else None,
            'table_distance_mm': tb.get('distance_mm'), 'table_rms_mm': tb.get('rms_mm'), 'table_share': tb.get('share'),
            'centre_distance_depth_mm': dc.get('centre_distance_from_depth_mm'),
            'centre_distance_xyz_mm': dc.get('centre_distance_from_xyz_mm'),
            'xyz_minus_depth_median_mm': dc.get('xyz_minus_depth_median_mm'), 'xyz_depth_agree': dc.get('agree'),
            'xyz_frame': dc.get('xyz_frame', ''), 'extrinsicHeadToUser': json.dumps(f.meta.get('extrinsicHeadToUser')),
            'valid_share': round(float(f.valid_mask().mean()), 3),
            'n_candidates': len(det.candidates) if det else None, 'selected': cap.selected,
            'status': cand.status if cand else '', 'length_mm': round(cand.length_mm, 1) if cand else None,
            'width_mm': round(cand.width_mm, 1) if cand else None,
            'brick_height_mm': (None if not cand or math.isnan(cand.height_above_table_mm) else round(cand.height_above_table_mm, 1)),
            'brick_tilt_deg': round(cand.tilt_deg, 2) if cand else None,
            'view_axis_from_down_deg': (co.get('camera') or {}).get('view_axis_from_straight_down_deg'),
            'tool_axis_from_vertical_deg': (co.get('tool') or {}).get('tool_axis_from_vertical_deg'),
            'stage1_turn_deg': st[0]['turn_about_vertical_deg'] if st else None,
            'stage2_xy_mm': st[1]['xy_move_mm'] if len(st) > 1 else None,
            'fusion_status': fu.get('status', ''), 'fusion_edge_fit_3d_px': fu.get('edge_fit_3d_px'),
            'fusion_edge_fit_refined_px': fu.get('edge_fit_refined_px'), 'fusion_shift_mm': fu.get('shift_mm'),
            'fusion_yaw_deg': fu.get('delta_yaw_deg'), 'flange_posx': json.dumps(cap.flange_posx),
            'pose_source': cap.pose_source or '', 'flags': ' | '.join(co.get('flags') or []),
        }
        d = config.app_path(self.s['captures_dir'])
        csv_path, jl_path = os.path.join(d, 'captures.csv'), os.path.join(d, 'captures.jsonl')
        import csv
        new = not os.path.exists(csv_path)
        with open(csv_path, 'a', newline='') as fh:
            w = csv.DictWriter(fh, fieldnames=self.LOG_FIELDS)
            if new:
                w.writeheader()
            w.writerow({k: ('' if row.get(k) is None else row.get(k)) for k in self.LOG_FIELDS})
        with open(jl_path, 'a') as fh:
            fh.write(json.dumps(_jsonable(row)) + '\n')
        return row

    def capture_log(self):
        p = os.path.join(config.app_path(self.s['captures_dir']), 'captures.jsonl')
        if not os.path.exists(p):
            return []
        with open(p) as fh:
            return [json.loads(l) for l in fh if l.strip()]

    def save(self, cid, tape_mm=None, note=''):
        cap = self.get(cid)
        d = config.app_path(self.s['captures_dir'])
        os.makedirs(d, exist_ok=True)
        path = os.path.join(d, f'{time.strftime("%Y%m%d-%H%M%S")}_{cap.id}_{cap.frame.source}.npz')
        cap.frame.save_npz(path, cap.flange_posx, getattr(cap, 'rgb_snapshot', None))
        rgb = getattr(cap, 'rgb_snapshot', None)
        rgb_path = None
        if rgb:
            rgb_path = os.path.splitext(path)[0] + '_2d.jpg'
            with open(rgb_path, 'wb') as fh: fh.write(rgb['jpeg'])
        out = {'saved': path, 'saved_2d': rgb_path}
        try:
            out['log'] = self.log_row(cap, out, None if tape_mm in (None, '') else float(tape_mm), note)
        except Exception as e:  # noqa: BLE001 - never lose the saved frame because of the log
            traceback.print_exc()
            out['log_error'] = str(e)
        return out


# ------------------------------------------------------------------------------------ HTTP
class Handler(BaseHTTPRequestHandler):
    app: App = None
    server_version = 'wba/' + __version__

    def log_message(self, fmt, *args):
        if not self.path.startswith(('/api/live', '/api/status', '/api/pickup-status')):
            super().log_message(fmt, *args)

    def _send(self, code, body, ctype='application/json'):
        if not isinstance(body, (bytes, bytearray)):
            body = json.dumps(_jsonable(body), indent=1).encode()
        self.send_response(code)
        self.send_header('Content-Type', ctype)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(body)

    def _body(self):
        n = int(self.headers.get('Content-Length') or 0)
        if not n:
            return {}
        return json.loads(self.rfile.read(n) or b'{}')

    def _update(self, action, *args):
        with self.app.lock:
            result = action(*args)
        return self._send(200, result)

    def do_GET(self):
        self._route('GET')

    def do_POST(self):
        self._route('POST')

    def _route(self, method):
        u = urllib.parse.urlparse(self.path)
        q = dict(urllib.parse.parse_qsl(u.query))
        parts = [p for p in u.path.split('/') if p]
        a = self.app
        try:
            if method == 'GET' and u.path in ('/', '/index.html'):
                with open(os.path.join(WEB, 'index.html'), 'rb') as fh:
                    return self._send(200, fh.read(), 'text/html; charset=utf-8')
            if method == 'GET' and u.path == '/favicon.ico':
                return self._send(204, b'', 'image/x-icon')
            if parts[:1] != ['api']:
                return self._send(404, {'error': 'not found'})
            p = parts[1:]
            if method == 'GET' and p == ['status']:
                return self._send(200, a.status())
            if method == 'GET' and p == ['pickup-status']:
                return self._send(200, a.pickup_status())
            if method == 'GET' and p == ['live.png']:
                f = a.source.latest()
                if f is None:
                    return self._send(503, {'error': a.source.status().get('error') or 'no frame yet'})
                return self._send(200, frame_png(f, q.get('view', 'amplitude')), 'image/png')
            if method == 'GET' and len(p) == 3 and p[0] == 'capture' and p[2] == 'image2d.jpg':
                snap = getattr(a.get(p[1]), 'rgb_snapshot', None)
                return self._send(200, snap['jpeg'], 'image/jpeg') if snap else self._send(404, {'error': 'no 2D image'})
            if method == 'GET' and p == ['captures', 'log.json']:
                return self._send(200, {'rows': a.capture_log()})
            if method == 'GET' and p == ['captures', 'log.csv']:
                cp = os.path.join(config.app_path(a.s['captures_dir']), 'captures.csv')
                if not os.path.exists(cp):
                    return self._send(404, {'error': 'no frames saved yet'})
                with open(cp, 'rb') as fh:
                    return self._send(200, fh.read(), 'text/csv')
            if method == 'GET' and p == ['live-2d.jpg']:
                snap = a.rgb_source.snapshot() if a.rgb_source else None
                return self._send(200, snap['jpeg'], 'image/jpeg') if snap else self._send(503, {'error': 'No 2D frame'})
            if method == 'POST' and p == ['source']:
                b = self._body()
                return self._send(200, a.set_source(b.get('mode', 'sim'), b.get('path'), b.get('ip'), b.get('port'),
                                                    b.get('scene'), b.get('rgb_port')))
            if method == 'POST' and p == ['replay', 'step']:
                if not isinstance(a.source, camera.ReplaySource):
                    raise LookupError('not in replay mode')
                a.source.step(int(self._body().get('k', 1)))
                return self._send(200, a.source.status())
            if method == 'POST' and p == ['sim', 'scene']:
                if not isinstance(a.source, camera.SimSource):
                    raise LookupError('not in simulated mode')
                a.source.set_scene(**self._body())
                return self._send(200, a.source.status())
            if method == 'POST' and p == ['reload-config']:
                with a.lock:
                    a.reload_config()
                return self._send(200, a.status())
            if method == 'POST' and p == ['capture']:
                return self._send(200, a.capture_summary(a.capture()))
            if len(p) >= 2 and p[0] == 'capture':
                cid, act = p[1], (p[2] if len(p) > 2 else '')
                if method == 'GET' and act == 'image.png':
                    return self._send(200, frame_png(a.get(cid).frame, q.get('view', 'amplitude')), 'image/png')
                if method == 'GET' and act == '':
                    return self._send(200, a.capture_summary(a.get(cid)))
                if method == 'POST' and act == 'detect':
                    return self._update(a.detect, cid)
                if method == 'POST' and act == 'pose':
                    b = self._body()
                    if b.get('tf_echo'):
                        return self._update(a.set_pose, cid, tf.parse_tf_echo(b['tf_echo']), 'tf2_echo (ROS) pasted')
                    return self._update(a.set_pose, cid, b.get('flange_posx'), b.get('pose_source') or 'manual test input')
                if method == 'POST' and act == 'select':
                    return self._update(a.select, cid, self._body().get('index'))
                if method == 'POST' and act == 'correct':
                    return self._update(a.correct, cid)
                if method == 'POST' and act == 'save':
                    b = self._body()
                    return self._send(200, a.save(cid, b.get('tape_height_mm'), b.get('note', '')))
                if method == 'GET' and act == 'result.json':
                    cap = a.get(cid)
                    if cap.result is None:
                        raise LookupError('no result yet: Calculate correction first')
                    body = json.dumps(cap.result, indent=2).encode()
                    self.send_response(200)
                    self.send_header('Content-Type', 'application/json')
                    self.send_header('Content-Disposition', f'attachment; filename="brick_alignment_{cid}.json"')
                    self.send_header('Content-Length', str(len(body)))
                    self.end_headers()
                    return self.wfile.write(body)
            return self._send(404, {'error': f'unknown endpoint {method} {u.path}'})
        except (KeyError, LookupError) as e:
            return self._send(409, {'error': str(e).strip("'")})
        except (ValueError, TypeError, json.JSONDecodeError) as e:
            return self._send(400, {'error': str(e)})
        except Exception as e:  # noqa: BLE001
            traceback.print_exc()
            return self._send(500, {'error': f'{type(e).__name__}: {e}'})


def make_server(app, bind='127.0.0.1', port=8090):
    h = type('H', (Handler,), {'app': app})
    return ThreadingHTTPServer((bind, port), h)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--mode', choices=['live', 'replay', 'sim'], default='sim')
    ap.add_argument('--replay', help='.npz file or folder (replay mode)', default='data/samples')
    ap.add_argument('--ip', help='VPU IP (default from settings / $IFM3D_IP)')
    ap.add_argument('--port', help='VPU port of the O3R222 head, e.g. port1 (the 3D stream)')
    ap.add_argument('--rgb-port', help='VPU port of the same head\'s 2D stream for 2D + 3D fusion, e.g. port3 '
                                       '(default from settings; "none" = 3D only)')
    ap.add_argument('--settings', help='settings.json path')
    ap.add_argument('--bind', help='address to listen on (default 127.0.0.1: this computer only)')
    ap.add_argument('--http-port', type=int)
    a = ap.parse_args(argv)
    s = config.load_settings(a.settings)
    rgb = None if not a.rgb_port else ('' if a.rgb_port.lower() == 'none' else a.rgb_port)
    app = App(s, a.mode, a.replay, a.ip or None, a.port or None, rgb)
    bind = a.bind or s['server']['bind']
    port = a.http_port or s['server']['port']
    srv = make_server(app, bind, port)
    print(f'wrist-brick-alignment {__version__}: open http://localhost:{port}   (mode: {a.mode}; Ctrl+C to quit)')
    print('This app never sends robot commands.')
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        app.source.close()
        if app.rgb_source: app.rgb_source.close()


if __name__ == '__main__':
    main()
