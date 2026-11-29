"""Frame sources: live O3R222 (ifm3dpy), replay of saved .npz frames, and a simulated camera.

One stream per source: the live view and Capture both read the SAME newest frame object, so a
captured image, its XYZ points and its confidence always come from one camera frame.

Frame arrays (O3R222: 172 rows x 224 columns):
  xyz         HxWx3 float, metres; live: O3R head frame (extrinsicHeadToUser removed; Z = viewing direction). Simulator: X forward, Y left, Z up. The app finds the optical axes from the data.
  amplitude   HxW float (normalised amplitude, arbitrary units)
  confidence  HxW int; bit 0 set = invalid pixel (ifm convention)
"""
import copy
import glob
import itertools
import json
import math
import os
import threading
import time
from dataclasses import dataclass, field

import numpy as np

from . import transforms as tf

SOURCE_LABELS = {'live': 'LIVE CAMERA', 'replay': 'RECORDED FRAME', 'simulated': 'SIMULATED'}
_ids = itertools.count(1)


@dataclass
class Frame:
    xyz: np.ndarray
    amplitude: np.ndarray
    confidence: np.ndarray
    source: str                       # live | replay | simulated
    timestamp: float = field(default_factory=time.time)
    frame_count: int = 0
    meta: dict = field(default_factory=dict)
    radial: np.ndarray = None         # radial distance image (m) from the camera, if the source gives it

    @property
    def label(self):
        return SOURCE_LABELS.get(self.source, self.source.upper())

    @property
    def shape(self):
        return self.xyz.shape[:2]

    def valid_mask(self):
        P = self.xyz
        ok = np.all(np.isfinite(P), axis=2) & (np.linalg.norm(np.nan_to_num(P), axis=2) > 1e-3)
        if self.confidence is not None:
            ok &= (np.asarray(self.confidence).astype(np.int64) & 1) == 0
        return ok

    def save_npz(self, path, flange_posx=None, rgb=None):
        """Save the frame; flange_posx (the robot pose at capture, if known) is stored with it,
        and the 2D snapshot (JPEG + calibration) when given."""
        extra = {} if flange_posx is None else {'flange_posx': np.asarray(flange_posx, float)}
        if rgb and rgb.get('jpeg'):
            extra['rgb_jpeg'] = np.frombuffer(rgb['jpeg'], np.uint8)
            extra['rgb_calib'] = np.array(json.dumps(rgb.get('calib')))
        if self.meta.get('T_user_head_m') is not None:
            extra['T_user_head_m'] = np.asarray(self.meta['T_user_head_m'], float)
        meta = {k: v for k, v in self.meta.items() if k not in ('sim_scene', 'rgb_snapshot')}
        if self.radial is not None:
            extra['radial'] = self.radial
        np.savez_compressed(path, xyz=self.xyz, amplitude=self.amplitude, confidence=self.confidence,
                            source=np.array(self.source), timestamp=self.timestamp, frame_count=self.frame_count,
                            meta=np.array(repr(meta)), **extra)
        return path


@dataclass
class Capture:
    """A frozen frame plus what the operator adds to it (capture-time robot pose)."""
    id: str
    frame: Frame
    captured_at: float = field(default_factory=time.time)
    flange_posx: list = None          # robot flange pose at capture time [x,y,z,A,B,C], mm / deg
    pose_source: str = ''             # e.g. 'manual test input', 'simulated'
    pose_entered_at: float = None
    detections: list = None
    selected: int = None
    result: dict = None


def new_capture(frame):
    return Capture(id=f'c{next(_ids):04d}', frame=copy.deepcopy(frame))


def load_npz(path):
    """Load a saved frame. Accepts this app's files and camera_check.py / brick-vision files with
    at least an 'xyz' array (amplitude and confidence optional; several frames -> first)."""
    d = np.load(path, allow_pickle=False)
    xyz = np.asarray(d['xyz'], float)
    if xyz.ndim == 4:
        xyz = xyz[0]
    H, W = xyz.shape[:2]

    def pick(*names):
        for n in names:
            if n in d.files:
                a = np.asarray(d[n])
                return a[0] if a.ndim == 3 else a
        return None
    amp = pick('amplitude', 'amp', 'norm_amplitude')
    conf = pick('confidence', 'conf')
    if amp is None:
        amp = np.linalg.norm(np.nan_to_num(xyz), axis=2)
        amp = np.where(amp > 0, 1.0 / np.maximum(amp, 0.05) ** 2, 0)
    if conf is None:
        conf = np.zeros((H, W), np.int64)
    meta = {'file': os.path.abspath(path)}
    if 'meta' in d.files:
        meta['saved_meta'] = str(d['meta'])
    unit = 'm'
    if np.nanmedian(np.abs(xyz[np.isfinite(xyz)])) > 50:     # looks like mm
        xyz = xyz / 1000.0
        unit = 'mm (converted to m)'
    meta['xyz_unit_in_file'] = unit
    if 'source' in d.files:
        meta['recorded_source'] = str(d['source'])
    if 'rgb_jpeg' in d.files:
        meta['rgb_snapshot'] = {'jpeg': np.asarray(d['rgb_jpeg'], np.uint8).tobytes(),
                                'calib': json.loads(str(d['rgb_calib'])) if 'rgb_calib' in d.files else None,
                                'timestamp': None, 'source': 'saved with the frame'}
    if 'T_user_head_m' in d.files:
        T_saved = np.asarray(d['T_user_head_m'], float)
        meta['T_user_head_m'] = T_saved.tolist()
        try:
            import ast
            ext = ast.literal_eval(str(d['meta'])).get('extrinsicHeadToUser') if 'meta' in d.files else None
        except Exception:  # noqa: BLE001
            ext = None
        if ext:
            T_right = tf.inv_T(inv_extrinsic(ext))
            if not np.allclose(T_saved, T_right, atol=1e-6):
                # saved by a version with the wrong rotation order: back to the user frame, then to the head frame
                h, w = xyz.shape[:2]
                Pu = xyz.reshape(-1, 3) @ T_saved[:3, :3].T + T_saved[:3, 3]
                Ti = inv_extrinsic(ext)
                fix = Pu @ Ti[:3, :3].T + Ti[:3, 3]
                bad = ~np.isfinite(xyz.reshape(-1, 3)).all(1) | (np.linalg.norm(np.nan_to_num(xyz.reshape(-1, 3)), axis=1) < 1e-6)
                fix[bad] = xyz.reshape(-1, 3)[bad]
                xyz = fix.reshape(h, w, 3)
                meta['T_user_head_m'] = T_right.tolist()
                meta['repaired'] = 'XYZ re-transformed: file was saved with the old extrinsic rotation order'
            meta['extrinsicHeadToUser'] = ext
            meta['xyz_frame'] = 'head frame (extrinsic removed)'
    if 'flange_posx' in d.files:
        fp = np.asarray(d['flange_posx'], float).reshape(-1)
        if fp.shape == (6,) and np.all(np.isfinite(fp)):
            meta['recorded_flange_posx'] = [float(v) for v in fp]
    radial = pick('radial', 'radial_distance', 'distance')
    if radial is not None:
        radial = np.asarray(radial, float)
        if np.nanmedian(np.abs(radial[np.isfinite(radial)])) > 50:
            radial = radial / 1000.0
    return Frame(xyz=xyz, amplitude=np.asarray(amp, float), confidence=np.asarray(conf).astype(np.int64),
                 radial=radial, source='replay', timestamp=float(d['timestamp']) if 'timestamp' in d.files else os.path.getmtime(path),
                 frame_count=int(d['frame_count']) if 'frame_count' in d.files else 0, meta=meta)


# ----------------------------------------------------------------------------------- sources
class Source:
    kind = 'none'

    def status(self):
        return {'kind': self.kind, 'label': SOURCE_LABELS.get(self.kind, self.kind), 'connected': False}

    def latest(self):
        raise NotImplementedError

    def close(self):
        pass


class O3RSource(Source):
    """Live O3R222 through the VPU. A single FrameGrabber runs in the background and keeps the
    newest frame; the live view and Capture both use it."""
    kind = 'live'
    BUFFERS = ('XYZ', 'NORM_AMPLITUDE_IMAGE', 'CONFIDENCE_IMAGE', 'RADIAL_DISTANCE_IMAGE')

    def __init__(self, ip, port='port1', model='O3R222', timeout_ms=3000, frame_info=None, undo_extrinsic=True):
        self.undo_extrinsic = undo_extrinsic
        self._T_head_user = None
        self.ip, self.port, self.model, self.timeout_ms = ip, port, model, timeout_ms
        self.frame_info = frame_info or {}
        self._lock = threading.Lock()
        self._frame = None
        self._count = 0
        self._t_last = 0.0
        self._error = ''
        self._state = ''
        self._extrinsic = None
        self._fg = None
        self._fps = 0.0
        self._start()

    def _start(self):
        try:
            from ifm3dpy.device import O3R
            from ifm3dpy.framegrabber import FrameGrabber, buffer_id
        except ImportError:
            self._error = 'ifm3dpy is not installed (pip install ifm3dpy) - use replay or simulated mode'
            return
        try:
            dev = O3R(self.ip)
            self._bid = buffer_id
            try:
                cfg = dev.get([f'/ports/{self.port}'])
                p = cfg.get('ports', {}).get(self.port, {})
                self._state = p.get('state', '')
                self._extrinsic = p.get('processing', {}).get('extrinsicHeadToUser')
                self._head_type = p.get('info', {}).get('features', {}).get('type', '')
                if self._head_type and self._head_type != '3D':
                    self._error = (f'{self.port} is a {self._head_type} stream, not 3D: choose the 3D port '
                                   '(the one the ifm Vision Assistant shows the point cloud on)')
                if self._extrinsic and self.undo_extrinsic:
                    self._T_head_user = inv_extrinsic(self._extrinsic)
            except Exception as e:  # noqa: BLE001
                self._state = f'unknown ({e})'
            pcic = dev.port(self.port).pcic_port
            self._fg = FrameGrabber(dev, pcic_port=pcic)
            self._fg.on_new_frame(self._on_frame)
            self._fg.on_error(lambda err: setattr(self, '_error', f'frame grabber error: {err}')) \
                if hasattr(self._fg, 'on_error') else None
            self._fg.start([getattr(buffer_id, b) for b in self.BUFFERS if hasattr(buffer_id, b)])
        except Exception as e:  # noqa: BLE001
            self._error = f'cannot open {self.model} at {self.ip} {self.port}: {e}'
            self._fg = None

    def _on_frame(self, frame):
        b = self._bid
        try:
            xyz = np.asarray(frame.get_buffer(b.XYZ), float).copy()
            amp = np.asarray(frame.get_buffer(b.NORM_AMPLITUDE_IMAGE), float).copy()
            conf = np.asarray(frame.get_buffer(b.CONFIDENCE_IMAGE)).astype(np.int64).copy()
        except Exception as e:  # noqa: BLE001
            self._error = f'bad frame: {e}'
            return
        radial = None
        try:
            radial = np.asarray(frame.get_buffer(b.RADIAL_DISTANCE_IMAGE), float).copy().reshape(xyz.shape[:2])
        except Exception:  # noqa: BLE001
            pass
        if self._T_head_user is not None:        # user frame -> head frame (origin at the camera)
            T = self._T_head_user
            xyz = xyz @ T[:3, :3].T + T[:3, 3]
        now = time.time()
        with self._lock:
            self._count += 1
            if self._t_last:
                dt = now - self._t_last
                self._fps = 0.8 * self._fps + 0.2 * (1.0 / dt) if dt > 0 else self._fps
            self._t_last = now
            self._frame = Frame(xyz, amp, conf, 'live', now, self._count,
                                {'camera': self.model, 'ip': self.ip, 'port': self.port,
                                 'extrinsicHeadToUser': self._extrinsic,
                                 'T_user_head_m': (tf.inv_T(self._T_head_user).tolist() if self._T_head_user is not None
                                                   else np.eye(4).tolist()),
                                 'xyz_frame': 'head frame (extrinsic removed)' if self._T_head_user is not None
                                 else 'user frame as delivered', **self.frame_info}, radial)
            self._error = ''

    def status(self):
        with self._lock:
            age = time.time() - self._t_last if self._t_last else None
            connected = self._fg is not None and age is not None and age < 2.0
            return {'kind': self.kind, 'label': SOURCE_LABELS['live'], 'connected': connected,
                    'camera': self.model, 'ip': self.ip, 'port': self.port, 'head_state': self._state,
                    'extrinsicHeadToUser': self._extrinsic, 'frames': self._count,
                    'fps': round(self._fps, 1), 'last_frame_age_s': None if age is None else round(age, 2),
                    'error': self._error or ('' if connected else 'waiting for frames' if self._fg else '')}

    def latest(self):
        with self._lock:
            return self._frame

    def close(self):
        if self._fg is not None:
            try:
                self._fg.stop().wait()
            except Exception:  # noqa: BLE001
                pass
            self._fg = None


class O3R2DSource(Source):
    """Separate 2D port; images are not registered or synchronized to 3D."""
    def __init__(self, ip, port):
        self.ip,self.port=ip,port; self._lock=threading.Lock(); self._fg=None
        self._jpeg=None; self._timestamp=None; self._count=0; self._error=''
        try:
            from ifm3dpy.device import O3R
            from ifm3dpy.framegrabber import FrameGrabber, buffer_id
            dev=O3R(ip); ports={p.port:p for p in dev.ports()}
            if port not in ports or ports[port].type!='2D': raise ValueError(f'{port} is not a reported 2D stream')
            self._T_user_head=None
            try:
                e2=dev.get([f'/ports/{port}']).get('ports',{}).get(port,{}).get('processing',{}).get('extrinsicHeadToUser')
                if e2: self._T_user_head=tf.inv_T(inv_extrinsic(e2)).tolist()
            except Exception:  # noqa: BLE001
                pass
            self._bid=buffer_id;self._fg=FrameGrabber(dev,pcic_port=ports[port].pcic_port)
            self._fg.on_new_frame(self._on_frame)
            self._calib=None
            want=[buffer_id.JPEG_IMAGE]+([buffer_id.RGB_INFO] if hasattr(buffer_id,'RGB_INFO') else [])
            try:
                self._fg.start(want)
            except Exception:  # noqa: BLE001 - older firmware: image only, fusion then reports no calibration
                self._fg.start([buffer_id.JPEG_IMAGE])
        except Exception as e:
            self._error=f'Cannot open 2D stream: {e}';self.close()
    def _on_frame(self,frame):
        try:
            import cv2
            raw=np.asarray(frame.get_buffer(self._bid.JPEG_IMAGE),dtype=np.uint8)
            if raw.ndim==1 or (raw.ndim==2 and 1 in raw.shape):
                jpg=raw.reshape(-1).tobytes()
                if cv2.imdecode(np.frombuffer(jpg,dtype=np.uint8),cv2.IMREAD_COLOR) is None: raise ValueError('Invalid JPEG frame')
            else:
                ok,encoded=cv2.imencode('.jpg',raw)
                if not ok: raise ValueError('Cannot encode 2D frame')
                jpg=encoded.tobytes()
            calib=None
            try:
                from ifm3dpy.deserialize import RGBInfoV1
                from .fusion import calib_from_rgb_info
                calib=calib_from_rgb_info(RGBInfoV1().deserialize(frame.get_buffer(self._bid.RGB_INFO)))
            except Exception as e:  # noqa: BLE001 - registration then reports 'calibration not available'
                calib={'error':f'RGB_INFO not readable: {e}'}
            with self._lock:self._jpeg=jpg;self._timestamp=time.time();self._count+=1;self._error='';self._calib=calib
        except Exception as e:
            with self._lock:self._error=f'2D frame error: {e}'
    def snapshot(self):
        with self._lock:
            return None if self._jpeg is None else {'jpeg':self._jpeg,'timestamp':self._timestamp,'count':self._count,
                                                    'calib':getattr(self,'_calib',None),'port':self.port,
                                                    'T_user_head_m':getattr(self,'_T_user_head',None)}
    def status(self):
        with self._lock:
            age=time.time()-self._timestamp if self._timestamp is not None else None
            return {'port':self.port,'frames':self._count,'age_s':age,'connected':age is not None and age<2,'error':self._error}
    def close(self):
        if self._fg is not None:
            try:self._fg.stop().wait()
            except Exception:pass
            self._fg=None


class ReplaySource(Source):
    """Saved .npz frames (a file or a folder). Shown and captured exactly as stored."""
    kind = 'replay'

    def __init__(self, path):
        if os.path.isdir(path):
            self.files = sorted(glob.glob(os.path.join(path, '*.npz')))
        else:
            self.files = [path] if os.path.isfile(path) else []
        self.path = path
        self.index = 0
        self._frame = None
        self._error = '' if self.files else f'no .npz frames at {path}'
        if self.files:
            self._load()

    def _load(self):
        try:
            self._frame = load_npz(self.files[self.index])
            self._error = ''
        except Exception as e:  # noqa: BLE001
            self._frame, self._error = None, f'cannot read {self.files[self.index]}: {e}'

    def step(self, k):
        if self.files:
            self.index = (self.index + k) % len(self.files)
            self._load()

    def status(self):
        return {'kind': self.kind, 'label': SOURCE_LABELS['replay'], 'connected': self._frame is not None,
                'path': self.path, 'file': self.files[self.index] if self.files else None,
                'index': self.index, 'count': len(self.files), 'error': self._error}

    def latest(self):
        return self._frame


# ------------------------------------------------------------------------------- simulation
# 3D field of view per head (O3R222 datasheet O3R222-00 EN-GB 2021: 3D 224 x 172 px, 60 x 45 deg;
# its 1280 x 800 2D camera is 128 x 80 deg and is a separate stream / port)
O3R_MODELS = {'O3R222': {'fov_deg': (60.0, 45.0), 'size': (224, 172)},
              'O3R225': {'fov_deg': (105.0, 78.0), 'size': (224, 172)}}


def extrinsic_R(e):
    """Rotation of an ifm extrinsic dict: R = Rx(rotX) Ry(rotY) Rz(rotZ).
    Verified on a live O3R222 capture (2026-11-29): with this order the depth image's optical
    centre sits 17 mm from the head origin and looks along head +Z; the other five orders do not."""
    return (tf.rot_x(math.degrees(e.get('rotX', 0.0))) @ tf.rot_y(math.degrees(e.get('rotY', 0.0)))
            @ tf.rot_z(math.degrees(e.get('rotZ', 0.0))))


def extrinsic_R_old(e):
    """The order used by app versions before 2026-11-29 01:30 (wrong); kept to repair saved files."""
    return (tf.rot_z(math.degrees(e.get('rotZ', 0.0))) @ tf.rot_y(math.degrees(e.get('rotY', 0.0)))
            @ tf.rot_x(math.degrees(e.get('rotX', 0.0))))


def inv_extrinsic(e, R=None):
    """T_head_user from an ifm extrinsicHeadToUser dict (transX/Y/Z in m, rotX/Y/Z in rad,
    p_user = R p_head + t). Returned in metres."""
    R = extrinsic_R(e) if R is None else R
    t = np.array([e.get('transX', 0.0), e.get('transY', 0.0), e.get('transZ', 0.0)], float)
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R.T, -R.T @ t
    return T


def depth_check(frame):
    """Compare the XYZ point cloud with the camera's own radial distance image (what the ifm viewer
    shows as depth). |XYZ| must equal the radial distance when XYZ is in the head frame. Also gives the
    distance straight ahead (centre pixels), comparable with the viewer."""
    xyz = np.asarray(frame.xyz, float)
    H, W = xyz.shape[:2]
    ok = frame.valid_mask()
    out = {'xyz_frame': frame.meta.get('xyz_frame', ''), 'extrinsicHeadToUser': frame.meta.get('extrinsicHeadToUser')}
    rng = np.linalg.norm(np.nan_to_num(xyz), axis=2) * 1000.0
    c = np.zeros((H, W), bool)
    c[H // 2 - 4:H // 2 + 4, W // 2 - 4:W // 2 + 4] = True
    cc = c & ok
    out['centre_distance_from_xyz_mm'] = round(float(np.median(rng[cc])), 1) if cc.any() else None
    if frame.radial is None:
        out['radial_available'] = False
        return out
    rad = np.asarray(frame.radial, float) * 1000.0
    m = ok & np.isfinite(rad) & (rad > 1)
    out['radial_available'] = True
    out['centre_distance_from_depth_mm'] = round(float(np.median(rad[cc & m])), 1) if (cc & m).any() else None
    if m.sum() > 50:
        d = rng[m] - rad[m]
        out['xyz_minus_depth_median_mm'] = round(float(np.median(d)), 1)
        # the depth image is measured from the optical centre, which need not be the XYZ origin:
        # fit that point; |XYZ - o| must then match the depth image exactly
        o, res = optical_centre(xyz[m] * 1000.0, rad[m])
        out['optical_centre_in_xyz_frame_mm'] = tf.rounded(o, 1)
        out['depth_fit_p90_mm'] = round(float(np.percentile(np.abs(res), 90)), 2)
        out['agree'] = bool(out['depth_fit_p90_mm'] < 5.0 and np.linalg.norm(o) < 60.0)
    return out


def optical_centre(P_mm, radial_mm, iters=25):
    """Point o with |P - o| = radial distance (least squares). Returns o (mm) and residuals."""
    P, r = np.asarray(P_mm, float), np.asarray(radial_mm, float)
    if len(P) > 20000:
        k = np.random.default_rng(0).choice(len(P), 20000, replace=False)
        P, r = P[k], r[k]
    o = np.zeros(3)
    for _ in range(iters):
        D = P - o
        n = np.maximum(np.linalg.norm(D, axis=1), 1e-6)
        step = np.linalg.lstsq(-D / n[:, None], n - r, rcond=None)[0]
        o = o - step
        if np.linalg.norm(step) < 1e-4:
            break
    return o, np.linalg.norm(P - o, axis=1) - r


def optical_axes(xyz, valid):
    """Camera optical axes from the data (columns: image right, image down, viewing direction),
    in the XYZ frame. Works whatever the head frame convention is."""
    P = np.asarray(xyz, float)
    H, W = P.shape[:2]
    n = np.linalg.norm(P, axis=2, keepdims=True)
    U = np.where(n > 1e-6, P / np.maximum(n, 1e-9), 0)
    ok = valid & (n[..., 0] > 1e-6)
    r0, r1, c0, c1 = H // 2 - H // 6, H // 2 + H // 6, W // 2 - W // 6, W // 2 + W // 6
    fwd = np.median(U[r0:r1, c0:c1][ok[r0:r1, c0:c1]], axis=0)
    fwd /= np.linalg.norm(fwd)
    k = 6
    dc = (U[r0:r1, c0 + k:c1 + k] - U[r0:r1, c0 - k:c1 - k])[ok[r0:r1, c0 + k:c1 + k] & ok[r0:r1, c0 - k:c1 - k]]
    right = np.median(dc, axis=0)
    right -= fwd * (right @ fwd)
    right /= np.linalg.norm(right)
    down = np.cross(fwd, right)
    return np.column_stack([right, down, fwd])


def brick_pose(x, y, yaw_deg, table_z=0.0, height=80.0, tilt_deg=0.0, tilt_axis_deg=0.0):
    """Base pose of a brick's top-face centre (z up out of the top face, x along the long side)."""
    R = tf.rot_z(tilt_axis_deg) @ tf.rot_x(tilt_deg) @ tf.rot_z(yaw_deg - tilt_axis_deg)
    Tb = tf.to_T(R, [x, y, table_z])                 # bottom centre resting on the table
    return Tb @ tf.to_T(None, [0, 0, height])


def cast_rays(T, d_cam, bricks, table_z, brick_size):
    """Ray-cast unit directions d_cam (camera frame) from pose T (base, mm) against the table plane
    and brick boxes. Returns hit distance t (inf = miss), surface normal, reflectivity, base directions."""
    T = np.asarray(T, float)
    d = d_cam @ T[:3, :3].T
    o = T[:3, 3]
    n = len(d)
    t = np.full(n, np.inf)
    nrm = np.zeros((n, 3))
    refl = np.zeros(n)
    with np.errstate(divide='ignore', invalid='ignore'):
        tt = (table_z - o[2]) / d[:, 2]
        hit = tt > 0
        t = np.where(hit, tt, t)
        nrm[hit] = [0, 0, 1]
        refl[hit] = 0.45
        L, Wd, Hh = brick_size
        for Tt in bricks:
            Tc = np.asarray(Tt) @ tf.to_T(None, [0, 0, -Hh / 2])        # box centre
            Ri, ci = Tc[:3, :3], Tc[:3, 3]
            ob = Ri.T @ (o - ci)
            db = d @ Ri
            half = np.array([L / 2, Wd / 2, Hh / 2])
            t1, t2 = (-half - ob) / db, (half - ob) / db
            tmin = np.minimum(t1, t2)
            tn = np.max(tmin, axis=1)
            tf_ = np.min(np.maximum(t1, t2), axis=1)
            bh = (tn <= tf_) & (tn > 0) & (tn < t)
            if bh.any():
                ax = np.argmax(tmin[bh], axis=1)
                nb = np.zeros((bh.sum(), 3))
                nb[np.arange(len(ax)), ax] = -np.sign(db[bh][np.arange(len(ax)), ax])
                t = np.where(bh, tn, t)
                nrm[bh] = nb @ Ri.T
                refl[bh] = 0.8
    return t, nrm, refl, d


def render(T_base_cam, bricks, table_z=0.0, model='O3R222', noise_mm=1.5, dropout=0.002,
           brick_size=(200.0, 100.0, 80.0), seed=None):
    """Ray-cast an O3R-like frame: a flat table at table_z (base frame) and bricks (list of
    top-face poses from brick_pose()). Returns (xyz HxWx3 m camera frame, amplitude, confidence)."""
    rng = np.random.default_rng(seed)
    m = O3R_MODELS[model]
    W, H = m['size']
    fx, fy = m['fov_deg']
    u = np.tan(np.radians(np.linspace(-fx / 2, fx / 2, W)))
    v = np.tan(np.radians(np.linspace(-fy / 2, fy / 2, H)))
    U, V = np.meshgrid(u, v)
    d_cam = np.stack([np.ones_like(U), -U, -V], -1).reshape(-1, 3)   # X forward, Y left, Z up
    d_cam /= np.linalg.norm(d_cam, axis=1, keepdims=True)
    T = np.asarray(T_base_cam, float)
    t, nrm, refl, d = cast_rays(T, d_cam, bricks, table_z, brick_size)
    o = T[:3, 3]
    n = len(d)
    ok = np.isfinite(t)
    tt = np.where(ok, t, 0.0)
    P = o + d * tt[:, None]
    cosi = np.abs(np.sum(nrm * d, axis=1))
    r = np.where(ok, tt, 1.0)
    amp = np.where(ok, refl * cosi / np.maximum(r / 1000.0, 0.05) ** 2, 0.0)
    amp = amp * (1 + rng.normal(scale=0.03, size=n))
    # range noise along the ray, larger at grazing angles
    P = P + d * (rng.normal(size=n) * noise_mm / np.maximum(cosi, 0.3))[:, None]
    bad = ~ok | (cosi < 0.08) | (rng.random(n) < dropout)
    Ti = tf.inv_T(T)
    cam = (Ti[:3, :3] @ P.T).T + Ti[:3, 3]
    cam[bad] = 0.0
    amp[bad] = 0.0
    conf = np.where(bad, 1, 0)
    return (cam / 1000.0).reshape(H, W, 3), amp.reshape(H, W), conf.reshape(H, W).astype(np.int64)


DEFAULT_SIM = {
    # T_flange_cam used by the simulated camera (the "true" mounting). The example calibration
    # file uses the same numbers so a simulated capture converts consistently.
    'T_flange_cam_posx': [0.0, -75.0, 60.0, 0.0, -90.0, 0.0],
    'flange_posx': [550.0, -350.0, 830.0, 0.0, 180.0, 0.0],   # robot pose at capture (simulated)
    'table_z': 300.0,
    'bricks': [{'x': 560.0, 'y': -338.0, 'yaw_deg': 12.0}],
    'noise_mm': 1.5,
}


class SimSource(Source):
    """A simulated O3R222 on the wrist looking at bricks on a table. The robot pose and the
    true brick poses are known, so results can be checked against ground truth."""
    kind = 'simulated'

    def __init__(self, scene=None, brick_size=(200.0, 100.0, 80.0), model='O3R222', fps=5.0):
        self.scene = copy.deepcopy(DEFAULT_SIM)
        self.scene.update(scene or {})
        self.brick_size = brick_size
        self.model = model
        self.period = 1.0 / fps
        self._frame = None
        self._count = 0
        self._lock = threading.Lock()

    def set_scene(self, **kw):
        with self._lock:
            self.scene.update(kw)
            self._frame = None

    def truth(self):
        s = self.scene
        H = self.brick_size[2]
        poses = [brick_pose(b['x'], b['y'], b.get('yaw_deg', 0.0), s['table_z'], H,
                            b.get('tilt_deg', 0.0), b.get('tilt_axis_deg', 0.0)) for b in s['bricks']]
        T_bc = tf.posx_to_T(s['flange_posx']) @ tf.posx_to_T(s['T_flange_cam_posx'])
        return T_bc, poses

    def latest(self):
        with self._lock:
            if self._frame is not None and time.time() - self._frame.timestamp < self.period:
                return self._frame
            T_bc, poses = self.truth()
            xyz, amp, conf = render(T_bc, poses, self.scene['table_z'], self.model,
                                    self.scene.get('noise_mm', 1.5), brick_size=self.brick_size)
            self._count += 1
            radial = np.linalg.norm(np.nan_to_num(xyz), axis=2)
            self._frame = Frame(xyz, amp, conf, 'simulated', time.time(), self._count,
                                {'camera': f'simulated {self.model}',
                                 'sim_flange_posx': list(self.scene['flange_posx']),
                                 'sim_table_z_mm': float(self.scene['table_z']),
                                 'sim_T_flange_cam_posx': list(self.scene['T_flange_cam_posx']),
                                 'sim_truth_top_centres_base_mm': [tf.rounded(p[:3, 3], 2) for p in poses],
                                 'sim_truth_yaw_deg': [round(math.degrees(math.atan2(p[1, 0], p[0, 0])), 2) for p in poses],
                                 'sim_scene': copy.deepcopy(self.scene)}, radial)
            return self._frame

    def status(self):
        return {'kind': self.kind, 'label': SOURCE_LABELS['simulated'], 'connected': True,
                'camera': f'simulated {self.model}', 'frames': self._count, 'scene': self.scene, 'error': ''}
