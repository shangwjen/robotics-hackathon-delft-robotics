"""Frame sources: live O3R222 (ifm3dpy), replay of saved .npz frames, and a simulated camera.

One stream per source: the live view and Capture both read the SAME newest frame object, so a
captured image, its XYZ points and its confidence always come from one camera frame.

Frame arrays (O3R222: 172 rows x 224 columns):
  xyz         HxWx3 float, metres, O3R user frame (X viewing direction, Y left, Z up)
  amplitude   HxW float (normalised amplitude, arbitrary units)
  confidence  HxW int; bit 0 set = invalid pixel (ifm convention)
"""
import copy
import glob
import itertools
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

    def save_npz(self, path, flange_posx=None):
        """Save the frame; flange_posx (the robot pose at capture, if known) is stored with it."""
        extra = {} if flange_posx is None else {'flange_posx': np.asarray(flange_posx, float)}
        meta = {k: v for k, v in self.meta.items() if k != 'sim_scene'}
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
    if 'flange_posx' in d.files:
        fp = np.asarray(d['flange_posx'], float).reshape(-1)
        if fp.shape == (6,) and np.all(np.isfinite(fp)):
            meta['recorded_flange_posx'] = [float(v) for v in fp]
    return Frame(xyz=xyz, amplitude=np.asarray(amp, float), confidence=np.asarray(conf).astype(np.int64),
                 source='replay', timestamp=float(d['timestamp']) if 'timestamp' in d.files else os.path.getmtime(path),
                 frame_count=int(d['frame_count']) if 'frame_count' in d.files else 0, meta=meta)


# ----------------------------------------------------------------------------------- sources
class Source:
    kind = 'none'
    capture_supported = True

    def status(self):
        return {'kind': self.kind, 'label': SOURCE_LABELS.get(self.kind, self.kind), 'connected': False}

    def latest(self):
        raise NotImplementedError

    def latest_jpeg(self):
        return None

    def close(self):
        pass


class O3RSource(Source):
    """One selected VPU stream. 3D frames can be captured, and 2D JPEGs are for preview."""
    kind = 'live'
    MAX_FRAME_AGE_S = 2.0
    BUFFERS_3D = ('XYZ', 'RADIAL_DISTANCE_IMAGE', 'NORM_AMPLITUDE_IMAGE', 'CONFIDENCE_IMAGE')

    def __init__(self, ip, port='port4', model='O3R222', timeout_ms=3000, frame_info=None):
        self.ip, self.port, self.model, self.timeout_ms = ip, port, model, timeout_ms
        self.frame_info = frame_info or {}
        self._lock = threading.Lock()
        self._frame = None
        self._jpeg = None
        self._count = 0
        self._t_last = 0.0
        self._started_at = time.monotonic()
        self._error = ''
        self._state = ''
        self._extrinsic = None
        self._fg = None
        self._fps = 0.0
        self.port_type = None
        self.pcic_port = None
        self.ports = []
        self._start()

    @property
    def capture_supported(self):
        return self.port_type == '3D'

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
            self.ports = [
                {'port': p.port, 'kind': p.type, 'pcic_port': p.pcic_port}
                for p in dev.ports()
            ]
            selected = next((p for p in self.ports if p['port'] == self.port), None)
            if selected is None:
                available = ', '.join(f"{p['port']} ({p['kind']})" for p in self.ports) or 'none'
                raise ValueError(f'port is absent from the VPU inventory. Available ports: {available}')
            self.port_type, self.pcic_port = selected['kind'], selected['pcic_port']
            if self.port_type not in ('2D', '3D'):
                raise ValueError(f'{self.port} reports {self.port_type}; choose a 2D or 3D camera port')
            try:
                cfg = dev.get([f'/ports/{self.port}'])
                p = cfg.get('ports', {}).get(self.port, {})
                self._state = p.get('state', '')
                self._extrinsic = p.get('processing', {}).get('extrinsicHeadToUser')
            except Exception as e:  # noqa: BLE001
                self._state = f'unknown ({e})'
            self._fg = FrameGrabber(dev, pcic_port=self.pcic_port)
            self._fg.on_new_frame(self._on_frame)
            if hasattr(self._fg, 'on_error'):
                self._fg.on_error(self._on_error)
            buffers = self.BUFFERS_3D if self.capture_supported else ('JPEG_IMAGE',)
            self._fg.start([getattr(buffer_id, b) for b in buffers])
        except Exception as e:  # noqa: BLE001
            self.close()
            self._error = f'cannot open {self.ip} {self.port}: {e}'

    def _on_error(self, error):
        with self._lock:
            self._error = f'{self.port} (TCP {self.pcic_port}): {error}'

    def _on_frame(self, frame):
        b = self._bid
        try:
            if self.capture_supported:
                xyz = np.array(frame.get_buffer(b.XYZ), dtype=float, copy=True)
                amp = np.array(frame.get_buffer(b.NORM_AMPLITUDE_IMAGE), dtype=float, copy=True)
                conf = np.array(frame.get_buffer(b.CONFIDENCE_IMAGE), dtype=np.int64, copy=True)
                if amp.ndim == 3 and amp.shape[-1] == 1:
                    amp = amp[..., 0]
                if conf.ndim == 3 and conf.shape[-1] == 1:
                    conf = conf[..., 0]
                if xyz.ndim != 3 or xyz.shape[-1] != 3 or amp.shape != xyz.shape[:2] or conf.shape != xyz.shape[:2]:
                    raise ValueError(f'incompatible 3D buffer shapes: XYZ {xyz.shape}, amplitude {amp.shape}, confidence {conf.shape}')
            else:
                jpeg = np.asarray(frame.get_buffer(b.JPEG_IMAGE), dtype=np.uint8).tobytes()
                if not jpeg.startswith(b'\xff\xd8'):
                    raise ValueError('JPEG buffer is missing its image header')
        except Exception as e:  # noqa: BLE001
            self._on_error(f'bad frame: {e}')
            return
        now = time.monotonic()
        with self._lock:
            self._count += 1
            if self._t_last:
                dt = now - self._t_last
                self._fps = 0.8 * self._fps + 0.2 * (1.0 / dt) if dt > 0 else self._fps
            self._t_last = now
            if self.capture_supported:
                self._frame = Frame(xyz, amp, conf, 'live', time.time(), self._count,
                                    {'camera': self.model, 'ip': self.ip, 'port': self.port,
                                     'extrinsicHeadToUser': self._extrinsic, **self.frame_info})
            else:
                self._jpeg = jpeg
            self._error = ''

    def status(self):
        with self._lock:
            now = time.monotonic()
            age = now - self._t_last if self._t_last else None
            connected = self._fg is not None and age is not None and age < self.MAX_FRAME_AGE_S
            error = self._error
            if self._fg is not None and not connected and not error:
                if now - self._started_at >= self.timeout_ms / 1000:
                    error = (f'No fresh {self.port_type} frames from {self.port} (TCP {self.pcic_port}). '
                             'Check the head is in RUN state and close other apps streaming this port.')
                else:
                    error = 'waiting for frames'
            return {'kind': self.kind, 'label': SOURCE_LABELS['live'], 'connected': connected,
                    'camera': self.model, 'ip': self.ip, 'port': self.port, 'head_state': self._state,
                    'ports': self.ports, 'port_type': self.port_type, 'pcic_port': self.pcic_port,
                    'capture_supported': self.capture_supported,
                    'extrinsicHeadToUser': self._extrinsic, 'frames': self._count,
                    'fps': round(self._fps, 1), 'last_frame_age_s': None if age is None else round(age, 2),
                    'error': error}

    def latest(self):
        with self._lock:
            return self._frame if self._has_fresh_frame() else None

    def latest_jpeg(self):
        with self._lock:
            return self._jpeg if self._has_fresh_frame() else None

    def _has_fresh_frame(self):
        return self._fg is not None and self._t_last > 0 and time.monotonic() - self._t_last < self.MAX_FRAME_AGE_S

    def close(self):
        if self._fg is not None:
            try:
                self._fg.stop().wait()
            except Exception:  # noqa: BLE001
                pass
            with self._lock:
                self._fg = self._frame = self._jpeg = None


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
O3R_MODELS = {'O3R222': {'fov_deg': (105.0, 78.0), 'size': (224, 172)},
              'O3R225': {'fov_deg': (60.0, 45.0), 'size': (224, 172)}}


def brick_pose(x, y, yaw_deg, table_z=0.0, height=80.0, tilt_deg=0.0, tilt_axis_deg=0.0):
    """Base pose of a brick's top-face centre (z up out of the top face, x along the long side)."""
    R = tf.rot_z(tilt_axis_deg) @ tf.rot_x(tilt_deg) @ tf.rot_z(yaw_deg - tilt_axis_deg)
    Tb = tf.to_T(R, [x, y, table_z])                 # bottom centre resting on the table
    return Tb @ tf.to_T(None, [0, 0, height])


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
            self._frame = Frame(xyz, amp, conf, 'simulated', time.time(), self._count,
                                {'camera': f'simulated {self.model}',
                                 'sim_flange_posx': list(self.scene['flange_posx']),
                                 'sim_T_flange_cam_posx': list(self.scene['T_flange_cam_posx']),
                                 'sim_truth_top_centres_base_mm': [tf.rounded(p[:3, 3], 2) for p in poses],
                                 'sim_truth_yaw_deg': [round(math.degrees(math.atan2(p[1, 0], p[0, 0])), 2) for p in poses],
                                 'sim_scene': copy.deepcopy(self.scene)})
            return self._frame

    def status(self):
        return {'kind': self.kind, 'label': SOURCE_LABELS['simulated'], 'connected': True,
                'camera': f'simulated {self.model}', 'frames': self._count, 'scene': self.scene, 'error': ''}
