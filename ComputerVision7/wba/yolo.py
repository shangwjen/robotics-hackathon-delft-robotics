"""Optional second detector: YOLO oriented boxes (ultralytics) on the O3R amplitude/depth image,
cross-checked against the depth-based detector.

YOLO only proposes WHERE a brick is in the image. Centre, height, angle and tilt still come from
the depth points (detect.py). Cross-checking catches cases where one of the two is fooled:
  * a depth candidate YOLO does not see          -> 'not_seen_by_yolo' (uncertain)
  * YOLO and depth outlines overlap only partly   -> 'yolo_partial' (uncertain)
  * outline angles disagree                       -> 'yolo_angle' (uncertain)
  * YOLO sees a brick the depth detector missed   -> image warning 'yolo_only'

Needs `pip install ultralytics` and a trained brick model (models/*.pt). The pretrained YOLO
models do not know "brick": train one with tools/export_yolo_dataset.py + tools/train_yolo.py.
Without ultralytics or a model, the app runs exactly as before and says YOLO is off.
"""
import math
import os
import threading

import cv2
import numpy as np

from . import detect


def yolo_image(amplitude, xyz_m, valid):
    """3-channel uint8 image fed to YOLO (training and inference MUST use this same function):
    B = amplitude (log, robust range), G = near-is-bright depth, R = amplitude."""
    a8 = detect.amplitude_u8(amplitude, valid)
    rng = np.linalg.norm(np.nan_to_num(np.asarray(xyz_m, float)), axis=2) * 1000.0
    d8 = detect.depth_u8(rng, valid)
    return np.dstack([a8, d8, a8])


def _poly_iou(p, q):
    p = np.asarray(p, np.float32).reshape(-1, 2)
    q = np.asarray(q, np.float32).reshape(-1, 2)
    hp, hq = cv2.convexHull(p), cv2.convexHull(q)
    inter, _ = cv2.intersectConvexConvex(hp, hq)
    a, b = cv2.contourArea(hp), cv2.contourArea(hq)
    u = a + b - inter
    return float(inter / u) if u > 0 else 0.0


def _poly_angle(poly):
    """Angle (deg, mod 180) of the long side of a 4-point outline."""
    P = np.asarray(poly, float).reshape(-1, 2)
    best = None
    for i in range(len(P)):
        d = P[(i + 1) % len(P)] - P[i]
        L = float(np.hypot(*d))
        if best is None or L > best[0]:
            best = (L, math.degrees(math.atan2(d[1], d[0])) % 180.0)
    return best[1]


def _ang_diff(a, b):
    return abs((a - b + 90.0) % 180.0 - 90.0)


class YoloDetector:
    def __init__(self, weights, conf=0.25, imgsz=448, device='cpu'):
        self.weights = weights
        self.conf, self.imgsz, self.device = float(conf), int(imgsz), device
        self.model = None
        self.error = ''
        self.task = ''
        self._lock = threading.Lock()
        self._load()

    def _load(self):
        if not self.weights or not os.path.isfile(self.weights):
            self.error = f'no YOLO model file at {self.weights} (train one: tools/train_yolo.py)'
            return
        try:
            from ultralytics import YOLO
        except ImportError:
            self.error = 'ultralytics is not installed (./run.sh setup-yolo)'
            return
        try:
            self.model = YOLO(self.weights)
            self.task = getattr(self.model, 'task', '')
        except Exception as e:  # noqa: BLE001
            self.error = f'cannot load {self.weights}: {e}'

    @property
    def available(self):
        return self.model is not None

    def status(self):
        return {'available': self.available, 'model': self.weights, 'task': self.task,
                'conf': self.conf, 'error': self.error}

    def predict(self, img):
        """img: HxWx3 uint8 from yolo_image(). -> [{'poly_px': 4x[u, v], 'conf', 'class'}]"""
        if not self.available:
            return []
        with self._lock:
            r = self.model.predict(img, imgsz=self.imgsz, conf=self.conf, device=self.device, verbose=False)[0]
        out = []
        names = getattr(r, 'names', {}) or {}
        if getattr(r, 'obb', None) is not None and len(r.obb):
            polys = r.obb.xyxyxyxy.cpu().numpy()
            for p, c, k in zip(polys, r.obb.conf.cpu().numpy(), r.obb.cls.cpu().numpy()):
                out.append({'poly_px': [[round(float(u), 1), round(float(v), 1)] for u, v in p.reshape(4, 2)],
                            'conf': round(float(c), 3), 'class': names.get(int(k), str(int(k)))})
        elif getattr(r, 'boxes', None) is not None and len(r.boxes):
            for (x0, y0, x1, y1), c, k in zip(r.boxes.xyxy.cpu().numpy(), r.boxes.conf.cpu().numpy(),
                                              r.boxes.cls.cpu().numpy()):
                out.append({'poly_px': [[float(x0), float(y0)], [float(x1), float(y0)], [float(x1), float(y1)], [float(x0), float(y1)]],
                            'conf': round(float(c), 3), 'class': names.get(int(k), str(int(k))), 'axis_aligned': True})
        return out


def cross_check(result, boxes, settings, axis_aligned=False):
    """Add YOLO agreement to every depth candidate of a detect.DetectionResult (in place).
    Returns the cross-check summary for the JSON."""
    ys = settings
    match_iou, partial_iou = float(ys['match_iou']), float(ys['partial_iou'])
    max_ang = float(ys['max_angle_diff_deg'])
    used = set()
    rows = []
    for c in result.candidates:
        best, bi = 0.0, None
        for j, b in enumerate(boxes):
            iou = _poly_iou(c.outline_px, b['poly_px'])
            if iou > best:
                best, bi = iou, j
        info = {'candidate': c.index, 'yolo_box': bi, 'iou': round(best, 3),
                'yolo_conf': boxes[bi]['conf'] if bi is not None else None, 'agrees': False}
        if bi is not None and best >= partial_iou:
            used.add(bi)
        if bi is None or best < partial_iou:
            c.warnings.append((detect.SOFT, 'not_seen_by_yolo', 'YOLO does not see a brick here (cross-check failed)'))
        elif best < match_iou:
            c.warnings.append((detect.SOFT, 'yolo_partial', f'YOLO outline overlaps only {best:.0%} (cross-check weak)'))
        else:
            da = None if (axis_aligned or boxes[bi].get('axis_aligned')) else _ang_diff(_poly_angle(c.outline_px), _poly_angle(boxes[bi]['poly_px']))
            info['angle_diff_deg'] = None if da is None else round(da, 1)
            if da is not None and da > max_ang:
                c.warnings.append((detect.SOFT, 'yolo_angle', f'YOLO outline angle differs by {da:.0f} deg'))
            else:
                info['agrees'] = True
        c.yolo = info
        if (c.status == 'ok' and ys.get('affects_status', False)
                and any(w[1] in ('not_seen_by_yolo', 'yolo_partial', 'yolo_angle') for w in c.warnings)):
            c.status = detect.SOFT
        rows.append(info)
    only = [j for j, b in enumerate(boxes) if j not in used and b['conf'] >= float(ys['yolo_only_min_conf'])]
    for j in only:
        result.image_warnings.append((detect.SOFT, 'yolo_only',
                                      f'YOLO sees a brick (box {j}, {boxes[j]["conf"]:.0%}) that the depth detector did not measure'))
    # re-rank after status changes
    rank = {'ok': 0, detect.SOFT: 1, detect.HARD: 2}
    order = sorted(result.candidates, key=lambda c: (rank[c.status], -c.score))
    remap = {c.index: i for i, c in enumerate(order)}
    for c in order:
        c.index = remap[c.index]
        c.yolo['candidate'] = c.index
    result.candidates[:] = order
    return {'boxes': boxes, 'matches': [c.yolo for c in order], 'yolo_only': only}
