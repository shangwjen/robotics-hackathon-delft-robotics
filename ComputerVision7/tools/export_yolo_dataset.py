#!/usr/bin/env python3
"""Build a YOLO oriented-box (OBB) dataset of bricks for the O3R images.

Two kinds of data:
  --sim N            N random simulated frames; labels from the simulator's TRUE brick
                     poses (independent of the depth detector). Good for a starter model.
  --frames DIR ...   saved .npz frames (data/captures). Labels are PROPOSED by the depth
                     detector (ok / incomplete candidates); check and fix them in a labelling
                     tool (CVAT, Label Studio, Roboflow: "YOLO OBB" format) before training, or
                     YOLO will only learn to copy the depth detector.

    python3 tools/export_yolo_dataset.py --sim 600 --out datasets/bricks
    python3 tools/export_yolo_dataset.py --frames data/captures --out datasets/bricks_real

Output: images/{train,val}/*.png, labels/{train,val}/*.txt (class x1 y1 ... x4 y4, normalised),
data.yaml. Images are made with wba.yolo.yolo_image(), the same function the app uses.
"""
import argparse
import glob
import math
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
from wba import camera, config, detect, transforms as tf  # noqa: E402
from wba.yolo import yolo_image  # noqa: E402


def project_ifm(P_cam_mm, model='O3R222'):
    """Camera-frame points -> pixel (u, v) for the simulated O3R grid (tan-spaced like render())."""
    m = camera.O3R_MODELS[model]
    W, H = m['size']
    fx, fy = m['fov_deg']
    P = np.asarray(P_cam_mm, float)
    au = np.degrees(np.arctan2(-P[:, 1], P[:, 0]))
    av = np.degrees(np.arctan2(-P[:, 2], P[:, 0]))
    return np.column_stack([(au + fx / 2) / fx * (W - 1), (av + fy / 2) / fy * (H - 1)])


def sim_scene(rng, brick):
    n = int(rng.choice([0, 1, 1, 1, 2, 2, 3]))
    fz = rng.uniform(560, 900)
    flange = [rng.uniform(500, 600), rng.uniform(-400, -300), fz, 0.0, 180.0 + rng.uniform(-6, 6), rng.uniform(-40, 40)]
    bricks = []
    tries = 0
    while len(bricks) < n and tries < 50:
        tries += 1
        b = {'x': rng.uniform(380, 740), 'y': rng.uniform(-560, -150), 'yaw_deg': rng.uniform(-90, 90)}
        if rng.random() < 0.15:
            b['tilt_deg'] = rng.uniform(3, 15)
            b['tilt_axis_deg'] = rng.uniform(0, 180)
        if all(math.hypot(b['x'] - o['x'], b['y'] - o['y']) > 1.15 * brick['length_mm'] for o in bricks):
            bricks.append(b)
    return {'flange_posx': flange, 'bricks': bricks, 'table_z': rng.uniform(250, 350),
            'noise_mm': rng.uniform(0.8, 3.0)}


def sim_labels(src, brick):
    """True top-face corners -> normalised OBB label lines."""
    T_bc, poses = src.truth()
    Ti = tf.inv_T(T_bc)
    L, W = brick['length_mm'], brick['width_mm']
    Wd, Hd = camera.O3R_MODELS[src.model]['size']
    lines = []
    for T in poses:
        corners = np.array([[sx * L / 2, sy * W / 2, 0, 1] for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))])
        Pb = (T @ corners.T).T[:, :3]
        Pc = (Ti[:3, :3] @ Pb.T).T + Ti[:3, 3]
        if np.any(Pc[:, 0] <= 0):
            continue
        uv = project_ifm(Pc, src.model)
        inside = np.mean((uv[:, 0] >= 0) & (uv[:, 0] <= Wd - 1) & (uv[:, 1] >= 0) & (uv[:, 1] <= Hd - 1))
        if inside == 0 and not _overlaps(uv, Wd, Hd):
            continue
        uv[:, 0] = np.clip(uv[:, 0], 0, Wd - 1) / (Wd - 1)
        uv[:, 1] = np.clip(uv[:, 1], 0, Hd - 1) / (Hd - 1)
        if cv2.contourArea(uv.astype(np.float32)) * Wd * Hd < 60:
            continue
        lines.append('0 ' + ' '.join(f'{v:.5f}' for v in uv.reshape(-1)))
    return lines


def _overlaps(uv, W, H):
    return uv[:, 0].max() >= 0 and uv[:, 0].min() <= W - 1 and uv[:, 1].max() >= 0 and uv[:, 1].min() <= H - 1


def detector_labels(frame, s):
    r = detect.detect(frame.xyz, frame.amplitude, frame.confidence, s['brick'], s['detection'])
    H, W = frame.shape
    lines = []
    for c in r.candidates:
        codes = {w[1] for w in c.warnings}
        if c.status == 'ok' or codes <= {'incomplete', 'size'} and 'incomplete' in codes:
            uv = np.array(c.outline_px, float)
            uv[:, 0] = np.clip(uv[:, 0], 0, W - 1) / (W - 1)
            uv[:, 1] = np.clip(uv[:, 1], 0, H - 1) / (H - 1)
            lines.append('0 ' + ' '.join(f'{v:.5f}' for v in uv.reshape(-1)))
    return lines


def write(out, split, name, img, lines):
    cv2.imwrite(os.path.join(out, 'images', split, name + '.png'), img)
    with open(os.path.join(out, 'labels', split, name + '.txt'), 'w') as f:
        f.write('\n'.join(lines) + ('\n' if lines else ''))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--sim', type=int, default=0, help='number of random simulated frames')
    ap.add_argument('--frames', nargs='*', default=[], help='.npz files or folders')
    ap.add_argument('--out', default='datasets/bricks')
    ap.add_argument('--val', type=float, default=0.15, help='share of images for validation')
    ap.add_argument('--seed', type=int, default=0)
    a = ap.parse_args()
    s = config.load_settings()
    rng = np.random.default_rng(a.seed)
    for d in ('images/train', 'images/val', 'labels/train', 'labels/val'):
        os.makedirs(os.path.join(a.out, d), exist_ok=True)
    n = 0
    b = s['brick']
    for i in range(a.sim):
        src = camera.SimSource(sim_scene(rng, b), (b['length_mm'], b['width_mm'], b['height_mm']))
        f = src.latest()
        split = 'val' if rng.random() < a.val else 'train'
        write(a.out, split, f'sim_{i:05d}', yolo_image(f.amplitude, f.xyz, f.valid_mask()), sim_labels(src, b))
        n += 1
    files = []
    for p in a.frames:
        files += sorted(glob.glob(os.path.join(p, '*.npz'))) if os.path.isdir(p) else [p]
    for p in files:
        f = camera.load_npz(p)
        split = 'val' if rng.random() < a.val else 'train'
        write(a.out, split, 'real_' + os.path.splitext(os.path.basename(p))[0], yolo_image(f.amplitude, f.xyz, f.valid_mask()),
              detector_labels(f, s))
        n += 1
    with open(os.path.join(a.out, 'data.yaml'), 'w') as fh:
        fh.write(f'path: {os.path.abspath(a.out)}\ntrain: images/train\nval: images/val\nnames:\n  0: brick\n')
    print(f'wrote {n} images to {a.out} (data.yaml inside)' + ('; CHECK the labels of real frames before training' if files else ''))


if __name__ == '__main__':
    main()
