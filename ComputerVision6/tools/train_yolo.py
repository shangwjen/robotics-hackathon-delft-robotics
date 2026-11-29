#!/usr/bin/env python3
"""Train the YOLO brick model (oriented boxes) and copy the best weights to models/.

    python3 tools/train_yolo.py datasets/bricks/data.yaml                    # from YOLO11n-OBB (downloads ~6 MB once)
    python3 tools/train_yolo.py datasets/bricks_real/data.yaml --from models/brick_obb.pt --epochs 60

Then set "yolo": {"model": "models/brick_obb.pt"} in config/settings.json (the default) and
press Reload config files. CPU works (slow); a GPU is used automatically if torch sees one.
"""
import argparse
import os
import shutil
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('data')
    ap.add_argument('--from', dest='base', default='yolo11n-obb.pt', help='start weights')
    ap.add_argument('--epochs', type=int, default=40)
    ap.add_argument('--imgsz', type=int, default=448)
    ap.add_argument('--batch', type=int, default=16)
    ap.add_argument('--device', default=None, help='cpu, 0, ... (default: auto)')
    ap.add_argument('--out', default=os.path.join(ROOT, 'models', 'brick_obb.pt'))
    a = ap.parse_args()
    from ultralytics import YOLO
    m = YOLO(a.base)
    kw = dict(data=a.data, epochs=a.epochs, imgsz=a.imgsz, batch=a.batch, project=os.path.join(ROOT, 'runs'),
              name='brick_obb', exist_ok=True, fliplr=0.5, flipud=0.5, degrees=0.0, mosaic=1.0, hsv_h=0.0,
              hsv_s=0.0, hsv_v=0.3, plots=False, verbose=False)
    if a.device is not None:
        kw['device'] = a.device
    res = m.train(**kw)
    best = os.path.join(res.save_dir, 'weights', 'best.pt')
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    shutil.copy(best, a.out)
    print('model saved to', a.out)
    met = m.val(data=a.data, imgsz=a.imgsz, verbose=False)
    print(f'validation mAP50 {met.box.map50:.3f}  mAP50-95 {met.box.map:.3f}')


if __name__ == '__main__':
    sys.exit(main())
