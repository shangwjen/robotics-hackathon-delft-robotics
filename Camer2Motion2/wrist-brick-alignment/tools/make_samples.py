#!/usr/bin/env python3
"""Write simulated O3R222 frames to data/samples/ for replay mode and the tests.

    python3 tools/make_samples.py

Each file holds the frame and the (simulated) robot flange pose it was taken from, so replay
fills the capture-time pose. Ground truth is in data/samples/README.md.
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
from wba import camera  # noqa: E402

SCENES = {
    '01_single_brick': {'bricks': [{'x': 560.0, 'y': -338.0, 'yaw_deg': 12.0}]},
    '02_two_bricks': {'bricks': [{'x': 560.0, 'y': -338.0, 'yaw_deg': 12.0}, {'x': 545.0, 'y': -540.0, 'yaw_deg': -25.0}]},
    '03_cut_off_at_edge': {'bricks': [{'x': 560.0, 'y': -338.0, 'yaw_deg': 5.0}, {'x': 870.0, 'y': -380.0, 'yaw_deg': 0.0}]},
    '04_tilted_brick': {'bricks': [{'x': 560.0, 'y': -338.0, 'yaw_deg': 30.0, 'tilt_deg': 14.0, 'tilt_axis_deg': 30.0}]},
    '06_bricks_touching': {'bricks': [{'x': 560.0, 'y': -338.0, 'yaw_deg': 0.0}, {'x': 560.0, 'y': -237.0, 'yaw_deg': 0.0}]},
    '05_close_up': {'flange_posx': [560.0, -300.0, 650.0, 0.0, 180.0, 0.0],
                    'bricks': [{'x': 565.0, 'y': -335.0, 'yaw_deg': -8.0}]},
}


def main(out=None):
    out = out or os.path.join(os.path.dirname(HERE), 'data', 'samples')
    os.makedirs(out, exist_ok=True)
    lines = ['# Simulated sample frames', '', 'Ground truth (robot base frame, mm / deg). Brick 200 x 100 x 80 mm, table z = 300 mm.', '',
             '| file | flange pose at capture | brick top centres | yaw |', '|---|---|---|---|']
    for name, scene in SCENES.items():
        src = camera.SimSource(scene)
        src.scene['noise_mm'] = 1.5
        f = src.latest()
        path = os.path.join(out, name + '.npz')
        f.save_npz(path, f.meta['sim_flange_posx'])
        lines.append(f"| {name}.npz | {f.meta['sim_flange_posx']} | {f.meta['sim_truth_top_centres_base_mm']} | {f.meta['sim_truth_yaw_deg']} |")
        print('wrote', path)
    lines += ['', 'Camera mounting used: flange -> camera posx [0, -75, 60, 0, -90, 0] (same as config/calib_wrist.example.json).', '']
    with open(os.path.join(out, 'README.md'), 'w') as fh:
        fh.write('\n'.join(lines))


if __name__ == '__main__':
    main(sys.argv[1] if len(sys.argv) > 1 else None)
