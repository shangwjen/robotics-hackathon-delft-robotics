#!/usr/bin/env python3
"""Offline tests for camera_check.py (no camera, no robot).

    python3 test_camera_check.py
"""
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import camera_check  # noqa: E402  (also puts the vision plugin on sys.path)
import cam2robot as c2r  # noqa: E402
import o3r  # noqa: E402


def test_camera_check_selftest_and_replay(tmp='/tmp/c2r_frames.npz'):
    assert camera_check.main(['--selftest', '--frames', '3']) == 0
    cfg = c2r.PickConfig(brick_length_mm=200, brick_width_mm=100)
    frames = camera_check.selftest_frames(2, cfg, o3r.FOV['O3R222'])
    np.savez_compressed(tmp, n=2, **{f'xyz{i}': f[0] for i, f in enumerate(frames)},
                        **{f'conf{i}': f[1] for i, f in enumerate(frames)})
    assert camera_check.main(['--replay', tmp]) == 0


def test_camera_check_fails_without_brick_or_network(tmp='/tmp/c2r_empty.npz'):
    T = c2r.to_T(c2r.rot_z(90) @ c2r.rot_y(70), [550.0, -500.0, 1150.0])
    xyz, conf = o3r.synthetic_cloud(T, (5000, 5000), 0)          # brick far out of view
    np.savez_compressed(tmp, n=1, xyz0=xyz, conf0=conf)
    assert camera_check.main(['--replay', tmp]) == 1
    real = camera_check.tcp_open
    camera_check.tcp_open = lambda ip, port, timeout=2.0: (False, 'timed out')
    try:
        assert camera_check.main(['--ip', '192.0.2.1']) == 1
        assert camera_check.RESULTS[0][1] == 'network'
    finally:
        camera_check.tcp_open = real



def test_camera_check_reads_brick_vision_captures(tmp='/tmp/c2r_bv'):
    os.makedirs(tmp, exist_ok=True)
    cfg = c2r.PickConfig(brick_length_mm=200, brick_width_mm=100)
    for i, (xyz, conf) in enumerate(camera_check.selftest_frames(3, cfg, o3r.FOV['O3R225'])):
        np.savez_compressed(os.path.join(tmp, f'2026-port2-{i:04d}.npz'), xyz=xyz, confidence=conf,
                            distance=np.zeros(1), amplitude=np.zeros(1))
    assert camera_check.main(['--replay', tmp]) == 0


if __name__ == '__main__':
    fails = 0
    for name, fn in list(globals().items()):
        if name.startswith('test_') and callable(fn):
            try:
                fn()
                print(f'ok    {name}')
            except Exception as e:  # noqa: BLE001
                fails += 1
                print(f'FAIL  {name}: {type(e).__name__}: {e}')
    print('all passed' if not fails else f'{fails} failed')
    sys.exit(1 if fails else 0)
