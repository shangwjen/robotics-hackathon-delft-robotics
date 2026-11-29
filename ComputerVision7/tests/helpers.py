import json
import math
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from wba import camera, config, transforms as tf  # noqa: E402

SETTINGS = config.load_settings(os.path.join(ROOT, 'config', 'does-not-exist.json'))   # defaults only
T_FLANGE_CAM_POSX = camera.DEFAULT_SIM['T_flange_cam_posx']


def sim_frame(scene=None, seed=0):
    src = camera.SimSource(scene)
    T_bc, poses = src.truth()
    xyz, amp, conf = camera.render(T_bc, poses, src.scene['table_z'], 'O3R222', src.scene['noise_mm'], seed=seed)
    return xyz, amp, conf, src.scene, poses


def calib(posx=None, residual=0.8, example=False):
    T = tf.posx_to_T(posx or T_FLANGE_CAM_POSX)
    return {'T_flange_cam': T, 'info': {'file': 'test', 'mount': 'eye_in_hand', 'method': 'test',
                                        'residual_mm': residual, 'example': example, 'posx': posx or T_FLANGE_CAM_POSX}}


def tcp(z=150.0, example=False):
    return {'T_flange_tcp': tf.to_T(None, [0, 0, z]), 'info': {'file': 'test', 'example': example, 'posx': [0, 0, z, 0, 0, 0]}}


def yaw_err(a, b):
    """difference of two yaw angles modulo 180"""
    return abs((a - b + 90.0) % 180.0 - 90.0)


def write_json(path, d):
    with open(path, 'w') as f:
        json.dump(d, f)
    return path
