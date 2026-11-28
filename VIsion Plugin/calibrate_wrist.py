#!/usr/bin/env python3
"""Calibrate the wrist camera (O3R on the robot's wrist) with ONE brick. Real robot or simulator.

Needs the control panel running and connected (./run.sh gui), ifm3dpy for the camera, and the
taught tool point (tcp.json from teach_tcp.py) when the real two-cup bracket is on.

    python3 calibrate_wrist.py --port port2 --tcp tcp.json --ready 0,0,90,0,0,0

1. Put a brick flat on the pick table. Jog the robot until the tool point (the midpoint between
   the cups) touches the CENTRE of the brick's top face. Press Enter (the script reads the pose).
2. Jog the robot up, clear of the brick. Press Enter.
3. The robot moves by itself to 8 poses above the brick (cups down; heights 300 / 450 mm above
   the brick; checked against the workspace box), stops at each and takes a picture.
   You confirm before it moves. Keep a hand on the pendant's emergency stop.
4. It writes calib_wrist.json and prints the residual (should be a few mm).
"""
import argparse
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import cam2robot as c2r  # noqa: E402
import wrist  # noqa: E402

YAML = c2r.brick_task_yaml()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--ip', default=c2r.CAMERA_IP, help='VPU address (default $IFM3D_IP)')
    ap.add_argument('--port', default='port2', help='VPU port the wrist head is on')
    ap.add_argument('--tcp', help='tcp.json from teach_tcp.py (omit for the simulator tool)')
    ap.add_argument('--ready', help='ready joints, comma-separated deg (cups pointing down)')
    ap.add_argument('--speed-scale', type=float, default=0.2)
    ap.add_argument('--out', default='calib_wrist.json')
    a = ap.parse_args()

    over = {'speed_scale': a.speed_scale, 'brick_length_mm': 200, 'brick_width_mm': 100}
    if a.tcp:
        over['tcp_mm'] = json.load(open(a.tcp))['tcp_mm']
    if a.ready:
        over['ready_joints_deg'] = [float(v) for v in a.ready.split(',')]
    cfg = c2r.PickConfig.from_yaml(YAML, **over)
    robot = c2r._robot_api()
    robot.quiet()
    grab = wrist.o3r_grabber(a.ip, a.port)
    picker = c2r.Picker(cfg, c2r.Calibration('eye_in_hand', c2r.to_T()), robot)

    input('\n1. Jog the tool point onto the CENTRE of the brick top, then press Enter ')
    top = c2r.cup_point(robot.position(), cfg.tool_length_mm, cfg.tcp_mm)
    print('   brick top centre (base):', [round(v, 1) for v in top])
    input('2. Jog the robot up, clear of the brick, then press Enter ')
    poses = wrist.auto_calibration_poses(cfg, top)
    print('3. The robot will visit these tool points (mm, yaw deg):')
    for p, y in poses:
        print('   ', [round(v) for v in p], round(y))
    if input('   Move now? [y/N] ').strip().lower() != 'y':
        sys.exit('stopped, nothing moved')
    cal, rec = wrist.calibrate_wrist(picker, grab, top, poses)
    cal.save(a.out)
    rec.save_samples(os.path.splitext(a.out)[0] + '_samples.json')
    print(f'\nsaved {a.out}: {cal}')
    if cal.residual_mm > 5:
        print('WARNING: residual above 5 mm. Check the brick did not move and the tool point is right.')


if __name__ == '__main__':
    try:
        main()
    except c2r.Unsafe as e:
        sys.exit(f'NOT MOVING: {e.reason}')
