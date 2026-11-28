#!/usr/bin/env python3
"""Teach the suction tool's centre point (TCP) on the real robot: where the midpoint between the
two cup faces is, which way the cups face, and the direction of the line through the cups.

Needs the control panel running and connected (./run.sh gui). You move the robot yourself
(jog on the panel or the pendant); this script only READS the robot pose when you press Enter.

    python3 teach_tcp.py                 # writes tcp.json
    python3 teach_tcp.py --samples 6

1. Pivot (position): mark a point on the table (a cross on tape). Jog until the midpoint between
   the two cup faces just touches the mark. Press Enter. Repeat from 4-6 clearly different
   wrist angles (tilt 20-30 deg each way, turn the cup line), always touching the same mark.
2. Flat (directions): jog until BOTH cups sit flat on the table and the line through the two
   cup centres runs along the base +X axis (use a ruler / tape line). Press Enter.

Then use it:  cfg = c2r.PickConfig.from_yaml(yaml, tcp_mm=json.load(open('tcp.json'))['tcp_mm'],
                                             ready_joints_deg=[...])
"""
import argparse
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import cam2robot as c2r  # noqa: E402


def read_pose(robot, what):
    input(f'\n{what}\n  ... press Enter when the robot is there (Ctrl+C to quit) ')
    s = robot.status()
    if s.get('state_name') != 'STANDBY':
        sys.exit(f'robot is {s.get("state_name")}, not standing still in STANDBY')
    p = [float(v) for v in s['posx']]
    print('  flange posx', [round(v, 2) for v in p])
    return p


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--samples', type=int, default=5)
    ap.add_argument('--cup-line-yaw', type=float, default=0.0,
                    help='base direction of the cup line in the flat pose, deg (0 = along +X)')
    ap.add_argument('--out', default='tcp.json')
    a = ap.parse_args()
    robot = c2r._robot_api()
    robot.quiet()

    F = [read_pose(robot, f'Pivot {i + 1}/{a.samples}: cup midpoint on the mark, NEW wrist angle')
         for i in range(a.samples)]
    p, mark, rms = c2r.calibrate_tcp_pivot(F)
    print(f'\nTCP in flange frame: {[round(v, 1) for v in p]} mm; mark at {[round(v, 1) for v in mark]} mm; '
          f'fit error {rms:.1f} mm')
    if rms > 3.0:
        print('  WARNING: fit error above 3 mm: the touches were not on the same point. Consider redoing.')

    flat = read_pose(robot, f'Flat: both cups flat on the table, cup line along yaw {a.cup_line_yaw:g} deg')
    tcp = c2r.tcp_from_flat(flat, p, a.cup_line_yaw)
    print(f'\ntcp_mm = {[round(v, 2) for v in tcp]}')
    with open(a.out, 'w') as f:
        json.dump({'tcp_mm': tcp, 'pivot_rms_mm': rms, 'pivot_samples': F, 'flat_pose': flat,
                   'cup_line_yaw_deg': a.cup_line_yaw}, f, indent=1)
    print(f'saved {a.out}')


if __name__ == '__main__':
    main()
