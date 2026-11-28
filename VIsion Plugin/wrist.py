#!/usr/bin/env python3
"""Wrist camera (O3R on the robot's wrist, eye-in-hand): look, find the brick, move to it.

    import cam2robot as c2r, wrist
    cfg   = c2r.PickConfig.from_yaml(yaml, tcp_mm=..., ready_joints_deg=..., brick_length_mm=200, brick_width_mm=100)
    calib = c2r.Calibration.load('calib_wrist.json')           # mount='eye_in_hand'
    wp = wrist.WristPicker(cfg, calib, wrist.o3r_grabber(port='port2')          # IP from $IFM3D_IP)
    det = wp.find_brick()          # 1. look from the scan pose, 2. look again from above the brick
    wp.go_to_brick(base_T_obj=det.base_T_obj)   # 3. hover over it and stop
    wp.pick(); wp.drop()

How it works: every picture is taken while the robot stands still, and the flange pose at that
moment is stored with it. brick_in_base = flange_pose @ T_flange_cam @ brick_in_camera.
"""
import math
import time

import numpy as np

import cam2robot as c2r
import o3r


def o3r_grabber(ip=None, port='port2'):
    """A grab() function for a real O3R head: returns (xyz, confidence)."""
    return lambda: o3r.grab_cloud(ip, port)


def sim_grabber(robot, T_flange_cam, brick_xy, brick_yaw=0.0, fov=o3r.FOV['O3R225'], table_z=300.0,
                size=(200.0, 100.0, 80.0)):
    """A grab() function for the simulator: renders what a wrist camera would see from the
    robot's CURRENT flange pose (brick pose known only to this fake camera)."""
    def grab():
        T_bc = c2r.as_T(robot.position()) @ np.asarray(T_flange_cam)
        return o3r.synthetic_cloud(T_bc, brick_xy, brick_yaw, size=size, table_z=table_z, fov=fov)
    return grab


class WristPicker(c2r.Picker):
    """Picker for a camera on the wrist. Adds scan poses and look()."""

    def __init__(self, cfg, calib, grab, robot=None, log=print, scan_height_mm=450.0, refine_height_mm=300.0,
                 max_correction_mm=40.0, settle_s=0.4):
        if calib.mount != 'eye_in_hand':
            raise ValueError('WristPicker needs an eye_in_hand calibration')
        super().__init__(cfg, calib, robot, log)
        self.grab = grab
        self.scan_height_mm = scan_height_mm        # TCP height above the brick top when scanning
        self.refine_height_mm = refine_height_mm    # TCP height above the brick top for the 2nd look
        self.max_correction_mm = max_correction_mm  # 2nd look may move the brick at most this much
        self.settle_s = settle_s

    def scan_xyz(self):
        c = self.cfg
        return [c.pick_xy_mm[0], c.pick_xy_mm[1], c.pick_surface_z_mm + c.brick_height_mm + self.scan_height_mm]

    def look(self, tcp_xyz=None, yaw_deg=None):
        """Move the TCP to tcp_xyz (default: the scan pose over the pick table) with the cups
        down, stand still, take a picture, return the brick Detection in the base frame."""
        c = self.cfg
        s = max(0.01, min(1.0, float(c.speed_scale), float(c.max_speed_scale)))
        self.move_cup_to(tcp_xyz or self.scan_xyz(), yaw_deg, vel=c.linear_vel_mm_s * s)
        time.sleep(self.settle_s)
        st = self.robot.status()
        if st.get('state_name') != 'STANDBY':
            raise c2r.Unsafe([f'robot is {st.get("state_name")} at picture time; it must stand still'])
        flange = [float(v) for v in st['posx']]
        xyz, conf = self.grab()
        det = o3r.find_brick(xyz, c, self.calib, flange_posx=flange, confidence=conf)
        self.log(f'[wrist] look from flange {[round(v, 1) for v in flange]}: {det}')
        return det

    def find_brick(self, refine=True):
        """Look from the scan pose, then (refine=True) again from straight above the brick,
        closer, which is more accurate. The two looks must agree within max_correction_mm."""
        det = self.look()
        if not refine:
            return det
        p = det.point
        yaw = math.degrees(math.atan2(det.T[1, 0], det.T[0, 0]))
        cands = [yaw + k * 180.0 for k in range(-3, 4)]
        yaw = min(cands, key=lambda v: abs(v - self.cfg.tool_yaw_deg))
        det2 = self.look([p[0], p[1], self.cfg.pick_surface_z_mm + self.cfg.brick_height_mm + self.refine_height_mm], yaw)
        d = math.dist(det.point[:2], det2.point[:2])
        if d > self.max_correction_mm:
            raise c2r.Unsafe([f'the two looks disagree by {d:.0f} mm (limit {self.max_correction_mm:g}): '
                              'check the wrist calibration or for a second brick'])
        self.log(f'[wrist] second look moved the brick estimate by {d:.1f} mm')
        return det2

    def find_and_hover(self, refine=True):
        """find_brick(), then go_to_brick(): ends hovering approach_mm above the brick."""
        det = self.find_brick(refine)
        return self.go_to_brick(base_T_obj=det.base_T_obj)


def auto_calibration_poses(cfg, brick_top_xyz, n=8, heights=(250.0, 400.0), radius=80.0, yaws=(-30.0, 0.0, 30.0)):
    """TCP poses (xyz, yaw) around one brick for the wrist calibration: different heights,
    offsets and yaws, all with the cups pointing down."""
    out = []
    for i in range(n):
        a = 2 * math.pi * i / n
        h = heights[i % len(heights)]
        out.append(([brick_top_xyz[0] + radius * math.cos(a), brick_top_xyz[1] + radius * math.sin(a),
                     brick_top_xyz[2] + h], yaws[i % len(yaws)] + cfg.tool_yaw_deg))
    return out


def calibrate_wrist(picker, grab, brick_top_xyz, poses=None, log=print):
    """Wrist calibration with ONE brick, robot moving itself (point method, eye-in-hand).

    brick_top_xyz: the brick's top centre in the base frame. Get it by jogging the TCP onto it
    and reading c2r.cup_point(robot.position(), tcp_mm=cfg.tcp_mm), then lift the robot clear.
    At each pose the robot stops, the camera finds the brick (no calibration needed for that),
    and the (camera point, base point, flange pose) sample is stored. Returns (Calibration, Recorder).
    """
    rec = c2r.Recorder('eye_in_hand', picker.robot, tcp_mm=picker.cfg.tcp_mm)
    s = max(0.01, min(1.0, float(picker.cfg.speed_scale), float(picker.cfg.max_speed_scale)))
    for i, (xyz, yaw) in enumerate(poses or auto_calibration_poses(picker.cfg, brick_top_xyz)):
        try:
            picker.move_cup_to(xyz, yaw, vel=picker.cfg.linear_vel_mm_s * s)
        except Exception as e:  # noqa: BLE001  (Unsafe, or m1013_api Blocked / Failed / Timeout)
            st = picker.robot.status()
            if st.get('state_name') != 'STANDBY':
                raise c2r.Unsafe([f'pose {i + 1}: move failed ({e}) and the robot is {st.get("state_name")}: '
                                  'stopping the calibration'])
            log(f'[calib] pose {i + 1}: could not get there ({e}); skipped')
            continue
        time.sleep(0.4)
        flange = rec._still_pose()
        xyz_img, conf = grab()
        try:
            det = o3r.find_brick_cam(xyz_img, picker.cfg, confidence=conf)
        except o3r.NotFound as e:
            log(f'[calib] pose {i + 1}: brick not seen ({e}); skipped')
            continue
        rec.add_point(det.point, base_xyz=brick_top_xyz, flange_posx=flange)
        log(f'[calib] pose {i + 1}: brick at {[round(v, 1) for v in det.point]} mm in the camera frame')
    if len(rec.cam_pts) < 4:
        raise c2r.Unsafe([f'only {len(rec.cam_pts)} usable pictures (need >= 4)'])
    cal = rec.solve()
    cal.note = f'wrist point calibration, brick at {brick_top_xyz}'
    log(f'[calib] {cal}')
    return cal, rec
