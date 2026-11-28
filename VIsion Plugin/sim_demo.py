#!/usr/bin/env python3
"""Camera -> robot demo in the SIMULATOR, with a simulated O3R cloud.

Needs the control panel running with the simulator (./run.sh gui, then Connect sim), and numpy.

    python3 sim_demo.py --wrist --calibrate     # wrist camera: robot calibrates it on the brick, then picks
    python3 sim_demo.py --wrist                 # wrist camera with its (known) mount: look, look closer, pick
    python3 sim_demo.py --wrist --hover-only    # ... stop hovering above the brick
    python3 sim_demo.py                         # fixed camera beside the table
    python3 sim_demo.py --dry-run               # print the plan, move nothing (fixed camera)
    --camera O3R222|O3R225                      # field of view of the simulated camera

The "camera" is a ray-cast cloud of the brick where the simulator's brick lies (pick_xy). The
simulator only has the brick; it does not render the camera itself.
"""
import argparse
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import cam2robot as c2r  # noqa: E402
import o3r  # noqa: E402
import wrist  # noqa: E402

YAML = c2r.brick_task_yaml()
# simulated wrist mount: camera 70 mm beside the flange axis, 50 mm out, looking along the tool
SIM_T_FLANGE_CAM = c2r.to_T(c2r.rot_y(-90), [70.0, 0.0, 50.0])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--wrist', action='store_true', help='camera on the wrist (default: fixed camera)')
    ap.add_argument('--calibrate', action='store_true', help='wrist: calibrate the camera on the brick first')
    ap.add_argument('--camera', default='O3R225', choices=sorted(o3r.FOV))
    ap.add_argument('--hover-only', action='store_true')
    ap.add_argument('--dry-run', action='store_true')
    ap.add_argument('--yaw', type=float, default=0.0, help='brick yaw in the fake camera image (deg)')
    a = ap.parse_args()

    robot = c2r._robot_api()
    cfg = c2r.PickConfig.from_yaml(YAML, dry_run=a.dry_run, brick_length_mm=200, brick_width_mm=100)
    s = robot.status()
    if s.get('target') != 'sim' or not s.get('connected'):
        sys.exit(f'refusing: this demo is for the simulator only (panel says target={s.get("target")}, '
                 f'connected={s.get("connected")})')
    robot.wait_until_ready()
    brick_xy, fov = cfg.pick_xy_mm, o3r.FOV[a.camera]
    size = (200.0, 100.0, cfg.brick_height_mm)

    if a.wrist:
        grab = wrist.sim_grabber(robot, SIM_T_FLANGE_CAM, brick_xy, a.yaw, fov=fov,
                                 table_z=cfg.pick_surface_z_mm, size=size)
        calib = c2r.Calibration('eye_in_hand', SIM_T_FLANGE_CAM, note='simulated wrist mount')
        picker = wrist.WristPicker(cfg, calib, grab, robot)
        if a.calibrate:
            top = [brick_xy[0], brick_xy[1], cfg.pick_surface_z_mm + cfg.brick_height_mm]
            calib, rec = wrist.calibrate_wrist(picker, grab, top)
            calib.save(os.path.join(HERE, 'calib_wrist_sim.json'))
            e_mm = float(((calib.T - SIM_T_FLANGE_CAM)[:3, 3] ** 2).sum() ** 0.5)
            print(f'Calibrated: {calib}\n  (true mount differs by {e_mm:.1f} mm, '
                  f'{c2r.angle_between(calib.T[:3, :3], SIM_T_FLANGE_CAM[:3, :3]):.2f} deg)')
            picker = wrist.WristPicker(cfg, calib, grab, robot)
        picker.find_and_hover()
    else:
        T_base_cam = c2r.to_T(c2r.rot_z(90) @ c2r.rot_y(60), [brick_xy[0], brick_xy[1] - 300, 1300])
        calib = c2r.Calibration.manual('fixed', T=T_base_cam, note='simulated camera')
        xyz, conf = o3r.synthetic_cloud(T_base_cam, brick_xy, a.yaw, size=size,
                                        table_z=cfg.pick_surface_z_mm, fov=fov)
        det = o3r.find_brick(xyz, cfg, calib, confidence=conf)
        print('Detected:', det)
        picker = c2r.Picker(cfg, calib, robot)
        picker.go_to_brick(base_T_obj=det.base_T_obj)

    print('Hovering over the brick at', [round(v, 1) for v in robot.position()])
    if a.hover_only:
        return
    picker.pick()
    picker.drop()
    print('Done: brick dropped at', cfg.drop_xy_mm)


if __name__ == '__main__':
    try:
        main()
    except (c2r.Unsafe, o3r.NotFound) as e:
        sys.exit(f'NOT MOVING: {getattr(e, "reason", e)}')
