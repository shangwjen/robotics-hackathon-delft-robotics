# Camera to robot: cam2robot (Python)

`VIsion Plugin/` turns a brick seen by an ifm O3R camera (O3R222 / O3R225 on the OVP VPU) into checked M1013 moves. It sits on top of the M1013 function API (`m1013_api`, see `doosan/docs/FUNCTION-API.md`), so every move also goes through the control panel's own guards.

Camera-only checks and the bench test plan are in `brick-vision/Cameratests/`.

**Where it looks for things.** All of these can be overridden with environment variables:

| What | Default | Override |
|---|---|---|
| `m1013_api.py` (robot) | `doosan/ros2_ws/tools/robot_gui/`, then `../Individual/ros2_ws/tools/robot_gui/` | `M1013_API_DIR` |
| `brick_task.yaml` | `doosan/ros2_ws/src/m1013_brick/config/` | `BRICK_TASK_YAML` |
| Camera (VPU) address | `192.168.0.69` | `IFM3D_IP`, the same setting as brick-vision; currently `169.254.139.12` |

The math, calibration and tests need only numpy. A robot connection is needed only for moves.

| File | What it is |
|---|---|
| `cam2robot.py` | transform math, calibration (fixed camera and camera on the wrist), pick planning with safety checks, moves |
| `wrist.py` | wrist camera: look from a scan pose, look again closer, hover; one-brick auto calibration |
| `calibrate_wrist.py` | wrist camera calibration on the robot (you touch the brick once, the robot does the rest) |
| `o3r.py` | O3R225 point cloud to brick pose (table plane, brick top face, yaw); `grab_cloud()` reads a frame with `ifm3dpy` |
| `teach_tcp.py` | teach the suction tool's centre point on the real robot (pivot + flat) |
| `test_cam2robot.py` | offline tests (no robot, no camera): `python3 test_cam2robot.py` |
| `sim_demo.py` | full run in the simulator with a simulated O3R225 cloud |

Only `numpy` is needed. `ifm3dpy` is needed only on the machine that reads the camera.

## The short version

```python
import cam2robot as c2r, o3r

cfg   = c2r.PickConfig.from_yaml(c2r.brick_task_yaml(),
                                 brick_length_mm=200, brick_width_mm=100)
calib = c2r.Calibration.load('calib.json')
picker = c2r.Picker(cfg, calib)                      # uses m1013_api (the panel) by default

xyz, conf = o3r.grab_cloud(port='port2')            # one O3R frame (IP from $IFM3D_IP)
det = o3r.find_brick(xyz, cfg, calib, confidence=conf)
print(det)                                           # where, size, tilt

picker.go_to_brick(base_T_obj=det.base_T_obj)        # 1. hover 100 mm above the brick, stop
picker.pick()                                        # 2. down, suction on, lift
picker.drop()                                        # 3. to drop_xy, release, retreat
```

`go_to_brick()` checks the **whole** plan (pick and drop) before the first move. You give a target position and the robot controller works out the joint angles (straight-line `movel`), so you never set joints yourself. `pick()` and `drop()` refuse if the robot is no longer where the previous step left it, for example after a jog or a protective stop.

`picker.pick_and_drop(base_T_obj=...)` does all three. `PickConfig(dry_run=True)` prints the plan and moves nothing.

## Frames and units

- Inside the library everything is **mm and degrees**. A robot pose is Doosan `posx` `[x, y, z, A, B, C]` with ZYZ Euler angles, the same as the panel.
- The O3R gives metres; `o3r` converts. For other detectors use `c2r.pose(t, quat=...)` or `c2r.pose(t, rvec=...)` (OpenCV), `unit='m'` by default.
- `posx` is the flange. The library plans for the **tool centre point (TCP)**: the cup face, or the midpoint between the two cup faces. `tcp_mm` says where the TCP is on the flange (see [The suction tool](#the-suction-tool-tcp)). The cups always point straight down.

## Camera mounting

Both are supported. Choose with `mount=`:

| | `mount='fixed'` (camera on a stand) | `mount='eye_in_hand'` (camera on the wrist) |
|---|---|---|
| calibration gives | `T_base_cam` | `T_flange_cam` |
| brick in base | `T_base_cam @ T_cam_brick` | `posx_at_capture @ T_flange_cam @ T_cam_brick` |
| at capture time | anything | the robot must stand still; pass `flange_posx=` or it reads the pose now |

The O3R outputs the cloud in its "user" frame, which its `extrinsicHeadToUser` setting can change. The calibration absorbs whatever that is, so **set it once, calibrate, then leave it alone**.

## Calibration

### Point method (recommended for the O3R)

No board is needed, only the brick. Do this 6 to 10 times with the brick at different places and yaws across the pick table:

1. Put the brick down. Read a frame: `det = o3r.find_brick_cam(xyz, cfg, confidence=conf)`. This finds the table plane itself and needs no calibration. Note `det.point`, the brick top centre in the camera frame.
2. Get the same point in the robot frame. Either jog the cup until it touches the middle of the brick top (then `rec.add_point(det.point)` takes the cup position), or let the robot place the brick at a known spot.

```python
rec = c2r.Recorder('fixed')                   # or 'eye_in_hand'
rec.add_point(det.point)                      # base point = where the cup face is now
...                                           # 6+ samples
calib = rec.solve(); print(calib)             # residual_mm should be a few mm
calib.save('calib.json'); rec.save_samples('samples.json')
```

With the camera on the wrist, take each picture from a different robot pose (`Recorder('eye_in_hand')` stores the pose with each sample). The point can stay the same.

Check it on one or two samples you did **not** use: `c2r.point_errors(calib, cams, bases)`.

### Hand-eye with a target

If you have a board whose pose the camera can measure, use `rec.add_target(T_cam_target)` at 8 to 15 robot poses with large rotations (30 degrees or more, about different axes). `rec.solve()` uses Park and Martin's AX = XB solution. The O3R225's 224 x 172 amplitude image is low resolution for boards, so the point method is usually better with this camera.

### Manual

`c2r.Calibration.manual('fixed', posx=[550, -650, 1300, 90, 60, 0])` is for a camera position you measured by hand. It is fine for a first look, but not for picking.

## Camera checks (no robot)

These are in `brick-vision/Cameratests/`: `camera_check.py` and the bench test plan `CAMERA-BENCH-TESTS.md`. Run them before the camera goes on the robot.

## Wrist camera (start here)

The camera is on the wrist (eye-in-hand). Every picture is taken while the robot stands still, and the flange pose at that moment is stored with it:

`brick in base = flange pose at the picture @ T_flange_cam (calibration) @ brick in camera`

```python
import cam2robot as c2r, wrist, json
cfg = c2r.PickConfig.from_yaml(c2r.brick_task_yaml(), tcp_mm=json.load(open('tcp.json'))['tcp_mm'],
                               ready_joints_deg=[...], brick_length_mm=200, brick_width_mm=100,
                               speed_scale=0.2)
calib = c2r.Calibration.load('calib_wrist.json')
wp = wrist.WristPicker(cfg, calib, wrist.o3r_grabber(port='port2'))

wp.find_and_hover()      # look from the scan pose, look again closer, hover 100 mm above the brick
wp.pick()                # down, suction on, lift
wp.drop()
```

`find_brick()` looks twice:
1. **Scan pose:** the tool point 450 mm above where a brick top would be, over `pick_xy`. The camera sees the whole pick table.
2. **Second look:** 300 mm above the brick it just found, straight above it. This is closer, so it is more accurate.

The two looks must agree within 40 mm (`max_correction_mm`), otherwise it stops.

**Calibration check on every picture:** the table seen through the calibration must be level within 3° and at its configured height within 15 mm. A rotation error in the calibration makes the table look tilted, so the robot refuses (`o3r.NotFound`) instead of moving to a wrong place.

**Calibrating the wrist camera** (`calibrate_wrist.py`) needs one brick:
1. Jog the tool point onto the centre of the brick's top. The script reads that position.
2. Jog clear.
3. After you confirm, the robot visits 8 poses above the brick at 2 heights, with 3 yaws and offsets around it. It takes a picture at each and solves the camera mount.

The residual should be a few mm. Calibrate after the tool point (`teach_tcp.py`), because the brick position is read through it.

**Which camera on the wrist:** both work, and the code only needs the calibration. Check the field of view on the head's label or datasheet; the code assumes O3R225 is 60° × 45° and O3R222 is 105° × 78°. From 450 mm above the brick a 60° camera sees about 0.6 × 0.45 m of table, which is enough. The wide one sees more of the table, which helps if bricks can be anywhere, at the cost of fewer points on the brick.

## The suction tool (TCP)

The real tool is an angle bracket on the flange with **two cups in a row**. The cups point *sideways* from the flange axis, so the flange is horizontal while the cups face down. The simulator's tool is one cup 150 mm straight out from the flange; that is the default when `tcp_mm` is not set.

The library aligns three things:

1. **Brick pose** (camera + calibration): the centre of the brick's top face and the direction of its long side.
2. **TCP** (`tcp_mm`, flange to TCP as `[x, y, z, A, B, C]`): TCP z points out of the cups, TCP x runs along the line through the cups.
3. **Robot**: its flange pose.

For a pick it puts the TCP on the brick's top centre, with the cups facing straight down and the cup line along the brick's long side. The brick and the two cups are symmetric, so it uses the nearer of the two yaws.

Teach the TCP once on the real robot with `teach_tcp.py`. You jog the robot; the script only reads poses.

- **Pivot:** touch one marked point with the cup midpoint from 4 to 6 different wrist angles. This gives the TCP position. The fit error should be under 3 mm.
- **Flat:** set both cups flat on the table with the cup line along base +X. This gives the directions.

```python
tcp = json.load(open('tcp.json'))['tcp_mm']
cfg = c2r.PickConfig.from_yaml(c2r.brick_task_yaml(), tcp_mm=tcp, ready_joints_deg=[...])   # joints where the cups point down
```

`ready_joints_deg` is where the robot goes first when it starts outside the box or with the cups not facing down. With the bracket, home (`[0, 0, 90, 0, 90, 0]`) points the cups sideways. Jog to a pose above the pick table with the cups down and use its joints; `go_to_brick()` refuses if the ready pose doesn't point the cups down.

**Checking the alignment before trusting it:**

- `go_to_brick()` stops 100 mm above the brick. Look from the side and from the front: both cups should be over the brick's centre line.
- `picker.move_cup_to([x, y, z])` puts the TCP exactly on a point, so you can check it against a mark.
- The last 100 mm down and the first lift are slow (`touch_vel_mm_s`).
- With 100 mm-wide bricks the margin is roughly ±20 mm sideways and ±10° of yaw.

## Safety checks (cam2robot's own, before anything moves)

All of these raise `c2r.Unsafe` with every reason listed, and **nothing moves**:

- The camera pose or brick pose is not a valid rigid transform (NaN, bad rotation).
- The brick is tilted more than `max_tilt_deg` (15), because suction needs a flat top.
- Brick height: with `z_source='table'` (default) the cup goes to the known table height plus the brick height, and the camera's z must agree within `z_tolerance_mm` (40). A larger difference means a bad calibration. With `'camera'` the camera z is used, but never below the table.
- The brick must be within `pick_region_mm` (300) of `pick_xy_mm`.
- Every planned flange point must be inside the workspace box (`ws_min_mm`/`ws_max_mm`), at least `min_radius_mm` (250) from the base axis, and within `max_reach_mm` (1200 of the M1013's 1300). The cups must never go below the table, and the flange must stay at least 20 mm above it.
- Tool rotation is at most `max_yaw_change_deg` (120). The brick and the cups are symmetric, so the nearer of the two yaws is used.
- If the robot starts outside the box or with the cups not facing down, it first does a joint move to `ready_joints_deg`. It stops if the cups still don't face down after that move.
- After each move it waits until the robot reports that it has arrived before sending the next command or switching the vacuum.
- The last 100 mm down to the brick and the first lift are slow (`touch_vel_mm_s`, 40).
- Long moves are split into the panel's step size (`limits()`; 150 mm on the real robot), so they are not refused.
- O3R: no brick-sized blob, or a blob of the wrong size (`brick_length_mm` / `brick_width_mm`), raises `o3r.NotFound` instead of guessing.

After that the panel's guards still apply: STANDBY only, speed limits, box, step cap, and auto-stop. If a move fails halfway, the vacuum is left as it is so a held brick does not fall.

## Simulator

```bash
./run.sh gui                                  # then Connect sim in the browser
cd "VIsion Plugin"
python3 sim_demo.py --dry-run                 # plan only
python3 sim_demo.py --hover-only              # find brick, hover above it
python3 sim_demo.py                           # hover, pick, drop
python3 sim_demo.py --wrist --calibrate       # wrist camera: robot calibrates it on the brick, then picks
python3 sim_demo.py --wrist --camera O3R222   # wrist camera, wide field of view
```

`sim_demo.py` refuses to run unless the panel is connected to the simulator.
