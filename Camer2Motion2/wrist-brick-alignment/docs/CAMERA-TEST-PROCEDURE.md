# Physical O3R222 test procedure

Goal: check the app on the real camera, step by step. **The robot is never commanded by this app.** For steps that need the arm in a pose, jog it with the pendant or the control panel, then keep it still.

## 0. Setup (once)

1. Connect the Ubuntu laptop to the VPU network. The app is configured for `169.254.139.12`. Check that this address is reachable from Ubuntu with `ping 169.254.139.12`. If the VPU has been reset to its factory address of `192.168.0.69`, give the laptop an address such as `192.168.0.10/24` on that interface and start the app with `./run.sh live 192.168.0.69 port4`.
2. Confirm `port4` is the wrist depth stream in ifm Vision Assistant. The wrist RGB stream uses `port2`. The fixed monitoring streams use `port1` for depth and `port3` for RGB.
3. Check that the head is in `RUN` state (Vision Assistant, or `ifm3d dump | grep state`).
4. Note the port's `extrinsicHeadToUser`. **Don't change it after calibrating.**
5. `./run.sh live <IP> <port>`. On the first run this installs `ifm3dpy`. If pip finds no wheel for your Python, create the venv with a Python version that ifm supports (`PYTHON=python3.10 ./run.sh live`) after deleting `.venv/`.

## 1. Camera and stream (no robot needed)

| # | Do | Expect |
|---|---|---|
| 1.1 | Open http://localhost:8090 | Header badge **LIVE CAMERA**, status *connected*, head state RUN, frames counting, fps > 0 |
| 1.2 | Switch between amplitude and depth | Both update. Near objects are bright or red in the depth view |
| 1.3 | Unplug the camera or VPU network for 5 s, then plug it back in | Status changes to *not connected* or *waiting for frames*, then recovers. If it doesn't recover, press **Switch** to reconnect and note that it didn't |
| 1.4 | Capture | Captured frame shows the LIVE CAMERA badge, frame number, valid-depth % (expect > 80 % on a matt table) |
| 1.5 | Save frame (.npz) | File appears in `data/captures/`. `./run.sh replay data/captures` shows the same image under **RECORDED FRAME** |

## 2. Detection (arm still, camera pointing down at the table, 300–600 mm above it)

| # | Scene | Expect |
|---|---|---|
| 2.1 | One brick, fully in view | 1 candidate, **ok**, size within ±10 mm of 200 × 100, height 80 ± 5 mm, tilt < 3° |
| 2.2 | Same brick turned 0°, 30°, 60°, 90° | The yaw in the result follows the turn, within ±2° |
| 2.3 | Two bricks with a gap of 5 cm or more | 2 candidates, both ok. Clicking selects each one |
| 2.4 | Two bricks touching | Flagged *size* (larger than one brick). Not ok |
| 2.5 | Brick partly outside the image | Flagged *incomplete*. Not ok |
| 2.6 | Brick resting on a 10–15 mm block on one side | Flagged *tilt* (≈ the real angle) |
| 2.7 | Empty table | No candidates. Message: *no brick top face found* |
| 2.8 | Shiny / dark brick, or sunlight | Note the valid-depth %, *insufficient depth* or *unclear edges* flags |

Save a frame for every scene. Together they become the recorded test set.

## 3. Coordinates and correction (needs the wrist calibration and the TCP)

Before you start: `config/calib_wrist.json` (from `calibrate_wrist.py`, with the residual) and `config/tcp.json` (from `teach_tcp.py`), then **Reload config files**. The page must not show EXAMPLE.

| # | Do | Expect |
|---|---|---|
| 3.1 | Without entering a pose: Capture → Detect → Calculate | **Refused**: no robot flange pose |
| 3.2 | Rename `calib_wrist.json` for a moment, then Reload and Calculate | **Refused**: calibration not found. Put it back afterwards |
| 3.3 | Place a brick. Jog the TCP onto its top centre with the cups along the long side, and write down the TCP pose (the reference). Lift straight up 200 mm, keep still, read the flange posx, Capture, enter that posx, then Detect and Calculate | *brick top (base)* within **±5 mm** of the reference in x and y, z within ±5 mm. *approach along normal* ≈ 200 mm. *sideways offset* < 5 mm. Rotation < 3° |
| 3.4 | Repeat 3.3 with the arm shifted 30 mm sideways and turned 15° | Sideways offset ≈ 30 mm, rotation about tool z ≈ 15° (sign in the tool frame), brick position unchanged within ±5 mm |
| 3.5 | Repeat 3.3 from 3 different heights / wrist angles | Brick base position agrees within ±5 mm across all of them. If not, the calibration (or `extrinsicHeadToUser`) is off |
| 3.6 | Download JSON | Holds the source label LIVE CAMERA, the capture id and time, the camera frame and units, `extrinsicHeadToUser`, the calibration file and residual, the pose used, `motion_command_sent: false` |

Record each result (JSON plus the saved .npz) in a folder named with the date. Report the 3.3–3.5 errors in mm and degrees.
