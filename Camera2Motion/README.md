# Camera2Motion

A standalone browser application for **stationary, wrist-camera brick inspection**. It connects to an ifm O3R 3D head or replays a frame, proposes brick top faces using OpenCV and XYZ data, and calculates a geometric TCP alignment proposal when explicit calibration and a matching robot pose are supplied. It never connects to the robot or sends motion commands.

## Ubuntu setup

Install Python 3.10–3.13 with venv and pip, and obtain this complete `Camera2Motion` folder. For live O3R capture, the ifm3dpy SDK must support your Linux architecture and Python version. Internet is needed for the first dependency installation.

```bash
sudo apt update
sudo apt install python3 python3-venv python3-pip
cd /path/to/robotics-hackathon-delft-robotics/Camera2Motion
./start.sh
```

Replace `/path/to/` with your actual checkout location. The launcher creates `.venv` and installs NumPy, OpenCV, and ifm3dpy. Open **http://127.0.0.1:8092** on the machine running the app. With WSL, try **http://localhost:8092** in the Windows browser. Leave the terminal open; Ctrl+C stops the server.

For an offline-only setup on a machine where the ifm SDK is unavailable:

```bash
CAMERA2MOTION_REQUIREMENTS=requirements-offline.txt ./start.sh
```

This supports simulated and replay modes only. No OpenAI key or npm is needed.

## Guided workflow

1. Choose **Simulated**, **Live O3R**, or **Replay .npz** and click **Apply source**. Synthetic data is an artificial test scene, not a camera result. For live mode, enter the VPU IP and physical head port; the head must be in RUN state. The camera must remain still during capture. Avoid opening another stream for the same camera head simultaneously.
2. Click **Capture frame**, then **Detect bricks**. Enter measured length and width in millimetres. Review the outlines and select a candidate. OpenCV uses amplitude edges, aligned XYZ points and confidence flags; closely packed or partially hidden bricks may not be identified correctly.
3. To calculate a correction, supply the four **4×4 homogeneous transforms**, in metres, and both frame identifiers. `A_T_B` maps coordinates from frame B to frame A:
   - `flange_T_camera`: measured wrist-camera calibration for the **actual O3R output/user frame**.
   - `flange_T_tcp`: measured flange-to-suction-tool TCP transform.
   - `base_T_flange`: robot flange pose at capture.
   - `brick_T_tcp_target`: explicitly determined desired suction TCP pose relative to the brick; this app does not infer tool geometry.
4. Enter the robot pose timestamp as Unix seconds in the same clock as the image and attest the robot was stationary. The code rejects timestamp differences over 0.1 s and mismatched frame names. The image timestamp is the **host receipt time**, not a hardware-synchronized exposure timestamp; stationary state and time synchronization are not verified by this application. For real hardware use, a verified timestamped pose acquisition mechanism must be integrated before relying on a proposal.
5. Click **Calculate correction**. The result contains base-frame transforms, TCP translation in metres and rotation as an axis-angle vector in degrees. **Download report JSON** saves the current measurements and proposal.

## Replay

Supply an absolute path to an `.npz` file accessible to the Linux server. The file must contain `xyz` (H×W×3, metres), `amplitude` (H×W), and `confidence` (H×W integer flags). A legacy `xyz0` / `amplitude0` / `conf0` frame is also supported. Arrays must describe the same frame and pixel grid. Older captures lacking amplitude are rejected; intensity is never invented. Keep frame convention and VPU extrinsic configuration with your recordings.

## Limits

This is an experimental inspection tool, **not a robot pick planner**. It checks neither occlusions, reachable robot paths, collisions, suction seal, nor physical tool clearance. The long-axis direction has a 180-degree ambiguity. The rectangle detector and normal/long-axis direction are not validated on real O3R222 frames or crowded piles; a normal pointing toward the user-frame origin may not correspond to the optical sensor origin if VPU extrinsics are changed. Validate dimensions, output axes and calibration against measured physical references. No correction should be executed without a separate verified system and appropriate supervision.

## Tests

```bash
.venv/bin/python -m unittest discover -v
```

Offline tests use synthetic arrays and do not test the physical camera, Ubuntu/WSL networking, hand-eye calibration, or robot controller.
