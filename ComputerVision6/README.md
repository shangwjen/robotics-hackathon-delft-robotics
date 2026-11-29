# ComputerVision6 - wrist brick alignment

A standalone app for the O3R222 camera on the M1013 wrist. It captures one frame, finds the bricks in it, and works out how far the suction tool would have to move and turn to line up with the brick you pick. Run it with Docker Desktop on Windows, or with Docker or Python on Ubuntu. The dashboard opens in a browser at `http://localhost:8090`.

**It never moves the robot.** The result is a proposed correction for you to review, shown on the page and saved as JSON.

```
O3R222 frame ──► Capture ──► Detect bricks ──► select brick ──► Calculate correction ──► JSON
 (live / recorded / simulated)   OpenCV + depth   (operator)       calibration + TCP + robot pose
```

## Quick start with Docker Desktop on Windows

Start Docker Desktop in Linux-container mode. Open Windows PowerShell at the repository root and run the Desktop service.

```powershell
Set-Location .\ComputerVision6
docker compose up --build cv6-mac
```

Open [http://127.0.0.1:8090/](http://127.0.0.1:8090/) to use the simulator. For the live camera, set these variables before running the same Compose command. The container needs a route to the VPU.

```powershell
$env:IFM3D_IP = '169.254.139.12'
$env:WBA_MODE = 'live'
docker compose up --build cv6-mac
```

If Docker reports `error getting credentials` while fetching `python:3.12`, try the build with a temporary configuration for an anonymous Docker Hub pull.

```powershell
$cv6DockerConfig = Join-Path $env:TEMP ('cv6-docker-' + [guid]::NewGuid().ToString('N'))
New-Item -ItemType Directory -Path $cv6DockerConfig | Out-Null
'{"auths":{"https://index.docker.io/v1/":{}}}' |
    Set-Content -LiteralPath (Join-Path $cv6DockerConfig 'config.json') -Encoding ascii
docker --config $cv6DockerConfig compose up --build cv6-mac
```

## Quick start with Docker (the Linux PC with the camera)

Yes, this app is packaged as a Docker container: `Dockerfile` builds the image and `compose.yaml` runs it. On the Linux PC, from inside this `ComputerVision6` folder:

```bash
IFM3D_IP=169.254.139.12 WBA_MODE=live docker compose up --build
```

Then open http://localhost:8090.

- The container uses host networking, so it reaches the camera at 169.254.139.12 directly.
- `config/`, `data/` and `results/` are mounted from this folder, so captures, the capture log and results are saved on the PC, not inside the container.
- Without `WBA_MODE=live` it starts in sim mode with the sample data. Use that to check the build works before the camera is connected.
- Note: the image has not yet been built on a real machine. Only the compose file and the ifm3dpy version were checked. If the first build fails, keep the error output.

More options are in [Docker (Linux PC with the camera)](#docker-linux-pc-with-the-camera) further down.

## Quick start (Ubuntu 22.04 / 24.04, or WSL2)

```bash
sudo apt install python3 python3-venv          # once
cd wrist-brick-alignment
./run.sh              # simulated camera: try the whole workflow without hardware
./run.sh replay       # recorded frames in data/samples/ (or: ./run.sh replay path/to/file_or_folder)
./run.sh live         # the real O3R222 through the VPU (IP and port from config/settings.json)
./run.sh live 192.168.0.69 port4
./run.sh test         # module and workflow tests
```

The first run creates `.venv/` in this folder and installs numpy and OpenCV. `./run.sh live` also installs `ifm3dpy`. The browser opens by itself. If it doesn't, go to http://localhost:8090. The app only listens on this computer (127.0.0.1).

**WSL2:** start it the same way, then open http://localhost:8090 in a Windows browser. For live mode, WSL needs to reach the VPU network. Use mirrored networking (`networkingMode=mirrored` in `.wslconfig`), or run the app on Ubuntu itself.

## Using it

1. **Camera source.** Pick *Live O3R222*, *Recorded frames* or *Simulated camera*. The coloured badge shows which one is active everywhere: the header, the live view, the captured frame and the result (LIVE CAMERA in red, RECORDED FRAME in purple, SIMULATED in teal).
2. **Live view.** This shows amplitude or depth, plus the camera's connection, head state and frame rate.
3. **Capture.** This freezes the newest frame. The live view and the capture come from the same stream, so the image and the XYZ points always belong to the same frame.
4. **Detect bricks.** Every top face it finds gets an outline: green means ok, orange means uncertain, and red means rejected. Each one has its size, height above the table, tilt, edge support and valid-depth share, plus its warnings. Click an outline or a table row to select the brick you want.
5. **Robot flange pose at capture time.** Enter the Doosan posx `[x, y, z, A, B, C]` that the robot had, standing still, when the frame was taken (read it on the pendant). For now this is a test input. Simulated frames and frames saved with a pose fill it in automatically, and the source is shown.
6. **Calculate correction.** This shows the sideways offset, the turn about the tool axis, the tilt change, the approach distance, the move in base and in tool coordinates, and the target TCP and flange posx. **Download JSON** saves everything. Each result is also written to `results/`.
7. **Save frame (.npz)** keeps the capture, with its pose, for replay and for tests (in `data/captures/`).

### YOLO cross-check (optional)

A second detector checks the depth detector's work. A YOLO oriented-box model looks at the same captured frame (amplitude and depth as an image). Its boxes are drawn thin and magenta, and every depth candidate gets a YOLO column:

- **✓**: YOLO's box overlaps the depth outline (IoU ≥ 0.5) with a similar angle.
- **✗ / partial / angle**: the candidate becomes *uncertain* with the reason.
- **YOLO-only box** (confidence ≥ 50%) with no depth candidate: an image warning, since the depth detector may have missed a brick.

YOLO never provides the numbers. Centre, height, angle and tilt always come from the depth points.

```bash
./run.sh setup-yolo                    # once: ultralytics + CPU torch (~1 GB)
```

The included `models/brick_obb.pt` is a **starter model trained only on simulated frames**. It confirms the pipeline works, but expect it to miss or misplace bricks on real O3R images until it is retrained:

```bash
# 1. capture real frames in the app (Save frame) -> data/captures/
# 2. export them; labels are proposed by the depth detector -> CHECK / FIX them (CVAT, Label Studio: "YOLO OBB")
.venv/bin/python tools/export_yolo_dataset.py --frames data/captures --out datasets/bricks_real
# 3. fine-tune from the starter model
.venv/bin/python tools/train_yolo.py datasets/bricks_real/data.yaml --from models/brick_obb.pt --epochs 60
```

`--sim N` makes N simulated frames labelled from the simulator's true brick poses, which is how the starter model was made. Without ultralytics or a model file, the app works as before and shows *YOLO cross-check off*. Settings live in the `yolo` block of `settings.json` (`enabled`, `model`, `conf`, IoU and angle limits).

### When it refuses or warns

| Situation | What happens |
|---|---|
| No wrist calibration, no TCP, or no capture-time pose | **Refused**: no robot coordinates, with the reason |
| Example calibration or TCP, or the calibration has no or a high residual | Result shown, marked *not suitable* |
| Uncertain detection (cut off at the image edge, unclear edges, uneven top, wrong size, touching bricks, tilt, height ≠ brick, YOLO disagrees) | Result shown, marked *not suitable*, with the detection warnings |
| Not enough valid depth on the brick | Candidate **rejected** |
| Sideways offset > 60 mm, rotation > 30°, brick not level in the base frame | Marked *not suitable* (limits in `config/settings.json`) |
| Pose entered long after the capture | Warning: make sure the robot didn't move |

Simulated frames are the only exception: with no calibration or TCP file, they use the simulator's own camera mounting and a 150 mm tool, marked as EXAMPLE.

## Staged moves for MoveIt (proposals only)

After **Calculate correction** the two proposals are drawn on the captured image: white dashed = tool now, orange = after stage 1, cyan = after stage 2. Each is a brick-sized footprint in the brick's top plane, with a tick for the tool x direction. With a good calibration, the cyan footprint should sit on the selected brick. The same proposals are in the JSON (`stages`), ready to send to a motion app later. The app never sends them.

1. **`1_rotate`**: turn about the tool Z axis to match the brick yaw. Position unchanged.
2. **`2_rotate_xy`**: same orientation, plus move the TCP in base X/Y over the brick. Height unchanged.

Each stage gives `moveit_flange` (a `geometry_msgs/PoseStamped` for `link_6` in `base_link`, metres, quaternion x y z w), `moveit_tcp`, and Doosan `posx` values. Plan and execute one stage at a time in MoveIt, at low velocity scaling, then capture again before the next stage.
The capture pose can be pasted as the output of `ros2 run tf2_ros tf2_echo base_link link_6`.
Limits: `stages.max_stage1_rotation_deg` (45) and `stages.max_stage2_xy_mm` (60) in `config/settings.json`.

## Camera port, lens and depth check

- The O3R222 3D stream is on **port4** on this VPU. The head's 2D stream is a separate port (port2 here), and it has no depth. The app refuses a port that the VPU reports as 2D.
- The O3R222 3D field of view is **60° × 45°** (datasheet O3R222-00), and the 2D camera is 128° × 80°. Earlier versions assumed 105° × 78°, which is the O3R225.
- Live XYZ is converted back to the **head frame**: the port's `extrinsicHeadToUser` is removed, so the point-cloud origin is the camera. The camera's own **radial distance image** (the depth the ifm viewer shows) is grabbed as well. Each result reports the distance straight ahead from both, plus how well |XYZ| matches the depth image. If they disagree by more than 10 mm, the result is flagged.

## Capture log (CSV / JSON)

Every **Save frame** writes the .npz (3D, depth image, 2D JPEG and its calibration) and adds a row to `data/captures/captures.csv` and `captures.jsonl`. Type the tape-measured camera height and a note next to the button first.

Each row records:
- the ports, `extrinsicHeadToUser`, and whether XYZ matches the depth image
- the distance straight ahead (depth and XYZ), the table distance, fit and share, and valid pixels
- the selected brick: size, height and tilt
- camera height above the table and the difference from the tape height
- view and tool tilt, the stage 1 and 2 moves, fusion edge fit and shift
- the robot pose and its source, and the warnings

The page links to the CSV ("capture log"), and it's also served at `/api/captures/log.csv` and `/api/captures/log.json`.

## 2D + 3D fusion

Set both ports on the page: **3D port** (port4 here) and **2D port** (port2 here). Capture then freezes both streams. The 2D stream also delivers the camera's own calibration (`RGB_INFO`: the intrinsic model and `extrinsicOpticToUser`).

On **Calculate**:
1. The 3D brick top (plane, centre, yaw) is projected into the 2D image with that calibration. This shows whether the two sensors agree (edge fit in px).
2. The 200×100 mm rectangle is moved within the brick's top plane (up to ±6° and ±20 mm) until it sits on the 2D image edges. The 2D image has about 2.5× finer angular resolution than the 3D one.
3. If the 2D edges fit well (≤ 2.5 px mean, ≥ 60% of the outline on an edge) and the search converged, the **2D-refined yaw and centre** are used for both corrections. The plane always comes from 3D. A 2D/3D difference over 10 mm or 3° is flagged. A poor fit falls back to 3D only.

The page shows the 2D image with the 3D projection (blue, dashed) and the 2D fit (green). "Save frame" stores the 2D JPEG and its calibration inside the .npz, so replay fuses again. In the simulator, a simulated 2D fisheye camera stands in for the real one.

## Camera-only correction (no flange pose needed)

**Calculate correction** always also gives a correction from the depth frame alone. It appears below the base-frame result, and works when no robot pose was entered.
- The table plane is fitted from depth. The selected brick's top face is checked against the known 20×10×8 cm size: top 80 mm above the table, a 200×100 mm face, and parallel to the table.
- This gives the **camera pose relative to the brick**: height above the table, tilt of the view axis from straight down, and offset from the brick centre.
- The robot base stands on the same plane as the brick, so the table normal is base +Z, and heights above the table are base Z values. Set `stages.table_z_in_base_mm` if the base origin isn't on the table surface. If a robot pose was entered, the app compares its flange height and tilt with the depth-based values. A disagreement points at the calibration or the TCP.
- The camera mounting (`calib_wrist.json`) and TCP (`tcp.json`) are fixed hardware, so the tool pose relative to the brick follows. The two stages are then given as **relative moves of `link_6`**: a PoseStamped with `frame_id: link_6`, in metres. MoveIt resolves it with the current TF, so the robot must not move between the capture and planning.
  1. Turn about the vertical through the TCP, by the brick yaw (mod 180, smallest turn).
  2. The same turn, plus a move parallel to the table so the TCP sits over the brick centre. Height unchanged.
- A **3D check view** appears with the result. It shows the depth points, the table plane, the 20×10×8 cm box where the detection placed it, the camera frustum and axes, the flange, the TCP now, and the TCP after stages 1 and 2. Each TCP pose is drawn as a footprint on the brick-top level. Drag to orbit and use the wheel to zoom.

Simulator check: applying the relative stage-2 move to the true simulated pose puts the TCP within 0.3 mm of the brick centre, with yaw within 0.2°, across four scenes. These include a tilted wrist and a 75° brick.

## Configuration (`config/`)

| File | What it holds |
|---|---|
| `settings.json` | camera IP/port, brick size (200 × 100 × 80 mm), detection and correction limits, `standoff_mm` (0 = TCP on the brick top, >0 = hover point above it) |
| `calib_wrist.json` | **you provide it**: wrist calibration, flange → O3R output frame, `{"mount": "eye_in_hand", "T": 4x4 mm}` or `"posx"`, plus `residual_mm`. This is the same format `cam2robot.Calibration.save()` / `calibrate_wrist.py` writes. |
| `tcp.json` | **you provide it**: flange → suction-tool TCP, `{"posx": [x, y, z, A, B, C]}` (output of `teach_tcp.py`) |
| `*.example.json` | Examples that match the simulator. Don't use them for real results. |

Press **Reload config files** on the page after you change a file.

### Frames and units (recorded in every result)

- **Camera:** the O3R *user* frame, which is the head frame moved by the port's `extrinsicHeadToUser`. The ifm convention is X along the viewing direction, Y left, Z up, and XYZ comes in metres. In live mode the app reads `extrinsicHeadToUser` from the VPU and stores it with each capture. **Make the wrist calibration with the same `extrinsicHeadToUser`, and don't change it afterwards.**
- **Robot:** Doosan base frame in mm. Poses are posx `[x, y, z, A, B, C]`, ZYZ Euler, in degrees.
- **Tool:** TCP z points out of the cups toward the brick, and TCP x runs along the cup line, aligned with the brick's long side. A brick is symmetric, so the app always proposes the smaller of the two possible turns (yaw mod 180°).
- `base_T_brick = posx(flange at capture) · T_flange_cam · cam_T_brick`. The correction is `inv(base_T_tcp) · base_T_target`.

## Layout

```
wba/camera.py       live O3R (ifm3dpy, one FrameGrabber), replay of .npz, simulated O3R222
wba/detect.py       OpenCV + depth brick detection (numpy/OpenCV only, so it could move to the VPU later)
wba/yolo.py         optional YOLO oriented-box detector + cross-check against the depth candidates
wba/align.py        camera -> base conversion and the fine-alignment correction (+ refusals, flags)
wba/config.py       settings, calibration and TCP loading / validation
wba/transforms.py   4x4 / posx / rotation helpers
wba/server.py       local web server and JSON API
web/index.html      the page (plain HTML + JS)
tests/              module + workflow tests (python3 -m unittest discover -s tests)
tools/export_yolo_dataset.py, tools/train_yolo.py   YOLO dataset + training
models/brick_obb.pt starter YOLO model (simulated frames only)
tools/make_samples.py   regenerate the simulated frames in data/samples/
tools/browser_smoke.py  optional click-through of the page (needs playwright)
docs/CAMERA-TEST-PROCEDURE.md   the physical O3R222 test, step by step
docs/TEST-REPORT.md             what was tested offline and what still needs the real camera
```

### JSON API (used by the page)

`GET /api/status` · `GET /api/live.png?view=amplitude|depth` · `POST /api/source {mode, ip, port, path}` · `POST /api/capture` · `POST /api/capture/<id>/detect` · `POST /api/capture/<id>/select {index}` · `POST /api/capture/<id>/pose {flange_posx}` · `POST /api/capture/<id>/correct` · `GET /api/capture/<id>/result.json` · `POST /api/capture/<id>/save`

## Relation to the existing code

The transform maths, the O3R access and the simulated camera follow `VIsion Plugin/cam2robot.py`, `o3r.py` and `wrist.py`. The app reads the same calibration files. It is self-contained on purpose: it doesn't import those files, and it has none of `wrist.py`'s movement methods (`look()`, `move_cup_to()`, picking). Detection is new. It handles close-up, top-down views with several or partial bricks and shows uncertain candidates rather than dropping them.

## Later

- Detection on the VPU: `wba/detect.py` only needs numpy and OpenCV, so it can run in a container on the VPU, and the app would then fetch the results.
- An optional OpenAI vision check for difficult scenes. This isn't built. Like YOLO, it would only ever add a second opinion to a candidate and would never replace the depth measurement.
- Reading the capture-time pose from the robot (`m1013_api.position()` while the robot is standing still) instead of typing it in.

## Docker (Linux PC with the camera)

From this folder on the Linux PC that is wired to the VPU:

```bash
IFM3D_IP=169.254.139.12 WBA_MODE=live docker compose up --build
```

Then open http://localhost:8090. Stop it with Ctrl+C.
- The container uses **host networking**, so it reaches the VPU exactly like a program started on the PC.
- The defaults are 3D `port4` and 2D `port2`. Override them with `WBA_CAMERA_PORT=... WBA_RGB_PORT=...`, or set `WBA_RGB_PORT=none` for 3D only.
- `config/` is mounted read-only, so edit `config/calib_wrist.json` and `config/tcp.json` on the PC.
- Saved frames and the capture log go to `data/captures/`, and results to `results/`. Both are folders on the PC.

Other modes:
- Simulator: `docker compose up --build`
- Replay of saved frames: `WBA_MODE=replay WBA_REPLAY=data/captures docker compose up --build`
- Run the tests in the image: `docker compose run --rm --entrypoint python cv6 -m pytest -q`. This needs pytest; otherwise use `-m unittest discover -s tests`.

On Docker Desktop, select `cv6-mac` to publish the dashboard on 127.0.0.1:8090. See the [Windows PowerShell commands](#quick-start-with-docker-desktop-on-windows). Live capture depends on whether the container can reach the link-local VPU.

### Separate 2D and 3D streams

In the page choose Live O3R222, enter the VPU IP, the physical **3D port**, and the separately reported **2D port**, then click Switch. The separate 2D view displays the latest JPEG. Capture freezes the latest available 3D frame and 2D image independently; Save frame writes the 2D JPEG beside the NPZ and the capture metadata reports both host receipt timestamps and their difference. The streams are not hardware synchronized or geometrically registered. The detector still uses only 3D amplitude and XYZ; do not overlay or treat 2D pixels as 3D coordinates without calibration and synchronization. No real two-port capture has been verified.
