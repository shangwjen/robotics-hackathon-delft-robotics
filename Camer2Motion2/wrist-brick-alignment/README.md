# wrist-brick-alignment

A standalone app for the O3R222 camera on the M1013 wrist. It captures one frame, finds the bricks in it, and works out how far the suction tool would have to move and turn to line up with the brick you pick. It runs on Ubuntu and you use it in a browser at `http://localhost:8090`. You don't need Node.js, ROS or Docker.

**It never moves the robot.** The result is a proposed correction for you to review, shown on the page and saved as JSON.

```
O3R222 frame ──► Capture ──► Detect bricks ──► select brick ──► Calculate correction ──► JSON
 (live / recorded / simulated)   OpenCV + depth   (operator)       calibration + TCP + robot pose
```

## Docker Compose on Windows (Ubuntu / WSL2)

Start Docker Desktop and enable WSL integration for your Ubuntu distribution. Run these commands in Ubuntu from the `wrist-brick-alignment` folder:

```bash
docker compose up --build
```

Open [http://127.0.0.1:8091/](http://127.0.0.1:8091/) in your Windows browser. Compose starts in live mode on VPU `169.254.139.12` and selects `port4` for wrist depth. Use the local host port `8091` to leave `8090` available for the Pile Inspector.

| VPU port | Stream | Use |
|---|---|---|
| `port1` | Fixed monitoring, 3D | Depth preview and capture for future monitoring work |
| `port2` | Wrist, 2D | RGB preview |
| `port3` | Fixed monitoring, 2D | RGB preview for future monitoring work |
| `port4` | Wrist, 3D | Default for brick detection and calibrated wrist alignment |

Stop with `Ctrl+C` before restarting with different options:

```bash
WBA_MODE=sim docker compose up                # simulated camera
WBA_MODE=replay docker compose up             # bundled samples
IFM3D_IP=169.254.139.12 WBA_CAMERA_PORT=port4 docker compose up
```

Use the wrist depth port for alignment. The head needs to be in **RUN** state. If the live view is empty, check that Docker can reach the VPU and close other capture apps using the same head.

In the live view, use **Detected ports** and click **Switch** to open another stream. The VPU reports which ports carry 3D depth and which carry 2D RGB. RGB ports show a preview. Capture and detection require a 3D port. For a robot-frame correction, use the VPU and wrist port set at startup and the calibration for that physical head. If the SDK still reports `No meta chunk found` and a correctly selected port has no frames, check that port's RUN state and whether it streams in Vision Assistant with the Docker app stopped. Note the VPU firmware and the port type when troubleshooting.

The container reads `config/`, including your calibration and TCP files, from the checkout. Save Frame writes to `data/captures/` and correction JSON is written to `results/` on Windows. The Compose image includes the depth detector. The optional YOLO cross-check is available via the native setup below.

## Quick start (Ubuntu 22.04 / 24.04, or WSL2)

```bash
sudo apt install python3 python3-venv          # once
cd wrist-brick-alignment
./run.sh              # simulated camera: try the whole workflow without hardware
./run.sh replay       # recorded frames in data/samples/ (or: ./run.sh replay path/to/file_or_folder)
./run.sh live         # the real O3R222 through the VPU (IP and port from config/settings.json)
./run.sh live 169.254.139.12 port4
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
