# Camera2DigitalTwin

Monitor the 50 × 50 cm paving trial from the fixed O3R cameras. The dashboard shows the bed and brick-slot outlines on RGB, a native depth map, and an interactive 3D schematic.

## Run on Windows from Ubuntu / WSL

Start Docker Desktop and open an Ubuntu terminal in `Camera2DigitalTwin`. For a first check without the camera, run the demo with one reference brick.

```bash
TWIN_MODE=demo TWIN_DEMO_BRICKS=1 docker compose up --build
```

Open [http://127.0.0.1:8092/](http://127.0.0.1:8092/) in your Windows browser. Choose the first slot in the selector for this demo. Press Ctrl+C to return to the Ubuntu prompt, then run `docker compose up --build -d` for the live feed.

Live mode defaults to VPU `169.254.139.12`, **`port2` for RGB** and **`port4` for depth**. Set both fixed streams to **RUN**.

Override the VPU with `IFM3D_IP`, the depth port with `TWIN_CAMERA_PORT`, or the RGB port with `TWIN_RGB_PORT` (use `off` for a depth-only setup). For an offline check, put a Brick Vision capture with organized `xyz`, `amplitude`, and `confidence` arrays into `data/captures/` and run `TWIN_MODE=replay docker compose up`.

## Guided operator dashboard

Open [http://127.0.0.1:8099/](http://127.0.0.1:8099/) for the guided UI. It runs in the same container and uses the same camera, captures, calibration and scheduler as the classic dashboard on port 8092. Both interfaces link to each other. **Welcome**, **Calibration** and **Overview** are available from the header. Set `TWIN_OPERATOR_PORT` to change the published operator port in Compose.

1. In **Calibration**, prepare the bed, capture the depth frame, click each planned reference slot, then mark the center of its physical brick top in the left image. Review your list and choose **Calibrate bed**.
2. In **Overview**, choose **Capture & evaluate**. The depth image appears on the left, the plan on the right, and the ordered slot statuses below. **Next up** shows the scheduler's next slot, and **In progress** shows its current job when available. Select a slot in either the plan or the sequence to inspect its target and depth result.
3. To refit the bed, open **Calibration**, choose **Reset calibration**, and confirm. This clears the shared fit and current layout check. The guide stays in Calibration and takes you directly to **Link bricks** on the current capture, or **Capture** when no depth frame is saved.
4. To start over, choose **Reset entire session**. It clears the calibration, frozen capture, linked references, layout check, confirmed round exclusions, and scheduler progress. Start calibration again with a fresh capture.

## Round obstacles

After **Capture & evaluate**, a round raised feature or opening with enough depth around its outline appears as a circle on the schematic. The **Round features** panel lists the affected slots. Select **Review slots**, inspect the physical area, and confirm. Intersecting slots are marked **Manual placing needed** and skipped in the automatic sequence. The scheduler waits for review when it reaches an affected slot.

Round detection checks the outline in the calibrated bed plane separately from the brick matcher. It needs enough valid depth to resolve a circle at least 70 mm across and at least 35 mm above or below the bed. Confirmed exclusions persist for the session. If the feature moves, choose **Remove exclusion** and capture and evaluate again.

## Captures and plane detection

**Capture** freezes the current RGB and depth frames in the container. Use **RGB** and **Depth map** to inspect them.

**Detect planes** fits a bedding candidate locally from the captured XYZ points inside `bed_roi`. The activity log shows how many samples support the candidate.

## Calibrate from bricks already in place

1. Click **Capture** with the reference bricks already in their planned positions.
2. Click a placed slot in the right-hand schematic, choose **Link brick top in depth** in its popup, then click near the center of its physical brick top. The reference counter turns green at three. You can continue linking slots, and the fit uses every linked reference. Choose well-spaced bricks with clear depth returns. Two separated bricks can establish the heading from the plan. With one brick, the app uses `bed_x_axis_xyz` to resolve the footprint's rotational ambiguity.
3. Click **Calibrate from brick tops**. The app checks a merged depth surface against the whole 50 × 50 cm plan, so unselected neighbors inside the plan can share the same top. It registers the selected footprints at their planned dimensions, refits the plane using depth within those footprints, and uses compatible visible side faces to refine the centers. The app offsets the plane by the planned 80 mm and uses nearby exposed bedding to refine it when the depth supports the expected step. Calibration details show whether the bedding was measured or inferred from the tops.
4. After adding or removing bricks, click **Capture**, then **Evaluate layout**. The app checks that capture against the saved calibration. Reset after moving the fixed cameras or work area. A service restart clears the calibration.

At a 3 × 3 m field of view, each top covers relatively few depth pixels. An oblique view or missing returns on the top can leave too little area for a reliable plane fit. For calibration, a click seeds a small metric neighborhood. The side fit checks for two adjoining supported sides, or one nearly complete side with nearby top returns. For evaluation, the app uses that same check around planned slot edges when the top is inconclusive. Broad or extended vertical surfaces fail the side checks. Views with insufficient evidence remain unverified.

## Optional edge marker and plane inspection

Use **Print edge marker** for the RGB outline or **Detect planes** to inspect a separate plane candidate. If the marker reads in RGB but cannot be registered in depth during this inspection, use **Locate marker in depth** to link the corners. To limit the optional plane inspection, set `bed_roi` to `[left, top, right, bottom]` fractions of the depth image in `config.json`.

For a **1–2 m** trial, start with a matte **150–200 mm** QR symbol and a white margin of at least four modules on each side. The marker's `size_m` sets the print size. If you move its corner to clear the bed, update `bottom_left_xy_m` to match. Check the native pixel size in **Detected markers**. [DENSO QR quiet-zone reference](https://www.qrcode.com/en/howto/code.html/index.html)

Earlier two-marker configs retain their anchor and show a single printout. For configs without role labels the lowest ID is the anchor.

## RGB outline and depth preview

The RGB view projects the complete 50 × 50 cm perimeter and every slot edge from the detected RGB marker. Put the print flat on the bedding and align its printed top edge with the plan's +X direction. Use the actual side length of the dark square in `size_m` (or `marker_size_m`) and its location in `bottom_left_xy_m`. These settings position and scale the RGB drawing. The image clips the strokes at its borders.

The live preview uses the RGB marker to draw the plan. When both cameras observe the print during calibration, the captured RGB view can use the measured reference-brick alignment. Depth XYZ supplies the bed fit and the slot evaluation.

**Depth map** shows the depth camera's radial distance image on its native pixel grid. Replay files without radial distances use an estimate from saved XYZ. Live mode targets five dashboard updates per second and shows the measured update rate above the preview. The activity log reports plane fit, marker sightings, RGB alignment, and stream health.

### Optional measured camera calibration

Load a measured `rgb_calibration` object in `config.json` to register depth counts from a marker visible only in RGB at startup, or to align the two cameras with a raised printout. When a registered depth pose and matching calibration are available, the RGB overlay follows that pose.

- `image_size_px` is the native RGB image's `[width, height]`.
- `camera_matrix` is the 3×3 OpenCV intrinsic matrix for that resolution.
- `distortion` is the OpenCV pinhole distortion vector. Use zero coefficients only for a rectified stream.
- `depth_to_rgb` is the 4×4 rigid transform from the **depth stream's XYZ user frame** to the **RGB optical frame** (+X right, +Y down, +Z forward), with translation in metres.

The app intersects the RGB ray through the marker corner with the depth-fitted plane. The calibration must describe the mounted camera pair. [ifm RGB metadata reference](https://api.ifm3d.com/stable/_autosummary/ifm3dpy.deserialize.RGBInfoV1.html)

**Evaluate layout** can also use that measured calibration to look for continuous RGB edges along the planned brick tops. It checks these edges only against slots that already have raised depth and whose shared footprint fits the plan. This can separate two touching squares when coarse depth sees a single long outline. The slot popup identifies RGB-assisted results. An RGB marker's flat-bed overlay is sufficient for drawing the plan at bedding height. The seam check uses the 3D camera calibration to account for the 80 mm height and falls back to depth when usable RGB or registration is unavailable.

## Plan and count

The tool reuses the shared Husky/GoFa herringbone generator and crops a **5 × 5 module** patch from the interior. This keeps the alternating L-pattern, the original nominal 20 × 10 × 8 cm pavers, and the joint spacing. The default crop has **15 planned slots**: 10 full pavers and five 10 × 10 cm border squares. **Download plan** exports the slot bounds in metres and identifies the source revision and crop.

The evaluation checks the last captured frame. Each slot shows its ID and laying sequence number. The schematic fills depth-verified placements in green. Empty slots keep their outline, red marks obstructions or misplaced bricks, and amber marks inconclusive depth. The scheduler colors only the sequence number, using light blue for next up and blue for in transit. **Axes** shows the bed-frame axes in millimetres. Click a slot to see its depth result, coverage and height support alongside its schedule status. Click outside the popup to close it.

The evaluator checks measured brick centers and yaw against the plan and rejects multiple matches that reuse the same side samples. It ignores objects wholly outside the planned perimeter. Recognizable unassigned bricks that overlap the bed appear in purple at their measured positions, with the full footprint shown even across the perimeter. A single outline that could be one long brick or two touching squares remains unassigned unless registered RGB seams resolve the footprints. A broad surface at brick height with an unresolved footprint needs review. Toggle **As performed** to show the detected state and unassigned bricks.

After **Evaluate layout**, the dashboard shows the next brick and its step in the laying sequence. The order starts at the bed origin and sorts slots by their lower edge in Y, then left to right in X. **Download plan** includes the ordered slot IDs. The dashboard skips confirmed bricks and asks for a review if it reaches a slot with uncertain depth. The placement message gives the planned bottom center in millimetres in the bed frame, with Z at the bedding and rotation measured from +X.

## Slot scheduler

**Slot schedule** shows the workflow status, brick type, and target yaw, pitch, and roll for each slot. Angles are in degrees relative to the bed. The scheduler snapshot is in `workflow.scheduler` on `/api/status`. It includes the target pose, the latest depth observation, and `positioning_quality_score`, which is `null` until a quality metric is defined.

| Status | Meaning |
| --- | --- |
| Empty | Unassigned slot. A clear depth observation is required before it can be queued. |
| Next up | The next slot in the sequence has been reserved. |
| In transit | Pickup has started. This status lasts through place and post-placement verification. |
| Placed | Depth confirms the expected footprint or a compatible group of touching bricks. |
| Misplaced | A recognizable brick is in the wrong slot or does not fit the expected footprint, or the completed placement is missing from the next depth check. |
| Overlapping brick | A detected brick assigned to another slot extends into this one. |
| Review round feature | A measured circle intersects this slot and awaits confirmation. |
| Manual placing needed | An operator confirmed a round exclusion that intersects this slot. |

**Capture → Evaluate layout** checks for bricks and clear bedding. Depth within 30 mm of the fitted plane counts as bedding. The depth check samples inside each slot, leaving a 15 mm margin at each edge for joints and mixed depth returns. Sparse bedding measurements can verify an empty slot when they span the interior. Individually measured brick tops can tolerate up to 22 mm of center error when the brick type, angle, and footprint agree with the slot. The scheduler waits at slots with substantial brick overlap, misplaced bricks, or inconclusive depth. Coarse depth can leave touching bricks indistinguishable, so this check is separate from the future positioning quality score.

The scheduler is standalone. It prepares `pick` and `place` commands in the `trial_bed` frame and keeps its state in memory. In demo mode, **Simulate next step** advances pickup and placement. After simulated placement finishes, capture and evaluate the updated scene to verify the slot and queue the next one.

## Status WebSocket for the Linux robot laptop

Use the combined Compose file to start Camera2DigitalTwin, ComputerVision7, and the read-only status service together. It uses Compose 2.20.3 or later. Stop any standalone copies of those dashboards first to free ports 8092 and 8097. From `Camera2DigitalTwin` in Ubuntu on WSL, set `ROBOT_STATUS_BIND_IP` to the **Windows machine's LAN IPv4 address** and enter a shared token. An unset bind IP publishes the WebSocket on localhost for local testing. [Docker Compose include](https://docs.docker.com/compose/how-tos/multiple-compose-files/include/)

```bash
export ROBOT_STATUS_BIND_IP=192.168.1.20  # replace with the Windows LAN address
read -rsp 'Shared status token: ' ROBOT_STATUS_TOKEN; echo
export ROBOT_STATUS_TOKEN
TWIN_MODE=demo WBA_MODE=sim docker compose -f compose.robot-status.yaml up --build
```

Use `TWIN_MODE=live WBA_MODE=live` for the cameras. The dashboards are still on `http://127.0.0.1:8092/` and `http://127.0.0.1:8097/` on Windows. In ComputerVision7, **Capture → Detect bricks → Calculate correction** publishes pickup data. In Camera2DigitalTwin, calibrate, then **Capture → Evaluate layout** checks the next placement. The remote endpoint is `ws://192.168.1.20:8098/status`. Allow inbound TCP 8098 from the Linux laptop in Windows Firewall if the connection is blocked. The WebSocket uses plaintext on the local network.

Install `websockets==15.0.1` in your Linux client's Python environment and set the same token as `ROBOT_STATUS_TOKEN`. This example reads snapshots without controlling the robot.

```python
import json
import os
from websockets.sync.client import connect

headers = {"Authorization": "Bearer " + os.environ["ROBOT_STATUS_TOKEN"]}
with connect("ws://192.168.1.20:8098/status", additional_headers=headers) as socket:
    for text in socket:
        status = json.loads(text)
        print(status["pickup"], status["placement"])
```

Each JSON snapshot has `type: "status"`, `schema_version: 1`, UTC `sent_at`, and independent `pickup` and `placement` objects. Repeated snapshots refer to the same observation until their `capture_id` or status data changes.

- **`pickup.base_delta`** gives TCP translation in millimetres and an axis-angle rotation vector in degrees, both along robot-base axes. It carries the frame ID, capture-time flange pose, and ComputerVision7's `suitable` flag and warnings. **`pickup.relative_alignment`** carries the camera-only stages when available, with translation in millimetres and roll, pitch and yaw in degrees relative to the captured flange frame. Each stage is relative to that same original flange pose.
- **`placement.target`** gives the next clear slot's bottom-centre XYZ in metres and yaw, pitch and roll in degrees, plus its height, size and brick type. The placement object includes the slot ID, plan revision and `trial_bed` frame ID. The controller supplies its own transform from `trial_bed` to the robot base. A review, active job or unevaluated layout has a null target.
- A new wrist capture, a source change or a calibration reload withdraws the previous pickup proposal. Selecting another candidate or changing the capture's pose requires another calculation. Taking a new layout capture withdraws the target until evaluation. The bridge withdraws timed-out proposals or targets based on `measured_at` and reports a disconnected producer as `unavailable`. Set `ROBOT_PICKUP_MAX_AGE_S` and `ROBOT_PLACEMENT_MAX_AGE_S` to override the 120-second defaults. Treat `source` and the proposal's `suitable` fields as status metadata when checking a result on the controller.
