# Camera2DigitalTwin

Monitor the 50 × 50 cm paving trial from the fixed O3R cameras. The dashboard shows the bed and brick-slot outlines on RGB, a native depth map, and an interactive 3D schematic.

## Run on Windows from Ubuntu / WSL

Start Docker Desktop and open an Ubuntu terminal in `Camera2DigitalTwin`. For a first check without the camera, run the demo with one reference brick.

```bash
TWIN_MODE=demo TWIN_DEMO_BRICKS=1 docker compose up --build
```

Open [http://127.0.0.1:8092/](http://127.0.0.1:8092/) in your Windows browser. Choose the first slot in the selector for this demo. Press Ctrl+C to return to the Ubuntu prompt, then run `docker compose up --build -d` for the live feed.

Live mode defaults to VPU `169.254.139.12`, **`port3` for RGB** and **`port1` for depth**. Set both fixed streams to **RUN**. Camera2Motion2 can continue using wrist `port4`.

Override the VPU with `IFM3D_IP`, the depth port with `TWIN_CAMERA_PORT`, or the RGB port with `TWIN_RGB_PORT` (use `off` for a depth-only setup). For an offline check, put a Brick Vision capture with organized `xyz`, `amplitude`, and `confidence` arrays into `data/captures/` and run `TWIN_MODE=replay docker compose up`.

## Captures and plane detection

**Capture** freezes the current RGB and depth frames in the container. Use **RGB** and **Depth map** to inspect them.

**Detect planes** fits a bedding candidate locally from the captured XYZ points inside `bed_roi`. The activity log shows how many samples support the candidate.

## Calibrate from bricks already in place

1. Click **Capture** with the reference bricks already in their planned positions.
2. Click a placed slot in the right-hand schematic, choose **Link brick top in depth** in its popup, then click near the center of its physical brick top. Repeat for the other references. Two separated bricks establish the heading from the plan. With one brick, the app uses `bed_x_axis_xyz` to resolve the footprint's rotational ambiguity. If neighboring brick tops merge at depth resolution, link every brick in the connected group or pick separated references.
3. Click **Calibrate from brick tops**. The app starts near each click, groups connected points on the top surface, and checks footprint size and spacing against the plan. It fits the shared top plane and offsets it down by the planned 80 mm. If the top fit is insufficient, it checks nearby bedding and tries to fit the visible side faces. The selected tops must still agree with the planned brick height.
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

## Plan and count

The tool reuses the shared Husky/GoFa herringbone generator and crops a **5 × 5 module** patch from the interior. This keeps the alternating L-pattern, the original nominal 20 × 10 × 8 cm pavers, and the joint spacing. The default crop has **15 planned slots**: 10 full pavers and five 10 × 10 cm border squares. **Download plan** exports the slot bounds in metres and identifies the source revision and crop.

The evaluation checks the last captured frame. Each slot shows its ID and laying sequence number. The schematic uses light blue for next up, blue for in transit, green for placed, and red for blocked, misplaced or uncertain slots. Empty slots keep their outline. **Axes** shows the bed-frame axes in millimetres. Click any slot for its target, measured center when available, status, orientation, and depth evidence. Click outside the popup to close it.

The evaluator checks measured brick centers and yaw against the plan and rejects multiple matches that reuse the same side samples. A single outline that could be one long brick or two touching squares remains unassigned. Recognizable unassigned bricks appear in purple at their measured positions, including outside the layout on the same bedding plane. They carry no slot ID and do not count as placed. Toggle **As performed** to show the detected state and unassigned bricks.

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
| Blocked | Depth shows an obstruction that cannot be matched to a brick type. |

**Capture → Evaluate layout** updates the observations. The scheduler holds at a blocked, misplaced, or uncertain slot until a later check resolves it. Coarse depth can leave touching bricks indistinguishable, so this check is separate from the future positioning quality score.

The scheduler is standalone. It prepares `pick` and `place` commands in the `trial_bed` frame and keeps its state in memory. In demo mode, **Simulate next step** advances pickup and placement. After simulated placement finishes, capture and evaluate the updated scene to verify the slot and queue the next one.
