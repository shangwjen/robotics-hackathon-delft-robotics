# Test report (offline, 28 Nov 2026)

## Tested offline: passed

Run on Linux, Python 3.13, numpy 2.x, OpenCV 4.x. No camera and no robot.

- **Module and workflow tests: 64 passed** (+4 simulated scenes as subtests) (`python3 -m unittest discover -s tests`)
  - transforms: posx ↔ 4x4 round trip, inverse, rotation vectors
  - detection on simulated O3R222 frames (224 × 172, 105° × 78°, 1.5 mm noise):
    - one brick: centre within 3 mm in the base frame, yaw within 1°, size within 6 mm, height within 3 mm
    - yaw from −60° to 80°
    - two separate bricks found
    - brick cut off at the image edge flagged *incomplete*
    - 14° tilted brick measured within 1.5° and flagged
    - touching bricks flagged *size*
    - empty table gives no candidates
    - all depth invalid, NaN depth, and 60 % holes in the brick's depth are all handled or flagged
    - close-up view
    - mm input
  - correction:
    - zero correction when the TCP is already on the brick
    - known offset and turn reproduced exactly
    - yaw mod 180 takes the smaller turn
    - standoff
    - all warning flags fire
    - tilted brick in the base frame flagged
    - end to end in the simulator: TCP target within 3 mm and 1°
    - a 10 mm calibration change moves the result by 10 mm
  - refusals: missing calibration, missing TCP, missing pose, malformed pose
  - config: wrong mount, non-rigid matrix, metres instead of mm, the cam2robot calibration format
  - frames: .npz save and load with the pose, mm files converted, replay stepping, live mode without `ifm3dpy` reports an error and doesn't crash
  - HTTP workflow: simulated and recorded data; refused without a pose or calibration; JSON download; saving frames; bad requests
- **Camera-only correction: 3 tests** (4 simulated scenes incl. tilted wrist and 75° brick: TCP after the relative stage-2 move within 3 mm and 1.5° of the true brick, measured 0.07-0.26 mm and 0.06-0.15°; camera height within 4 mm; no mounting files still gives the camera pose)
- **Staged MoveIt proposals: 6 tests** (stage 1 rotates in place, stage 2 moves only in XY, flange and TCP poses agree for an L-shaped tool, limits flagged, quaternion round trip, tf2_echo parsing)
- **YOLO cross-check: 8 tests** (agreement keeps ok; missing, shifted or rotated box makes it uncertain; YOLO-only brick reported; low-confidence extras ignored; no model means off, not an error)
- **Starter YOLO model** `models/brick_obb.pt` (YOLO11n-OBB, 30 epochs on 429 simulated frames, CPU): validation mAP50 0.995 / mAP50-95 0.883 on 71 simulated frames. On the 6 sample frames, every depth candidate was confirmed (IoU 0.81–0.98). Limitation: on touching bricks, YOLO also drew one box over both, so it did not catch that case. The depth detector's size warning still does.
- **Browser click-through** (`tools/browser_smoke.py`, headless Chrome): Capture → Detect → select → Calculate, in simulated and replay mode. The labels are correct, and there were no page errors.

## Not tested: needs the real O3R222 and VPU

- `ifm3dpy` connection, `FrameGrabber` callback streaming, buffer names (`XYZ`, `NORM_AMPLITUDE_IMAGE`, `CONFIDENCE_IMAGE`) and the `/ports/<port>` config read on your ifm3dpy and firmware version
- Reconnecting after a dropped network
- Real ToF effects: multipath at brick edges, flying pixels, dark or shiny surfaces, sunlight. The simulator has none of these, so the edge and size thresholds may need tuning
- Whether the real `extrinsicHeadToUser` matches the calibration in use
- Accuracy against a measured wrist calibration and TCP (procedure section 3)
- The YOLO starter model on real O3R images. It has seen only simulated frames, so expect misses until it is retrained on labelled real captures (README, YOLO section)
- `./run.sh setup-yolo` on the robot laptop (ultralytics + CPU torch download, ~1 GB)
- Ubuntu with `./run.sh` from a fresh clone (it was developed on a Linux container, not on the robot laptop)

See `docs/CAMERA-TEST-PROCEDURE.md`.
