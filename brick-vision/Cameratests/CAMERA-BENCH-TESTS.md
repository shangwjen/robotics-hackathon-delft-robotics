# O3R camera bench tests (before it goes on the robot)

Test each camera head on a table, held by a tripod or clamp, with no robot. Every test uses `camera_check.py` in this folder (`brick-vision/Cameratests/`). It uses the vision code in `VIsion Plugin/` at the repo root, and finds it by itself. Run it with the Python that has numpy:

```bash
cd "/Users/rkuttantharapp/Online Drives/Collaborative Coding/CTRL Hackathon/robotics-hackathon-delft-robotics/brick-vision/Cameratests"
PY=~/.venv/bin/python3
export IFM3D_IP=169.254.139.12     # the VPU's address; brick-vision's README has the current one
```

`camera_check.py` reads the camera address from `IFM3D_IP`, the same setting brick-vision uses, so the commands below need no `--ip`.

Write the results in the log table at the end. Each test lists what to set up, what to run and what counts as a pass. Run everything for both heads; the commands use `port2`, so change it for the other head.

## What you need

- The VPU, its power supply, an Ethernet cable to the Mac, and the head on a VPU port. Note which port each head is on.
- A tripod or clamp that holds the head **looking down** at a table.
- A tape measure, masking tape, a marker, and 2 bricks. Measure one brick's top face (length x width) and height, and use those numbers in `--brick L,W,H`; the examples use `200,100,80`.
- A protractor or a printed angle sheet (0°, 45°, 90°) for the rotation test.

## Step 0: one-time setup

1. **Network:** the VPU currently answers on the link-local address `169.254.139.12`, which works with the Ethernet adapter on automatic. If it has been set to its factory address `192.168.0.69`, give the Mac a fixed address in that subnet instead. In System Settings > Network > the Ethernet adapter: Manual, IP `192.168.0.10`, mask `255.255.255.0`, no router. Then set `export IFM3D_IP=192.168.0.69`. Vision Assistant's "Set all ports to RUN" also shows which port each head is on; see `brick-vision/README.md`.
2. **Camera library:** `$PY -m pip install -r ../requirements.txt` installs ifm3dpy 1.6.16 and numpy, the same versions as brick-vision.
3. **Check the code works:** `$PY camera_check.py --selftest` should end with `OK: 0 failed`.

## Tests

### T1. Network

Set up: VPU on, cable in.

```bash
$PY camera_check.py --port port2 --network-only
```

Pass: `PASS network` for both lines (port 80, and the data port 50012 for port2).

If it fails: check the cable and link light, the Mac's IP, and `ping $IFM3D_IP`. Wi-Fi on the same 192.168.0.x range can confuse routing, so switch Wi-Fi off for this test.

### T2. Empty table (no false bricks)

Set up: head about 600 mm above an **empty** table, looking straight down.

```bash
$PY camera_check.py --port port2 --save t2_empty.npz
```

Pass:
- `ifm3dpy`, `device` (port in RUN), `frames` (10/10, at least 50 % valid pixels) and `table` (noise under 6 mm) all PASS.
- `brick` **FAILs** with "no brick". This is the right answer: nothing on the table must not be reported as a brick.

If `device` says the port isn't in RUN: set it to RUN in ifm Vision Assistant.

### T3. One brick, centred (the basic case)

Set up: one brick flat in the middle of the view, head about 600 mm above the table.

```bash
$PY camera_check.py --port port2 --save t3_centre.npz
```

Pass:
- `brick`: size within 30 mm of your measured length and width, height within 20 mm, tilt under 5°, 1 blob.
- `repeat`: under 3 mm and 2° over 10 frames.

Note the `x`, `y` and long-side angle from the brick line; T5 and T6 use them.

### T4. Distance range (finds the working range)

Set up: same brick, centred. Run at camera-to-table distances of **300, 450, 600, 900 and 1200 mm**.

```bash
$PY camera_check.py --port port2 --save t4_600.npz     # change the name per distance
```

Note for each distance: % valid pixels, number of brick points, size, `repeat`.

Pass: T3's pass criteria hold from at least **450 to 900 mm**. That's the range the wrist camera uses: about 400 mm above the brick for the second look, 550 mm at the scan pose. If 300 mm fails, that's fine and expected; it tells us the closest distance not to look from.

### T5. Known moves (measures accuracy)

Set up: head fixed about 600 mm up. Tape a straight line on the table and mark 0, 100 and 200 mm. Put the brick's centre on 0, then 100, then 200, keeping its direction the same.

```bash
$PY camera_check.py --port port2 --frames 5
```

Run it at each mark and note `x` and `y` from the brick line.

Pass: the distance between the readings is 100 ± 10 mm and 200 ± 15 mm. Use √(Δx² + Δy²); the table axes are the camera's own, so don't expect the brick to move along x only.

### T6. Known rotations (measures the brick direction)

Set up: brick centred, long side at 0°, then 45°, then 90° on the angle sheet.

```bash
$PY camera_check.py --port port2 --frames 5
```

Pass: the long-side angle changes by 45 ± 3° and 90 ± 3°. Angles wrap at 180°, so 170° to 35° is a 45° change.

### T7. Things that must not fool it

Run T3's command once for each setup:

| Set-up | Expected |
|---|---|
| Brick half out of the view | `brick` FAIL "not a (single, whole) brick", or WARN on size; never a PASS at a wrong spot |
| Two bricks apart | WARN "2 brick-height blobs"; the larger is used |
| Two bricks touching end to end | FAIL or WARN on size (400 mm long is not a brick) |
| Brick standing on its long side | WARN: height and size don't match |
| Brick on a 20° wedge | `brick` WARN with tilt about 20° (the robot refuses over 15°) |
| Your hand above the brick | FAIL or WARN; never a confident wrong position |
| Shiny or black object instead of a brick | low valid pixels or FAIL; note it |

### T8. Both heads at once (interference)

Both heads run, looking at the same brick from different angles. In two terminals at the same time:

```bash
$PY camera_check.py --port port2 --frames 30
$PY camera_check.py --port port3 --frames 30
```

Pass: both meet T3's criteria, and `repeat` is no worse than with one head on its own. If it gets noisier, the two heads interfere. Note it; ifm can set them to different channels.

### T9. Stability

```bash
$PY camera_check.py --port port2 --frames 100
```

Pass: 100/100 frames with no timeouts, and `repeat` under 3 mm.

### T10. Offline replay (no camera)

```bash
$PY camera_check.py --replay t3_centre.npz
```

Pass: the same result as T3. Send me the `.npz` files and I can tune detection without the camera. Frames recorded by brick-vision (`docker compose run --rm camera-capture capture ...`, files in `brick-vision/data/captures/`) also work: `$PY camera_check.py --replay ../data/captures`.

Offline tests of the checker itself: `$PY test_camera_check.py`.

## When can it go on the robot?

When T1 to T3, T5, T6 and T9 pass and T7 behaved as expected for both heads. Then:

1. Mount the head on the wrist, and on the stand for the second camera.
2. Teach the tool point with `teach_tcp.py`.
3. Calibrate with `calibrate_wrist.py`.
4. First run on the robot at `speed_scale 0.2`: `find_and_hover()` only, then look at where it hovers.

## Results log

| Test | Head / port | Distance | Result (PASS / WARN / FAIL) | Numbers (size, height, repeat, x/y, angle) | Notes |
|---|---|---|---|---|---|
| T1 | | | | | |
| T2 | | 600 | | | |
| T3 | | 600 | | | |
| T4 | | 300 / 450 / 600 / 900 / 1200 | | | |
| T5 | | 600 | | | |
| T6 | | 600 | | | |
| T7 | | 600 | | | |
| T8 | both | | | | |
| T9 | | 600 | | | |
