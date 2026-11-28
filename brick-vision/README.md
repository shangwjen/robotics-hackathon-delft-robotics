# Brick vision

Capture XYZ point clouds from an ifm O3R system or replay photos through interchangeable detectors, then compare observed placements to the paving plan. This CPU-only Compose project runs independently of the robot simulators.

## Connect the OVP811 and O3R cameras

The O3R222 and O3R225 are camera heads. Connect each head to the OVP811 with its HFM/FAKRA camera cable. Power the OVP811 with a suitable 24 V supply and connect the laptop's Gigabit Ethernet adapter to the OVP811 `ETH0` port. The camera heads do not connect directly to Windows as USB cameras. Changing the head wiring requires an OVP reboot.

This OVP811 is currently reachable at the link-local address `169.254.139.12`. The checkout is configured with that address. Leave the dedicated Windows Ethernet adapter on automatic addressing for this initial direct connection and verify it from PowerShell:

```powershell
ping 169.254.139.12
```

Link-local addresses can change. For a permanent installation, configure a static OVP address with Vision Assistant. The OVP factory address on `ETH0` is `192.168.0.69/24`; when using that address, configure the dedicated Windows adapter with:

- IP address `192.168.0.10`
- Subnet mask `255.255.255.0`
- Gateway and DNS left empty

If another Windows adapter already uses `192.168.0.0/24`, disconnect it during static-IP setup or select a distinct subnet.

Install the current **ifm Vision Assistant** for Windows. Use **Find sensor**, or connect manually to the O3R at `169.254.139.12`. Open **Port settings**, select **Set all ports to RUN state**, and confirm that both heads produce a 3D view. This initial GUI check also reveals which physical OVP ports belong to the O3R222 and O3R225.

Copy `.env.example` to `.env` in this directory. Keep the default IP or update it if the OVP was reconfigured:

```text
IFM3D_IP=169.254.139.12
```

Build the image and test the VPU plus every connected 3D stream. The base image is pinned to the official Docker Hub `python:3.11.18-slim-bookworm` release:

```sh
docker compose build
docker compose run --rm --build camera-check
```

If Docker reports `error getting credentials` while loading the public Python image, bypass the broken desktop credential helper with a temporary anonymous configuration. From WSL or a Linux shell:

```sh
export DOCKER_CONFIG="$(mktemp -d)"
printf '{"auths":{}}\n' > "$DOCKER_CONFIG/config.json"
docker pull python:3.11.18-slim-bookworm
docker compose run --rm --build camera-check
```

From Windows PowerShell:

```powershell
$brickDockerConfig = Join-Path $env:TEMP "docker-public-$([guid]::NewGuid())"
New-Item -ItemType Directory -Path $brickDockerConfig | Out-Null
Set-Content (Join-Path $brickDockerConfig 'config.json') '{"auths":{}}'
$env:DOCKER_CONFIG = $brickDockerConfig
docker pull python:3.11.18-slim-bookworm
docker compose run --rm --build camera-check
```

This configuration is only active in that terminal and contains no credentials. Open a new terminal to return to the normal Docker Desktop configuration.

The check prints the OVP model, firmware, connected 2D and 3D physical ports, their PCIC TCP ports, and whether every 3D stream can be reached. OVP physical ports `port0` through `port5` normally stream on TCP ports `50010` through `50015`.

Capture one frame from every connected 3D head:

```sh
docker compose run --rm --build camera-capture
```

### Open the live camera dashboard

The dashboard runtime is Python-only. The HTML, CSS, and browser JavaScript are served by Python's standard HTTP server; Node.js and npm are not installed or used.

Start the long-running web service instead of the one-shot capture command:

```sh
docker compose up --build camera-web
```

Then open [http://localhost:8080](http://localhost:8080). The dashboard automatically lists every 2D and 3D physical port reported by the OVP. A 3D port shows its live grayscale camera/amplitude image, colorized radial-distance image, and a downsampled interactive XYZ point cloud. If a separate 2D head is connected, its port shows the JPEG camera feed. Drag the point cloud to rotate it, use the mouse wheel to zoom, and use the port buttons to switch heads.

### Run camera bench tests from the dashboard

Open the **Camera bench** panel at [http://127.0.0.1:8080/](http://127.0.0.1:8080/). Start with **Software self-test** to verify the detector with simulated data. For a physical check, select a 3D port, place one flat brick in view, enter its measured dimensions in millimeters, and run **T3 — One brick**. The log reports frame quality, table fit, detection measurements and repeatability. Select the run in the history to inspect its captured preview and outline in the point cloud.

Physical tests consume fresh frames from the same streams the dashboard uses. Run one test at a time. T8 collects from two selected 3D ports concurrently. For T4–T7, change the setup between runs as described in the [bench test guide](Cameratests/CAMERA-BENCH-TESTS.md) and compare the logged measurements in the run history.

Bench results and previews are saved under `data/bench/` and survive container restarts. **Keep raw frames for replay** also saves the full capture. Use T10 to replay a saved capture or an existing `.npz` placed in `data/captures/` or `Cameratests/`. A legacy capture with XYZ and confidence still supports detection, depth and the point cloud. Amplitude is available when it was recorded in the capture.

### Dashboard configuration

The service binds only to Windows localhost by default. To use a different local browser port, set `BRICK_VISION_WEB_PORT`, for example:

```powershell
$env:BRICK_VISION_WEB_PORT = 8081
docker compose up --build camera-web
```

The browser polls two local endpoints that are also available to other components on the laptop:

- `GET /api/status` lists the connected physical ports, stream type, PCIC port, frame rate, age, and errors.
- `GET /api/frame?port=port0` returns the latest preview and, for a 3D port, downsampled metric XYZ points encoded as little-endian `float32` plus amplitude intensity.

Do not run `camera-capture` and `camera-web` against the same head while first testing the setup. Stop the dashboard with `Ctrl+C`, or run it in the background with `docker compose up -d --build camera-web` and inspect it with `docker compose logs -f camera-web`.

If Docker networking cannot reach the link-local camera address, run the same service directly on Windows with Python 3.11. From the `brick-vision` directory:

```powershell
py -3.11 -m venv .venv
& .\.venv\Scripts\python.exe -m pip install -r requirements.txt
$env:IFM3D_IP = "169.254.139.12"
& .\.venv\Scripts\python.exe -m brick_vision.web_ui --host 127.0.0.1 --port 8080
```

Open [http://localhost:8080](http://localhost:8080). This path uses the Windows network adapter directly and does not involve Docker's bridge network or Node.js. Windows Firewall may ask once whether Python may access the private Ethernet network; permit only the private-network scope used by the OVP.

Captures are written to `data/captures/`. Each compressed `.npz` file contains four NumPy arrays named `xyz`, `distance`, `amplitude`, and `confidence`. `xyz` is an organized point cloud in the camera's coordinate frame. Capture multiple frames or one physical 3D port with:

```sh
docker compose run --rm --build camera-capture capture --output /data/captures --frames 30
docker compose run --rm --build camera-capture capture --output /data/captures --port port2 --frames 1
```

Docker Desktop's normal bridge network can initiate the TCP connections to the OVP. The Compose setup therefore uses the explicit OVP IP and does not depend on sensor discovery broadcasts. No Windows camera driver or USB device forwarding is involved.

This capture command is the hardware-ingestion stage. It records raw data without classifying bricks. Before computing paving progress, calibrate a rigid transform from each camera coordinate frame to `brick_layout`, crop the point cloud to the bedding region, estimate the bed plane, cluster points above that plane, fit brick-sized oriented boxes, and feed those poses to the existing slot matching and temporal confirmation code. Record each head separately during calibration because the O3R222 and O3R225 have different fields of view.

```mermaid
flowchart LR
    A[O3R XYZ frames] --> B[Plane removal and clustering]
    B --> D[Metric center, size and yaw]
    E[Camera-to-layout calibration] --> D
    D --> F[Target matching]
    G[Versioned paving layout] --> F
    F --> H[Per-frame placement and progress]
    H --> J[Optional labeled evaluation]
```

## Compare image detectors on hand-placed bricks

From this directory, put photos into `data/photos/` and run the following. You can also pass a single image path. Each run requires a new output directory.

```sh
docker compose build
docker compose run --rm vision /data/photos --detector gray --detector edges --output /data/runs/photo-trial
```

You can also run locally with Python 3.11. Install `requirements.txt`, replace `docker compose run --rm vision` with `python -m brick_vision`, and use paths relative to this directory, such as `data/photos`.

`gray` looks for low-saturation, light brick tops. `edges` searches for closed, four-sided outlines. Both are classical CV baselines. Each writes JPEG overlays and per-image JSON reports to its own subdirectory. The shared `summary.json` gives per-frame candidate counts, detector latency and any available progress and evaluation metrics.

The repository's `work/testing_data/brictures.7z` is a useful starting set. Extract its JPGs into `data/photos/` using your archive utility. These handheld photos include stacked bricks and changing viewpoints. Use the overlays to inspect detections there, then collect fixed-camera images for metric evaluation.

## Measure image-based placement and progress on the ground

1. Fix a camera above the work area. Keep its position, crop, resolution and focus fixed during the trial. Place four measured reference points around the area at the height of the **brick tops**. Use the paving layout's origin and positive X and Y directions. Mark each point in the decoded image, following the same perimeter order in both coordinate lists. If you correct lens distortion, use corrected images for calibration and replay.
2. Save the following structure as `data/calibration.json`. Replace the example pixel coordinates, metric coordinates, resolution and height with your measurements. Save a new calibration after moving the camera, changing the image geometry or changing the working top plane.

```json
{
  "frame_id": "brick_layout",
  "image_size_px": [1920, 1080],
  "brick_top_z_m": 0.08,
  "image_points_px": [[300, 200], [1600, 220], [1720, 940], [200, 910]],
  "top_plane_points_xy_m": [[0, 0], [1.2, 0], [1.2, 0.8], [0, 0.8]]
}
```

3. Capture an empty bed, then isolated bricks, correct placements, offset and rotated placements, tight joints and temporary occlusions. Save images as `0001.jpg`, `0002.jpg` and so on. The pipeline reads a directory in filename order. Run the two detectors on the same images.

```sh
docker compose run --rm vision /data/photos --calibration /data/calibration.json --confirmations 2 --detector gray --detector edges --output /data/runs/placement-trial
```

The default plan is the same [paving layout](../husky-gofa/config/brick_layout.yaml) and slot IDs used by Husky/GoFa. Pass `--layout /data/layout.yaml` for another compatible layout file. Start by labeling a small patch inside the layout using its existing slot IDs. The blue outlines in the overlays show targets within the calibrated region. Yellow marks detector candidates, green marks aligned detections and red marks misaligned matches. Candidate poses include layout X/Y in metres and yaw in degrees. A rectangle's yaw is periodic over 180° and a square's over 90°.

By default, alignment requires the expected brick type, a center within 15 mm and a yaw within 12°. These are starting values for the trial and can be overridden. Only a fitted brick within the 45 mm association radius can match a slot. The progress fraction counts confirmed aligned slots against the full plan. Unseen or unconfirmed slots are unknown. A missing detection clears the consecutive-frame confirmation, so the progress estimate can fall after an occlusion or removal. Use the fraction together with the covered and unknown counts.

## Score the same image trial across models

Add `--labels /data/labels.json` to a calibrated run. The file maps each labeled filename to all visibly aligned target IDs in the calibrated area. Use an empty list for a labeled image with zero aligned slots. Unlisted images are excluded from scoring.

```json
{
  "0001.jpg": [],
  "0002.jpg": ["R00C01"],
  "0003.jpg": ["R00C01", "R00C03"]
}
```

Compare aligned-slot precision, recall, count error and detector latency in the summary. Slot scores use each frame's alignment before temporal confirmation so that detector quality can be compared independently of the chosen confirmation window. For supervised training, annotate visible top faces separately and split by capture session so similar frames stay on the same side of the train and test split.

## Add a learned detector or a live source

Implement a detector callable in [detectors.py](brick_vision/detectors.py) and register it in `DETECTORS`. It receives a BGR image and returns a list of NumPy arrays, one per visible top face, with four convex perimeter points in original image pixels. Load weights once per run. A top-face instance segmentation or corner-keypoint model can supply these corners, including for touching bricks. Supply trained weights and runtime dependencies with the new adapter. The calibrated geometry, evaluation and progress code can then run the same trial against it.

For fixed-camera capture, start with recorded frames and add a camera input to the same stages once detection quality is established. For a moving ROS camera, use `Image`, `CameraInfo` and the camera-to-layout TF at image capture time to project corners onto the top plane. The existing [paving camera node](../husky-gofa/pick_and_place/paving_camera.py) shows that integration point. A live progress consumer should also track observation age and explicit visibility. Multi-height stacks need depth or separate plane estimates.

Run the synthetic replay regression with `docker compose run --rm --entrypoint python vision -m unittest discover -s tests`.

### Brick pile inspector (Ubuntu, WSL, or an Ubuntu VM on Mac)

For the Docker-free setup, including an Ubuntu VM with direct camera Ethernet on a Mac, see [PILE-INSPECTOR-README.md](PILE-INSPECTOR-README.md).

This separate local page captures one synchronized 3D amplitude/XYZ/confidence frame from the O3R head. It sends the amplitude image to OpenAI (default `gpt-6.2-sol`; override with `OPENAI_VISION_MODEL`) for proposed brick and obstacle outlines; raw depth stays on the computer. It saves `frame.npz`, the original amplitude image, the outlined image, a review image, and a JSON report in `data/pile/`, and offers a JSON download in the page. JSON includes a count and per-capture numbers for unverified visible proposals, pixel outlines, and median valid depth points in the O3R user frame (metres); these IDs are not tracked across captures. Image-space spacing and median interior XYZ are **not** verified physical clearance, a calibrated brick pose, or robot commands. Occlusions remain unknown.

On Ubuntu with Python 3.10–3.13 and a compatible `ifm3dpy` wheel, from `brick-vision`:

```bash
sudo apt install python3-venv python3-pip
export IFM3D_IP=169.254.139.12  # adjust for the actual VPU
read -rsp 'OpenAI API key: ' OPENAI_API_KEY; echo
export OPENAI_API_KEY
bash start-pile-ubuntu.sh
```

Open http://127.0.0.1:8090 (or localhost:8090 from Windows for WSL). The first launch installs `requirements-pile.txt`; internet and an OpenAI API account with billing are required. The 3D head must be in RUN state. Avoid running another capture application against the same head simultaneously. The API key stays in the server environment and the amplitude image is sent to OpenAI only when you click the analysis button. Verify the frame, detections, and camera coordinate frame; the estimated median is not necessarily the brick centre. Model outlines are unverified and may be misplaced; the app does not automatically select a pick candidate. When depth is insufficient, no coordinate is reported. Real camera and live OpenAI integration have not yet been verified.
