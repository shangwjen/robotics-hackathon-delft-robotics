# Camera2Motion3 on Ubuntu

The app is in `wrist-brick-alignment/`. It finds bricks with the wrist O3R222 camera and proposes the tool correction. **It never moves the robot.**

## Docker Compose

Run these commands from the repository root in Ubuntu.

```bash
cd Camera2Motion3/wrist-brick-alignment
docker compose up --build
```

Open [http://127.0.0.1:8093/](http://127.0.0.1:8093/). On Windows, start Docker Desktop with WSL integration enabled for Ubuntu and open the page in your Windows browser. The container defaults to live wrist depth on `169.254.139.12`, `port4`. See the [app setup](wrist-brick-alignment/README.md#docker-compose-on-ubuntu-and-wsl2) for other sources and camera overrides.

## Native Ubuntu setup

### 1. Get the code (on the Linux laptop)

```bash
cd ~/robotics-hackathon-delft-robotics        # your clone; or: git clone <repo-url> && cd robotics-hackathon-delft-robotics
git fetch origin
git checkout main
git pull
cd Camera2Motion3/wrist-brick-alignment
```

### 2. One-time system packages

```bash
sudo apt update
sudo apt install -y python3 python3-venv python3-pip
```

Supported: Ubuntu 22.04 (Python 3.10) or 24.04 (Python 3.12), on x86_64 or ARM64.

### 3. Start it

| What | Command |
|---|---|
| Try it without hardware (simulated camera) | `./run.sh` |
| Recorded frames | `./run.sh replay` |
| **Real O3R222 through the VPU** | `./run.sh live 192.168.0.69 port2` |
| Run the tests | `./run.sh test` |
| Optional YOLO cross-check (~1 GB, once) | `./run.sh setup-yolo` |

Then open **http://localhost:8090**. It usually opens by itself. Stop the app with Ctrl+C.

#### What installs automatically

- **First run:** creates `.venv/` inside the folder and installs numpy and OpenCV. This needs internet once.
- **First `./run.sh live`:** installs **ifm3dpy** into the same `.venv`. ifm publishes ready-built Linux wheels for Python 3.9–3.13 (x86_64 and ARM64), and they already contain the ifm3d C++ libraries. You don't need `apt install ifm3d`, a build, or ROS.
- **YOLO** is not installed automatically. Run `./run.sh setup-yolo` if you want it. Without it the app runs and shows "YOLO cross-check off".
- If the laptop has **no internet**, pre-install on a machine with the same Ubuntu and copy the whole `.venv/` folder over.

### 4. Network to the camera (once per laptop)

The VPU is at `192.168.0.69` by default. Give the laptop's Ethernet port an address in the same subnet:

```bash
nmcli con add type ethernet ifname <eth-port> con-name o3r ipv4.method manual ipv4.addresses 192.168.0.10/24
nmcli con up o3r
ping 192.168.0.69
```

`ip -br link` lists the port names. If the robot controller uses the same Ethernet port, use a second port or a USB-Ethernet adapter for the VPU. The robot is on 192.168.137.x.

In the page, the header must say **LIVE CAMERA · connected** with frames counting. If it shows `XMLRPC Timeout - can you ping the sensor?`, the network in step 4 isn't set up yet.

### 5. Before trusting robot coordinates

Copy your measured files into `wrist-brick-alignment/config/`:

- `calib_wrist.json`: the wrist calibration (flange to camera)
- `tcp.json`: the suction-tool TCP

Without them, live results are refused on purpose. Full details are in `wrist-brick-alignment/README.md`. The step-by-step real-camera test is in `wrist-brick-alignment/docs/CAMERA-TEST-PROCEDURE.md`.
