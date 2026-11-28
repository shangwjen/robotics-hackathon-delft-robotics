# Camera tests (no robot)

- `camera_check.py`: checks one O3R head. It covers network, device, frames, table, brick size and height, and repeatability, and prints PASS / WARN / FAIL. It can also save frames and replay them offline, including brick-vision capture files.
- [CAMERA-BENCH-TESTS.md](CAMERA-BENCH-TESTS.md): the bench test plan, tests T1 to T10, with pass criteria and a results log.
- `test_camera_check.py`: offline tests of the checker.

Uses the vision code in `../../VIsion Plugin` (override with `C2R_PLUGIN_DIR`). Reads the camera address from `IFM3D_IP`, like brick-vision.

```bash
python3 camera_check.py --selftest                 # no camera needed
python3 camera_check.py --port port2 --save t3.npz # one brick in view
```

## Guided web page

From this folder run:

```bash
./start-camera-tests.command
```

The browser opens at http://127.0.0.1:8765. Select a test on the left, follow its setup instructions, enter your VPU address, port and measured brick size, and run it. The first run creates a local `.venv` and installs numpy. For physical camera tests, install the camera SDK into that same environment:

```bash
.venv/bin/python -m pip install ifm3dpy==1.6.16
```

Availability of the SDK depends on your Python and operating system; if installation fails, use an environment supported by ifm3dpy. The self-test needs no camera or SDK. Captured frames are stored under `captures/`. The two-head simultaneous test and offline replay have instructions in the guide and remain command-line operations. Movement, rotation and range tests require you to compare the readings manually. Keep the Terminal window open; press Control-C to stop the server.

## Windows setup

Copy the **entire repository**, including `brick-vision/Cameratests` and the sibling `VIsion Plugin` folder at the repository root, to the Windows machine. These folders are local untracked additions until committed or otherwise copied; cloning the current remote alone will not include them. Do not copy a `.venv` from another computer.

1. Install **64-bit Python 3.12** from python.org, including the Python launcher (`py`). Internet access is required for the next step.
2. In `brick-vision\Cameratests`, double-click `setup-windows.bat`. It creates a local `.venv`, installs NumPy and `ifm3dpy`, and checks both imports. If a different `.venv` is already present, rename or remove it before setup.
3. Double-click `start-camera-tests.bat` and leave its window open. Open http://127.0.0.1:8765 if the browser does not open. Choose **Software self-test** first.
4. Connect the O3R VPU over Ethernet and enter the correct IP and head port to run physical tests.

The SDK package publishes Windows x86-64 wheels for Python 3.12. Windows on ARM is not covered by this setup. The page communicates only with the local backend and camera; it does not need npm or Node.js. If the setup fails, retain and review the message in the window. The Windows launcher has not been tested on a Windows computer.
