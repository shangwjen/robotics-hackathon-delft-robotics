# Brick Pile Inspector — Ubuntu and WSL

This page shows the live O3R 3D amplitude image and uses OpenAI to propose outlines for visible bricks. It uses the matching XYZ frame to report an estimated 3D point for each outline where enough valid depth is available. It does not control the robot.

## 1. What you need

- Ubuntu, or Ubuntu running under WSL 2 on Windows, with a supported 64-bit Python 3.10–3.13 installation and internet access.
- The repository checked out on that computer, including the `brick-vision` folder.
- An O3R222 head connected to an OVP811 VPU. Power the VPU and connect the computer to its Ethernet port. Set the correct camera head to **RUN** using ifm Vision Assistant.
- A working OpenAI API key, billing, and access to `gpt-6.2-sol` (the default model).

The repository documents `169.254.139.12` as the VPU address for one setup. It can change; use your VPU's actual IP. If you are using WSL, Ubuntu must be able to reach the VPU, not just Windows.

## 2. Get the current code

Open an Ubuntu terminal. If you have already cloned the repository, go to it and pull the latest code:

```bash
cd /path/to/robotics-hackathon-delft-robotics
git pull
cd brick-vision
```

Replace `/path/to/` with the location on your computer. For example, a repository in a Windows user's Downloads folder is normally under `/mnt/c/Users/<Windows-user>/Downloads/` in WSL. A Linux checkout might be under `~/robotics-hackathon-delft-robotics`.

## 3. Install the system prerequisites

Run once on Ubuntu:

```bash
sudo apt update
sudo apt install python3 python3-venv python3-pip
```

The launcher will create a separate `.venv-pile` environment and install the project's Python packages. The first installation needs internet access; later starts also check the requirements. If the camera SDK cannot be installed, check the Python version and CPU architecture against the available `ifm3dpy` wheels.

## 4. Set the address and API key

In the same terminal, from `brick-vision`:

```bash
export IFM3D_IP=169.254.139.12
read -rsp 'OpenAI API key: ' OPENAI_API_KEY; echo
export OPENAI_API_KEY
```

Replace the IP if necessary. Paste your key at the prompt and press Enter; it will not be displayed. Do not share the key or commit it to Git. These settings apply to the current terminal session. The application reads `OPENAI_API_KEY` from the environment; it does not automatically read the `Secret/secret` file.

Optionally choose a different vision-capable model supported by your account:

```bash
export OPENAI_VISION_MODEL=gpt-6.2-sol
```

## 5. Start the page

```bash
./start-pile-ubuntu.sh
```

Leave the terminal running. In a browser on the same computer open:

**http://127.0.0.1:8090**

For WSL, try **http://localhost:8090** in the Windows browser. If it doesn't open, check WSL networking and the terminal for errors. Press **Ctrl+C** in the terminal to stop the server.

## 6. Capture and analyze

1. Confirm the page says the VPU is connected and a 3D head appears in the selector. Select the port for the O3R222, such as `port2`.
2. Aim the head at the brick pile. The **Live amplitude view** should update. Do not run another camera capture program against the same head during this test.
3. Click **Capture & analyze with OpenAI**. One matching amplitude/XYZ/confidence frame is frozen. The amplitude image is sent to OpenAI; the raw depth data remains local. API usage may incur charges.
4. Wait for the results. Review the original, proposed brick outlines, and review image. Brick numbers apply only to this capture; outlines and the visible count are unverified model proposals.
5. Click **Download JSON**, or find the saved files under `brick-vision/data/pile/<capture-id>/` on the computer running the server:

   - `frame.npz`: captured camera arrays.
   - `01-pile.png`: amplitude image.
   - `02-bricks.png`: proposed outlines.
   - `03-candidate.png`: review image; no pick is automatically selected.
   - `result.json`: proposed count, numbered outlines, and available XYZ values.

The XYZ values are median valid points inside proposed outlines, in **metres in the O3R output/user frame**. They are not necessarily brick centres or robot-base coordinates. If depth is insufficient, coordinates are omitted. The setup of `extrinsicHeadToUser` affects the frame. The app does not verify 3D clearance, calculate a safe robot pick, or issue robot commands.

## If something doesn't work

- **No VPU connection:** check power, Ethernet, the computer's IP/subnet, the VPU address, and WSL routing if applicable. The camera head plugs into the VPU, not into the computer as a webcam.
- **No live frame:** select the correct 3D head and check that its port is in RUN state. Close other applications using that camera head.
- **OpenAI request fails:** check internet access, `OPENAI_API_KEY` in this terminal, API billing, and access to the chosen model. Do not paste the key into support messages.
- **No coordinates:** the outline may contain too few valid depth points. Change the view or inspect the raw frame. A detected outline is not proof of a correctly measured brick.

The page and mock capture have been tested, but the full workflow has not been validated with a physical O3R222 and live OpenAI response. Inspect every result before using it for any physical task.
