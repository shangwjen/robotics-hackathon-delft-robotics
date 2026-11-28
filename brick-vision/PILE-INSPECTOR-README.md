# Brick Pile Inspector on Ubuntu, WSL, and Mac

This page shows the live O3R 3D amplitude image and uses OpenAI to propose outlines for visible bricks. It uses the matching XYZ frame to report an estimated 3D point for each outline where enough valid depth is available. It does not control the robot.

## Run on a Mac with Ubuntu

Run the inspector inside an Ubuntu VM and connect it directly to the OVP over Ethernet. The pinned [ifm3dpy 1.6.16 release](https://pypi.org/project/ifm3dpy/1.6.16/#files) provides Linux ARM64 and x86-64 wheels. Use Ubuntu 24.04 ARM64 on Apple Silicon or Ubuntu 24.04 AMD64 on an Intel Mac. Ubuntu 24.04 provides Python 3.12.

1. Create a VM in UTM using an Ubuntu 24.04 ISO for your Mac's CPU. Ubuntu Desktop lets you open the inspector in the guest browser. See [Ubuntu ARM64 images](https://cdimage.ubuntu.com/releases/24.04/release/), [Ubuntu AMD64 images](https://releases.ubuntu.com/24.04/), and the [UTM Ubuntu installation guide](https://docs.getutm.app/guides/ubuntu/).
2. Keep a **Shared** network adapter in the VM for package downloads and OpenAI access. With the VM powered off, add a second adapter in **Bridged** mode and select the Mac's physical Ethernet or USB Ethernet adapter connected to the OVP. See the [UTM Apple Virtualization network settings](https://docs.getutm.app/settings-apple/devices/network/) or [UTM QEMU network settings](https://docs.getutm.app/settings-qemu/devices/network/network/).
3. Inside Ubuntu, run `ip -br link` and `ip -br addr` to identify the camera-facing interface. If it already has an address on the VPU's subnet, continue to the Ubuntu setup below. For a VPU at `169.254.139.12`, the following example adds an unused link-local address to the bridged interface for the current boot. Replace `enp0s2` with the actual interface and leave the default route on the shared adapter.

   ```bash
   CAMERA_IF=enp0s2
   sudo ip link set dev "$CAMERA_IF" up
   sudo ip addr add 169.254.139.10/16 dev "$CAMERA_IF"
   ip route get 169.254.139.12
   ```

   Check that the route shows the camera-facing interface. If the VPU instead uses `192.168.0.69/24`, use an unused address in that subnet, such as `192.168.0.10/24`, and check the route to `192.168.0.69`.
4. Follow the Ubuntu steps below from inside the VM. Open [http://127.0.0.1:8090/](http://127.0.0.1:8090/) in the Ubuntu browser.

To open the page in the Mac browser, forward the port over SSH. With SSH running in Ubuntu (`sudo apt install openssh-server`), find the VM's shared-network IP using `ip -br addr`. Run this from a separate **Mac** terminal and keep the SSH session open.

```bash
ssh -N -L 127.0.0.1:8090:127.0.0.1:8090 ubuntu-user@VM_SHARED_IP
```

Replace `ubuntu-user@VM_SHARED_IP` with your Ubuntu username and the VM's shared-network address. Open [http://127.0.0.1:8090/](http://127.0.0.1:8090/) on the Mac.

## 1. What you need on Ubuntu or WSL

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

The launcher creates a separate `.venv-pile` environment and installs the project's Python packages. The first installation needs internet access. For a fresh environment, set `BRICK_VISION_PYTHON=python3.12` before launch if your default `python3` is outside the supported range and Python 3.12 is installed.

## 4. Set the address and API key

In the same terminal, from `brick-vision`:

```bash
export IFM3D_IP=169.254.139.12
read -rsp 'OpenAI API key: ' OPENAI_API_KEY; echo
export OPENAI_API_KEY
```

Replace the IP if necessary. Paste your key at the prompt and press Enter. The terminal hides what you type. These settings apply to the current terminal session. You can start the live camera preview with just `IFM3D_IP`. To enable analysis later, export the key and restart the inspector.

Optionally choose a different vision-capable model supported by your account:

```bash
export OPENAI_VISION_MODEL=gpt-6.2-sol
```

## 5. Start the page

```bash
bash start-pile-ubuntu.sh
```

Leave the terminal running. In a browser on the same computer open:

**http://127.0.0.1:8090**

For WSL, use **http://localhost:8090** in the Windows browser. Press **Ctrl+C** in the terminal to stop the server.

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
