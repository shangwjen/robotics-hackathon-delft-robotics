# M1013 on a Linux laptop (real robot)

Use this when you want to drive the **real** Doosan M1013 from a Linux laptop.

**Why Linux:** the controller rejects logins that come through Docker Desktop's network on a Mac. The pendant then shows *"Client T/P authentication failed"*, and the log shows `Connecting failure.. retry`. On Linux the container shares the laptop's own network, so the controller sees the laptop's real IP.

> **Status:** these steps haven't been tested on a Linux laptop yet. If something fails, send the output.

You need:

- Ubuntu 22.04 or 24.04 (other distros also work if they run Docker Engine), Intel/AMD or ARM.
- Wi-Fi for the setup. The build downloads about 3 GB.
- An Ethernet port, or a USB-Ethernet adapter.
- About 15 GB of free disk space.

---

## 1. Get the code

```bash
git clone -b doosan-m1013 https://github.com/shangwjen/robotics-hackathon-delft-robotics.git
cd robotics-hackathon-delft-robotics/doosan
chmod +x run.sh
```
✅ `ls` shows `run.sh`, `docker-compose.yml`, `docker-compose.linux.yml`, `docker/`, `ros2_ws/` and `docs/`.

## 2. Install Docker (once)

```bash
curl -fsSL https://get.docker.com | sudo sh
sudo usermod -aG docker $USER
```
Then **log out and back in**, or reboot.

✅ Check:
```bash
docker run --rm hello-world      # prints "Hello from Docker!"
docker compose version           # must be v2.24 or newer
```
❌ `permission denied ... docker.sock`: you haven't logged out and back in yet.

## 3. Build the image (once, on Wi-Fi, 15 to 30 min)

```bash
./run.sh build
```
✅ It ends without a red error, and `docker images` lists `m1013-ros   jazzy`.

The build also pulls Doosan's emulator. That only matters for the simulator, so you can ignore it if it fails on an ARM laptop.

## 4. Wire the laptop to the controller

1. Plug the Ethernet cable from the laptop into the robot controller. Unplug the Mac.
2. Go to **Settings → Network → Wired → ⚙ → IPv4**:
   - Method: **Manual**
   - Address `192.168.137.51`, Netmask `255.255.255.0`
   - **Leave Gateway empty**, so the internet keeps using Wi-Fi.
3. Turn Wired off and on again.

Or from a terminal. Replace `eth0` with your port's name from `ip link`, often something like `enp0s31f6` or `enx...`:
```bash
nmcli con add type ethernet ifname eth0 con-name robot ipv4.method manual ipv4.addresses 192.168.137.51/24
nmcli con up robot
```

✅ Check:
```bash
ip -4 addr | grep 192.168.137          # shows inet 192.168.137.51/24
ping -c3 192.168.137.100               # replies with a time in ms
timeout 3 bash -c '</dev/tcp/192.168.137.100/12345' && echo "port 12345 open"
```
❌ No replies: check the cable and the port name, and that the controller is on.

## 5. Test the driver from the command line (no panel yet)

Safety first:
- E-stop in reach.
- Nobody inside the robot's reach.
- Pendant on the main screen, set to accept external control the way your cell requires.

```bash
./run.sh real 192.168.137.100
```
The first time, Docker recreates the container in host-network mode. That is automatic, and comes from `docker-compose.linux.yml` (every `./run.sh` command on Linux uses it, so this happens only once).

✅ **It worked** if, after about 10 s:
- no `Connecting failure.. retry` lines keep repeating;
- the pendant shows **no** "Client T/P authentication failed" warning;
- in a **second terminal**, `./run.sh status` shows joint angles that match the pendant.

❌ **Still `Connecting failure`:** Docker's network is no longer the problem, so the controller is refusing the external client. Check on the pendant that external (remote) control is enabled, that no other PC or DART Studio is connected, and restart the controller. Then send the output.

Press **Ctrl+C** to stop the driver before going on.

## 6. Open the control panel

```bash
./run.sh gui 192.168.137.100
```
Open **http://localhost:8080** in the browser. It opens by itself if `xdg-open` works.

`./run.sh gui` also starts the emulator, so the panel can drive both the simulator and the real robot. Switch with the **Simulator / Real robot** choice in the panel: when it differs from what's connected, the button reads **Switch to real robot** (or **Switch to simulator**). Pressing it stops any jog or move, stops the running driver and connects to the other one, with no restart of `./run.sh gui`. Switching to the real robot still asks for confirmation.

Then follow **Part B, steps 3 to 9** in [M1013-control-panel.md](M1013-control-panel.md):

1. **Test connection**, then **Connect**. The header shows **Connected** and **REAL ROBOT**.
2. If the state is SAFE_OFF, press **Servo on / reset**. ✅ The state goes to STANDBY.
3. First move: tick **Relative**, set J1 = **5**, Speed **10**, and press **Move**. ✅ The robot turns 5°.
4. Jog at 5 %, then Vacuum ON and OFF.

⚠ **Don't press "Home values" as the first move.** The robot may be far from home (J3 was about −144° on the pendant), so it would sweep a big arc. Use small relative moves first.

**STOP** (or the **Esc** key) stops the robot at any time. The e-stop always wins.

---

## What's different from the Mac

| | Mac (Docker Desktop) | Linux laptop |
|---|---|---|
| Container network | NAT, so the controller sees `172.18.x.x` and rejects the login | **Host network**: the controller sees `192.168.137.51` |
| Extra file used | none | `docker-compose.linux.yml`, picked up automatically by every `./run.sh` command |
| Panel address | http://localhost:8080 | http://localhost:8080 (only on this laptop) |
| Simulator | `./run.sh sim` / `brick` | Works on Intel/AMD laptops. The emulator is Intel-only. Reached at `127.0.0.1:12345` |
| Sim ↔ real | Real robot not reachable | Switch in the panel, no restart |

On Linux there is **one network for both**: the `ros` container always uses the host network, and the emulator's port 12345 is published on the laptop's `127.0.0.1`, so the driver reaches the simulator there. `./run.sh gui` (with or without an IP) works for both targets; switch in the panel. `./run.sh brick` is still optional: run it when you want the full brick scene with a clean emulator restart (the panel also starts the brick scene itself when you connect to the simulator, once `./run.sh brick` has built it).

## Troubleshooting

| You see | Do this |
|---|---|
| `ports: !reset` or a "yaml: unknown tag" error | Docker Compose is too old: `sudo apt install docker-compose-plugin`, or rerun the get.docker.com script |
| `permission denied ... docker.sock` | Log out and back in after `usermod` |
| `ping` fails | Wrong port in nmcli (`ip link`), cable, or IP. The laptop must be on `192.168.137.x/24` |
| `Connecting failure.. retry` on Linux | Controller side: external control off, another client connected, or the controller needs a restart |
| `address already in use` on 8080 | Another program uses 8080. Run `./run.sh stop`, or start with `./run.sh gui 192.168.137.100 --http-port 8081` |
| Browser doesn't open | Open http://localhost:8080 yourself |

How the connection works, step by step: [CONNECTING.md](CONNECTING.md).

When something goes wrong, send the newest file in `ros2_ws/gui_logs/` and the terminal output.
