# Doosan M1013 simulator (Mac, Docker, ROS 2)

Simulates a Doosan M1013 on a Mac with Apple Silicon, then drives the real robot with the same code.

* **ROS 2 Jazzy** + Doosan's official [doosan-robot2](https://github.com/doosan-robotics/doosan-robot2) driver, in Docker.
* **MuJoCo** physics simulation (Doosan's `dsr_mujoco` package) with a Robotiq 2F-85 gripper.
* **Doosan virtual controller** (emulator) in a second container, so the simulator runs the real controller software.
* Windows (MuJoCo, RViz) appear in your browser at <http://localhost:6080/vnc.html>.

Your program uses Doosan's Python API (`movej`, `movel`, ...). It talks to the emulator in simulation and to the real controller on the robot, with no code changes.

## One-time setup

1. Install [Docker Desktop for Mac](https://www.docker.com/products/docker-desktop/) and start it.
2. In Docker Desktop: **Settings > General**, turn on **Use Rosetta for x86_64/amd64 emulation on Apple Silicon** (needed for Doosan's emulator).
   **Settings > Resources**: give Docker at least 6 CPUs and 8 GB memory.
3. In Terminal, in this folder:
   ```bash
   ./run.sh build
   ```
   The first build downloads and compiles everything and takes 15 to 30 minutes.

## Simulation

```bash
./run.sh sim      # terminal 1: starts emulator + MuJoCo + RViz, opens the browser desktop
./run.sh demo     # terminal 2: Doosan's pick-and-place demo
./run.sh stop     # when done
```

## Brick pick-and-drop

A suction tool on the flange picks a 20 x 10 x 8 cm brick from one table and drops it on another.

```bash
./run.sh brick    # terminal 1: builds the package, resets and starts the brick scene
./run.sh pick     # terminal 2: runs the pick-and-drop task
```

* Task settings (positions, speeds, vacuum output): `ros2_ws/src/m1013_brick/config/brick_task.yaml`
* Scene layout (tables, brick): `ros2_ws/src/m1013_brick/mujoco/brick_scene.xml`. Keep it in sync with `brick_task.yaml`.
* Tool length is 150 mm in both `mujoco/suction_tool.xml` and `brick_task.yaml` (`tool_length_mm`). Change both together.
* The brick stays on the drop table after a run; `./run.sh brick` resets the scene.
* The same `brick_pick_drop.py` drives the real robot: start `./run.sh real <IP>`, then `./run.sh pick` (start with `speed_scale: 0.2`).

## Real robot

> **Use a Linux laptop for the real robot.** From a Mac, the controller rejects the login ("Client T/P authentication failed") because of Docker Desktop's network. Step by step: [docs/LINUX.md](docs/LINUX.md). How the panel connects to the controller, and where it can break: [docs/CONNECTING.md](docs/CONNECTING.md).

1. Connect your Mac to the robot controller with an Ethernet cable. Give the Mac's Ethernet port a fixed IP on the controller's network, for example `192.168.137.50`, subnet `255.255.255.0` (System Settings > Network > Ethernet > Details > TCP/IP > Manually).
2. Check `ping 192.168.137.100` works (use your controller's IP if different).
3. On the teach pendant, put the robot in a state that accepts external commands, and keep the emergency stop within reach.
4. Run:
   ```bash
   ./run.sh real 192.168.137.100
   ```

If your controller runs software version **3.x**, rebuild once with `DRCF_VER=3 ./run.sh build` (the default build is for 2.x).

## Control panel (live log + simple commands)

A browser panel for watching and driving the robot by hand, for the simulator and the real robot. It is separate from the brick program.

```bash
./run.sh gui                    # opens http://localhost:8080
./run.sh gui 192.168.137.100    # same, with your real controller's IP filled in
```

1. Pick **Simulator** or **Real robot** (and the IP), press **Test connection**, then **Connect**. Connect starts the Doosan driver; if one is already running (`./run.sh brick`, `./run.sh real`), the panel attaches to it instead. To change target, pick the other one: the button becomes **Switch to real robot** / **Switch to simulator** and swaps the driver without restarting the panel (on Linux; the Mac can't reach the real robot).
2. **Reset** after power-up or a protective stop. **Jog** moves while you hold a button. **Move to a position**: press **Use current**, change a value, press **Move** (or tick *Relative*). **Vacuum ON / OFF** switches control box output 12.
3. **STOP** (or the Esc key) sends a quick stop. It does not replace the emergency stop.

The **Command status** box shows every command with a countdown and ends in OK, FAILED or TIMEOUT. The **Live log** shows the controller's answers, the driver's output, ROS messages, alarms and state changes. Each session's log is saved in `ros2_ws/gui_logs/`.

Real-robot speed limits (enforced by the panel): joints 20 deg/s, linear 50 mm/s, jog 10%. To change limits or timeouts, add options after the IP, for example `./run.sh gui 192.168.137.100 --real-joint-vel 30 --timeout 8` (see `python3 ros2_ws/tools/robot_gui/robot_gui.py --help` inside `./run.sh shell`).

Scripts can drive the panel over HTTP: see [docs/REST-API.md](docs/REST-API.md). From Python, call plain functions instead (`import m1013_api as robot; robot.move_by(dz=-20)`): see [docs/FUNCTION-API.md](docs/FUNCTION-API.md).

The first `./run.sh gui` after this update restarts the `ros` container once to open port 8080.

## Quick start: control the simulator and the real robot from the panel

One browser panel (http://localhost:8080) drives both the **simulator** (Doosan's emulator plus the MuJoCo view) and the **real M1013**. You switch between them inside the panel.

> Real robot: **Linux laptop only.** From a Mac, the controller rejects the login (see [docs/LINUX.md](docs/LINUX.md)).
> The in-panel switch is new and hasn't been tried on the emulator or the robot yet. If it misbehaves, use the two-terminal way (option B).

### Once per laptop

```bash
git clone -b doosan-m1013 https://github.com/shangwjen/robotics-hackathon-delft-robotics.git
cd robotics-hackathon-delft-robotics/doosan
./run.sh build          # 15–30 min, needs internet
./run.sh brick          # builds the brick scene once. Check MuJoCo at http://localhost:6080/vnc.html, then Ctrl+C
./run.sh stop
```
The panel only shows the MuJoCo brick scene after `./run.sh brick` has built it once. Without that build, it starts Doosan's plain virtual driver with no MuJoCo view.

For the real robot, also set the laptop's wired port to `192.168.137.51/24` with no gateway (see [docs/LINUX.md](docs/LINUX.md), step 4).

Later, update with `git pull` in the `doosan` folder.

### Option A: one terminal, switch inside the panel (recommended)

| Terminal | Command | Leave it running? |
|---|---|---|
| 1 | `./run.sh gui 192.168.137.100` | Yes. Ctrl+C here closes the panel |

This starts the ROS container and the emulator. The IP is the real controller's, and 192.168.137.100 is also the default if you leave it out. Open **http://localhost:8080**, and open **http://localhost:6080/vnc.html?autoconnect=1&resize=scale** to watch MuJoCo. Tick **RViz** before connecting if you want RViz too.

**Simulator:**
1. Tick **Simulator**, then press **Test connection**, then **Connect**.
   ✅ The header shows Connected, Simulator and STANDBY, and MuJoCo shows the brick scene.
2. Move, jog and vacuum as you like. Simulator speed limits are higher.

**Switch to the real robot:**
1. Check the safety list: e-stop in reach, nobody near the arm, pendant allows external control.
2. Tick **Real robot**, check the IP (192.168.137.100), then press **Test connection**.
   ✅ Port 12345 is open.
3. Press **Switch to real robot** and confirm. The panel stops any motion and every simulator process, then logs in to the controller. Logging in takes up to 60 s.
   ✅ The header shows Connected, REAL ROBOT and a state.
4. If the state is SAFE_OFF or SAFE_STOP, press **Reset**. ✅ The state goes to STANDBY.
5. First move: tick **Relative**, set J1 = **5**, Speed **10**, then press **Move**. Don't use **Home values** first.

**Back to the simulator:** tick **Simulator**, then press **Switch to simulator**.

### Option B: two terminals, the simulator with the brick program

Use this to run the full pick-and-drop in the simulator, or if switching in the panel gives trouble.

| Terminal | Command | What it does |
|---|---|---|
| 1 | `./run.sh brick` | Emulator, MuJoCo and RViz with the brick scene (restarts the emulator so it starts clean). Leave it running |
| 2 | `./run.sh gui` | Panel only. Pick **Simulator**, then **Connect**. It attaches to terminal 1 |
| 3 (optional) | `./run.sh pick` | Runs the full brick pick-and-drop. Watch it in the panel's log |

For the real robot this way, close everything (`./run.sh stop`), then run `./run.sh gui 192.168.137.100`, pick **Real robot**, and press **Connect**.

### Useful extras

| Command | When |
|---|---|
| `./run.sh status` | In another terminal: joint angles and state, without the panel |
| `./run.sh real 192.168.137.100` | Start only the real-robot driver from the command line, to see its raw output |
| `./run.sh stop` | Stop everything (panel, drivers, simulator, emulator) |

**STOP** in the panel (or the **Esc** key) halts motion. The pendant's **e-stop** always wins. Each panel session's log is saved in `ros2_ws/gui_logs/`.

## Folder layout

| Path | What it is |
|---|---|
| `docker/` | Dockerfile and desktop start script |
| `docker-compose.yml` | The `ros` container and the `emulator` container |
| `run.sh` | Shortcuts for build / sim / demo / brick / pick / real / gui / shell / stop |
| `ros2_ws/tools/robot_gui/` | The control panel (`./run.sh gui`) |
| `ros2_ws/src/` | Your own ROS 2 packages (the brick pick-and-drop goes here) |
