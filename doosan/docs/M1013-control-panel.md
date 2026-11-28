# M1013 Control Panel: simulator to real robot

A browser panel for the Doosan M1013 that shows a **live log** of everything happening between the Mac and the robot controller, with simple controls: **test connection, connect, jog, move, vacuum on/off, STOP**. The same panel works with the simulator and with the real robot. It is separate from the brick pick-and-drop program.

> **Status:** tested end to end in the simulator. The real robot is the next step: follow Part B below.

---

## How it works

```
 Browser (Mac)                Docker container "ros"                        Robot
 http://localhost:8080  ──►   robot_gui.py (control panel)
                              │  calls Doosan driver services
                              ▼
                              Doosan ROS 2 driver (dsr_controller2)  ──TCP 12345──►  Controller
                                                                                      (emulator in sim,
                                                                                       real box on Ethernet)
```

- **The panel** (`ros2_ws/tools/robot_gui/robot_gui.py`) is a small web server inside the `ros` Docker container. It talks to Doosan's official ROS 2 driver, the same way Doosan's Python API (`movej`, `movel`, …) does.
- **The driver** connects to the controller on **TCP port 12345**:
  - Simulator: Doosan's virtual controller (the `emulator` container).
  - Real robot: the controller box, over an Ethernet cable from the Mac.
- **Connect** starts the driver for you. If a driver is already running (`./run.sh brick`, `./run.sh real`), the panel attaches to it instead.
- The panel detects which one it is talking to and shows **Simulator** or **REAL ROBOT** in the header.

### What the log shows

| Source | What it is |
|---|---|
| `cmd` | Every button you press and the controller's answer: ok (with time in ms), FAILED, TIMEOUT |
| `robot` | Robot state changes (STANDBY, MOVING, SAFE_OFF, …), mode changes, controller alarms |
| `driver` | The driver's own output while it starts and connects |
| `ros` | All ROS log messages (`/rosout`) |
| `gui` | Connection checks and warnings from the panel |

Each session's log is saved in `ros2_ws/gui_logs/robot_gui_<date>_<time>.log`.

### Command status and timeouts

Every command gets a row with a live countdown that ends in **OK**, **FAILED**, **TIMEOUT** or **STOPPED**.

| What | Time limit | On timeout |
|---|---|---|
| Any command (controller answer) | 5 s | TIMEOUT. The command may still run late: press STOP if the robot moves unexpectedly |
| Test connection (TCP 12345) | 3 s | TIMEOUT. Check the cable and IP |
| Connect (driver start) | 60 s | TIMEOUT. Check the Driver lines in the log |
| A move | 1.5 × expected time + 5 s | TIMEOUT. Check the robot |
| Position data | 3 s without data | Red "No robot data" badge in the header |

### Safety built in

- **Speed limits on the real robot** (enforced by the panel, whatever is typed): joints **20 deg/s**, linear **50 mm/s**, jog **10 %**. Simulator: 60 deg/s, 250 mm/s, 50 %.
- **Jog only moves while the button is held**, and stops by itself if the browser stops responding.
- **STOP** button (or the **Esc** key) sends a quick stop. *It does not replace the emergency stop.*
- On the real robot, the panel asks for confirmation before it connects and before each move.

---

## Commands

Run these in Terminal, from the project folder:

```bash
cd "/Users/rkuttantharapp/Online Drives/Collaborative Coding/CTRL Hackathon/Individual"
```

| Command | What it does |
|---|---|
| `./run.sh gui` | Start the control panel (opens http://localhost:8080) |
| `./run.sh gui 192.168.137.100` | Same, with the real controller's IP filled in |
| `./run.sh brick` | Start the simulator with the brick scene (MuJoCo view at http://localhost:6080/vnc.html) |
| `./run.sh pick` | Run the full brick pick-and-drop program |
| `./run.sh stop` | Stop everything |

---

## Part A: Simulator (done ✅)

1. `./run.sh gui`. ✅ It worked if the Terminal shows `Control panel running` and the page opens.
2. In a second Terminal: `./run.sh brick`. ✅ It worked if MuJoCo appears at localhost:6080.
3. Pick **Simulator** and press **Test connection**. ✅ It worked if you get a green OK and `connected to the SIMULATOR`.
4. **Connect.** The panel attaches to the brick simulator by itself, so Connect is greyed out. ✅ It worked if the header shows Connected, Simulator and STANDBY.
5. Tick **Relative**, set J1 = 10 with the rest at 0, and press **Move**. ✅ It worked if the row goes MOVING, then OK, and the arm turns in MuJoCo.
6. Jog, Vacuum ON/OFF, STOP. ✅ It worked if each one shows a green OK.

---

## Part B: Real robot

### Before you start

- [ ] Area around the robot is clear; nobody inside the robot's reach
- [ ] Teach pendant in hand, **emergency stop within reach**
- [ ] Robot powered on and booted (pendant shows the main screen)
- [ ] Pendant set to accept external commands (remote / auto mode, as your cell requires)
- [ ] Suction valve wired to **control box digital output 12** (otherwise change `io_index`, or start the panel with `--suction-output N`)

### Steps

**1. Network.** Connect the Mac to the controller with an Ethernet cable. Give the Mac's Ethernet port a fixed IP on the controller's network: *System Settings → Network → Ethernet → Details → TCP/IP → Configure IPv4: Manually*, IP `192.168.137.50`, subnet `255.255.255.0`.
```bash
ping 192.168.137.100
```
✅ It worked if you get replies with a time in ms. Use your controller's IP if it is different.

**2. Stop the simulator, start the panel.**
```bash
./run.sh stop
./run.sh gui 192.168.137.100
```

**3. Test connection.** Pick **Real robot**, check the IP, and press **Test connection**.
- ✅ `Controller port 12345 … is open (answered in N ms)`.
- ❌ **TIMEOUT**: wrong cable, wrong IP or subnet, or the controller is off.
- ❌ **refused**: the controller is still booting, the port is wrong, or another program (another PC, DART) is connected.

**4. Connect.** Press **Connect** and confirm. This takes up to 60 s; the driver's lines appear in the log.
- ✅ The header shows **Connected**, **REAL ROBOT** and a state.
- If the state is **SAFE_OFF**, press **Reset**. The state should go to **STANDBY**.
- If it is **EMERGENCY_STOP**, release the e-stop, then press **Reset**.

**5. First tiny move.** Tick **Relative**, set J1 = **5**, Speed **10**, and press **Move**.
✅ The row goes MOVING, then OK, J1 increases by 5, and the robot really turns 5°.

**6. Jog.** Set the jog speed to 5 % and hold **J1 +** briefly. ✅ The robot moves only while held.

**7. Vacuum.** Press **Vacuum ON**, then **Vacuum OFF**. ✅ You get a green OK, and you hear or see the valve switch.

**8. Brick positions (optional).** Before running the full program, check the positions by hand. Use **Tool position (movel)** with **Relative off**:

| Step | X | Y | Z | Rx | Ry | Rz |
|---|---|---|---|---|---|---|
| Above brick | 550 | -350 | 750 | 0 | 180 | 0 |
| Approach | 550 | -350 | 630 | 0 | 180 | 0 |
| Touch brick | 550 | -350 | 530 | 0 | 180 | 0 |

Z is the **flange** height (cup height + 150 mm tool). These values come from `ros2_ws/src/m1013_brick/config/brick_task.yaml`. Measure the real table and brick positions and update that file first.

**9. Full pick-and-drop.** In `brick_task.yaml`, set `speed_scale: 0.2`. Then, in a second Terminal, run `./run.sh pick` and watch it in the panel's log.

---

## Using the move controls safely

- **Relative off** means *move to* these exact values. **Relative on** means *move by* these amounts.
- Safest habit: press **Use current**, change one value, then press **Move**.
- Joint mode boxes are **J1 to J6 in degrees**. Tool mode boxes are **X, Y, Z in mm** and **Rx, Ry, Rz in degrees** (base frame, flange pose).
- **Saved positions:** press *Save current* to store a pose; click its name later to load it.

---

## Troubleshooting

| You see | Meaning | Do this |
|---|---|---|
| Test connection: TIMEOUT | No network path to the controller | Check the cable, the Mac's Ethernet IP and subnet, and `ping` |
| Test connection: refused | Controller reachable but not accepting | Wait for boot; disconnect other programs from it |
| Connect: TIMEOUT after 60 s | Driver started but could not connect | Read the red `driver` lines; try `DRCF_VER=3 ./run.sh build` if the controller runs software 3.x |
| State SAFE_OFF | Servo off | Press **Reset** |
| State SAFE_STOP | Protective stop (e.g. collision) | Clear the cause, then **Reset** |
| State EMERGENCY_STOP | E-stop pressed | Release it, then **Reset** |
| Command FAILED | Controller refused it | Check the alarm line just below it in the log |
| Command TIMEOUT | Controller did not answer in 5 s | Check the connection; press STOP if the robot moves |
| Move TIMEOUT | Move did not finish in time | Look at the robot; press STOP |
| Red "No robot data" badge | Position updates stopped | Connection lost: check the cable and the driver lines |

When reporting a problem, attach the newest file from `ros2_ws/gui_logs/`.

---

## Options (advanced)

Add these after the IP, for example `./run.sh gui 192.168.137.100 --real-joint-vel 30 --timeout 8`.

| Option | Default | Meaning |
|---|---|---|
| `--real-joint-vel` | 20 | Max joint speed on the real robot, deg/s |
| `--real-linear-vel` | 50 | Max linear speed on the real robot, mm/s |
| `--real-jog-pct` | 10 | Max jog speed on the real robot, % |
| `--timeout` | 5 | Seconds to wait for the controller to answer a command |
| `--probe-timeout` | 3 | Seconds for the connection test |
| `--driver-timeout` | 60 | Seconds for the driver to connect |
| `--move-margin` | 5 | Extra seconds before a move counts as timed out |
| `--suction-output` | 12 | Control box digital output for the vacuum |
| `--home` | 0,0,90,0,90,0 | Joint values for the *Home values* button |

## Files

| Path | What it is |
|---|---|
| `ros2_ws/tools/robot_gui/robot_gui.py` | Control panel server |
| `ros2_ws/tools/robot_gui/index.html` | Control panel page |
| `ros2_ws/gui_logs/` | Saved session logs |
| `run.sh` (`gui` command) | Starts the panel |
| `docker-compose.yml` | Opens port 8080 for the panel |

## REST API

Every panel function is also available to other programs at `http://localhost:8080/api/v1`, with the same safety guards. See [REST-API.md](REST-API.md) and `ros2_ws/tools/robot_gui/api_client_example.py`.

From Python, use the function API instead: `import m1013_api as robot; robot.connect("sim"); robot.move_by(dz=-20)`. See [FUNCTION-API.md](FUNCTION-API.md).

## Safety guards

Added after the protective stop on 28 Nov (alarm 7060 from the safety controller during a tool-frame jog with the vacuum on, then failed reconnects). The panel server checks all of these itself, whatever the browser sends:

- **Motion lock.** Jog and Move only work when the robot is in STANDBY and position data is fresh. After a protective stop (SAFE_STOP, SAFE_OFF, EMERGENCY_STOP, RECOVERY) the jog and Move buttons are disabled and the panel says why.
- **Workspace box.** Every move target (flange position, base frame) must be inside `--ws-min` / `--ws-max` (default x,y ±1100 mm, z 100 to 1300 mm). Joint targets must be inside `--joint-min` / `--joint-max`. A jog stops by itself when it leaves the box, but you can still jog back in. **Set the z minimum for your table**, for example `--ws-min -1100,-1100,450`.
- **Step cap on the real robot.** One movel may go at most `--real-max-step` (150 mm). One movej may turn at most `--real-max-joint-step` (90°).
- **Auto-stop.** A running jog or move is stopped if position data stops arriving for `--stale-after` seconds, or if the driver goes away.
- **Disconnect during a stop asks first.** Disconnecting while the robot is in a protective stop leaves the controller in RECOVERY. The pendant then keeps control, and Connect fails with `MONITORING_ACCESS_CONTROL_DENY` / `INITIAL STATE CALL FAILURE` until the stop is cleared.

`brick_pick_drop.py` has the same idea (see the safety block in `config/brick_task.yaml`). It checks every planned point against the workspace box before anything moves. It checks that the robot is in STANDBY before every step and stops on a protective stop. It has `dry_run: true` to print the plan only, a `max_speed_scale` cap, and `tool_name` so the controller knows the suction tool's weight.

### Reset and Reconnect buttons

- **Reset** takes the robot back to STANDBY one step at a time. It clears a protective stop, leaves recovery mode, then turns servo on, and waits for the controller after each step. It stops with a plain message if the emergency stop is pressed, or if a step is refused (for example when the tool is still pressed against something).
- **Reconnect** restarts the connection cleanly. If the robot is stopped it tries Reset first, so the controller isn't left in RECOVERY. Then it stops every driver, waits `--reconnect-wait` seconds (3 by default) so the controller drops the old session, and connects again to the target and IP that are ticked.

### After a protective stop

1. Don't retry the same jog. Look at what the tool or brick touched.
2. Press **Reset** in the panel, or confirm the alarm and servo on at the pendant.
3. Jog slowly away from the contact at 1 to 5 %.
4. If you already disconnected and Connect keeps failing with RECOVERY or ACCESS_CONTROL_DENY, finish the recovery on the pendant first. That means jog the tool clear, confirm the alarm, servo on, and hand control back to the external device. Then press Connect.

### Tool weight (recommended)

Collision detection compares the motor torques with what it expects. If the controller doesn't know the suction tool and brick are there, it can trip on its own (or react late). On the pendant, register the tool's weight and centre of mass (Workcell / Tool weight), and set the TCP. Then put that name in `tool_name` in `brick_task.yaml`.
