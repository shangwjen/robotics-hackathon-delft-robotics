# How the control panel connects to the Doosan robot

This page explains what happens between pressing **Connect** in the browser and the M1013 moving. Read it to understand the setup, or to work out where a failing connection breaks.

For the steps to follow, see [LINUX.md](LINUX.md) (the real robot, from a Linux laptop) and [M1013-control-panel.md](M1013-control-panel.md) (all the panel's buttons).

---

## The chain, from the browser to the robot

```
 ┌───────────────┐  HTTP :8080        ┌──────────────── Docker container "ros" ─────────────────┐
 │ Browser       │  (buttons → POST   │                                                          │
 │ localhost:8080│   /api/<command>,  │  ① robot_gui.py  (the panel: web server + ROS 2 node)    │
 │               │◄─ live log/state   │        │  ROS 2 services + topics under /dsr01/...       │
 └───────────────┘   via /events)     │        ▼                                                 │
                                      │  ② Doosan ROS 2 driver  (dsr_bringup2 → ros2_control_node│
                                      │     with dsr_hw_interface2 / dsr_controller2)            │
                                      │        │  Doosan's DRFL library                          │
                                      └────────┼─────────────────────────────────────────────────┘
                                               │ ③ TCP port 12345 (Ethernet cable)
                                               ▼
                                      ┌──────────────────┐        ┌──────────┐
                                      │ ④ Controller box │──────► │  M1013   │
                                      │ 192.168.137.100  │        │  arm     │
                                      └──────────────────┘        └──────────┘
                                               ▲
                                        Teach pendant (must allow external control)
```

| # | Part | What it does | Where it is |
|---|---|---|---|
| ① | **Control panel** | Serves the web page, turns each button into a ROS 2 service call, streams the log to the browser | `ros2_ws/tools/robot_gui/robot_gui.py` and `index.html` |
| ② | **Doosan driver** | Doosan's official ROS 2 driver (`doosan-robot2`, Jazzy). Logs in to the controller and keeps the connection open | Built into the Docker image at `/opt/dsr_ws` |
| ③ | **Network link** | A plain TCP connection to port **12345**. The laptop and the controller must be on the same subnet (`192.168.137.x/24`) | Ethernet cable, laptop at `192.168.137.51` |
| ④ | **Controller** | The real Doosan controller. It checks the login, then runs the commands. In the simulator, Doosan's emulator container plays this part | Controller box (firmware 2.12, DRCF v2) |

The panel never talks to the robot directly. It only talks to the driver, and the driver talks to the controller. That's why the panel works the same way with the simulator and with the real robot.

---

## What happens when you press Connect

| Step | What happens | Log line to look for | If it fails |
|---|---|---|---|
| 1. Port test | The panel opens a TCP connection to `host:12345` and closes it again | `Controller port 12345 … is open (answered in N ms)` | **TIMEOUT**: cable, IP or subnet is wrong. **refused**: the controller is booting, or another client holds it |
| 2. Clean-up | Any old driver in the container is stopped, so only one driver logs in | `Stopping …` (only if one was running) | none |
| 3. Driver start | The panel runs `ros2 launch dsr_bringup2 dsr_bringup2_rviz.launch.py mode:=real host:=192.168.137.100 port:=12345 model:=m1013` | `driver` lines, `INITAILIZE` | Red `driver` lines say why |
| 4. **Login** | The driver's DRFL library connects and sends an encrypted login packet that contains **the laptop's own IP and port**. The controller checks it | No `Connecting failure.. retry` | Repeats `Connecting failure.. retry`, and the pendant shows **"Client T/P authentication failed"**. See "Why the Mac can't connect" below |
| 5. Control | Once logged in, the driver asks for control of the robot and starts publishing joint angles | `Driver is up: connected to the REAL ROBOT …` | Pendant isn't set to allow external control, or DART Studio or another PC holds control |
| 6. Status polling | Every 0.5 s the panel asks for state, mode and tool position, and listens for joint angles and alarms | Header shows **Connected**, **REAL ROBOT** and a state | Red **"No robot data"** badge: the connection was lost |

If the driver is not up within **60 s**, the panel shows TIMEOUT and **stops the driver**. Failed logins that keep retrying can make the controller refuse connections for a while.

If a driver is already running (`./run.sh real` or `./run.sh brick`) for the target you picked, Connect doesn't start a new one. The panel attaches to the running driver instead.

| Running driver | You picked | Connect button | What happens |
|---|---|---|---|
| none | either | **Connect** | Steps 1 to 6 above |
| same target | same | greyed out | Already connected |
| simulator | Real robot | **Switch to real robot** (asks for confirmation) | Stops any jog or move, stops every driver launch and its nodes in the container (also ones started by `./run.sh brick`), waits until its services are gone (max 10 s), then steps 1 to 6 for the real robot |
| real robot | Simulator | **Switch to simulator** | The same, then starts the brick scene (`m1013_brick sim.launch.py`, MuJoCo view) if it is built, otherwise Doosan's virtual-mode driver |

The simulator is reached at `emulator:12345` on the Mac and at `127.0.0.1:12345` on Linux (`EMULATOR_HOST`).

---

## What each button sends

All service names start with `/dsr01/`.

| Button | ROS 2 call | Notes |
|---|---|---|
| Test connection | (TCP test to port 12345) or `system/get_robot_state` | Uses the TCP test if no driver is running yet |
| Servo on / reset | `system/set_robot_control` | SERVO_ON (3), or RESET_SAFE_STOP (2) after a protective stop |
| Move (joints) | `motion/move_joint` | Switches to AUTONOMOUS mode first (`system/set_robot_mode` = 1). Non-blocking (`sync_type=1`), then the panel watches until the move ends |
| Move (tool position) | `motion/move_line` | Same as above. Base or tool frame |
| Jog (hold) | `motion/jog` with speed ±N %, then speed 0 on release | Switches to MANUAL mode first (= 0). The browser sends a keep-alive every 150 ms, and the jog stops if none arrives for 0.6 s |
| STOP / Esc | `motion/move_stop` (quick stop) | Also stops a jog. **It does not replace the e-stop** |
| Vacuum ON / OFF | `io/set_ctrl_box_digital_output` index 12, value 1 or 0 | Control box output 12 by default (`--suction-output N` to change) |
| Speed override | `motion/change_operation_speed` | The controller's global speed % |

**What the panel listens to:**
- `joint_states`: joint angles.
- `error`: controller alarms.
- `robot_disconnection`: a lost link.
- `io/ctrl_box_digital_input_state`: the output feedback.
- `/rosout`: all ROS log messages.

**Speed limits on the real robot,** enforced by the panel whatever you type:
- joints 20 deg/s;
- linear 50 mm/s;
- jog 10 %.

---

## Network requirements

- **Direct cable**, laptop on a fixed IP in the controller's subnet: `192.168.137.51`, netmask `255.255.255.0`, **no gateway**.
- The controller must see the laptop's **real** address. DRFL puts the address in the login packet, and the controller rejects it if it doesn't match the connection it sees.
- Only **one** client at a time: close DART Studio and disconnect any other PC.
- Check with:
  ```bash
  ping -c3 192.168.137.100
  timeout 3 bash -c '</dev/tcp/192.168.137.100/12345' && echo open
  ```

### Why the Mac can't connect (and Linux can)

Docker Desktop on a Mac runs containers behind its own NAT. The driver inside sees its address as `172.18.0.2` and puts that in the login packet. The controller sees the connection arriving from somewhere else, so it rejects the login with **"Client T/P authentication failed"**.

We tried faking the address with a small library (`ros2_ws/tools/drfl_ip_shim/`). The login was still rejected, because the NAT also changes the port.

On a **Linux laptop**, every `./run.sh` command uses `docker-compose.linux.yml` (`network_mode: host`). The container then uses the laptop's network directly, so the address in the login packet is correct.

On Linux the panel only listens on `127.0.0.1:8080`, so other machines on the robot network can't open it.

---

## On the teach pendant

- The robot is powered on and booted, with the main screen showing.
- External (remote) control is allowed, as your cell requires. The pendant must not be holding control itself.
- The e-stop is released. After connecting, press **Servo on / reset** in the panel if the state is SAFE_OFF.
- The pendant shows connection warnings, such as "Client T/P authentication failed" or "TCP connection refused". Read them together with the panel's `driver` log lines.

---

## Where it breaks: quick diagnosis

| Symptom | Broken link | Fix |
|---|---|---|
| `ping` fails | ③ network | Cable, laptop IP or subnet |
| Test connection TIMEOUT | ③ network | Same as above. Check the controller is on |
| Test connection refused | ④ controller | Wait for it to boot, close other clients, restart the controller |
| `Connecting failure.. retry` and "authentication failed" on the pendant | ③→④ login | On the Mac: use Linux. On Linux: check external control on the pendant, and that no other client is connected |
| Connected, but moves FAILED | ④ robot state | Read the alarm line in the log. Servo on / reset. Check the e-stop |
| "No robot data" badge | ③ link lost | Cable, or the controller dropped the client. Reconnect |

Every session's full log is saved in `ros2_ws/gui_logs/`. Send the newest file when you report a problem.
