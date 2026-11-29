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

## MoveIt (self-collision-free moves)

MoveIt is an add-on to a running driver (simulator or real robot):

```bash
./run.sh brick moveit:=true   # sim, terminal 1: brick scene + MoveIt in one go
# or, with any driver already running (./run.sh brick, ./run.sh real <IP>, or the control panel's Connect):
./run.sh shell                # terminal 2, then:
ros2 launch m1013_brick moveit.launch.py              # dsr_moveit_controller + move_group + MoveIt RViz
```

Then, in another terminal (`./run.sh shell`):

```bash
ros2 run m1013_brick move_to_a_moveit.py              # cup to point A, tool pointing +X
ros2 run m1013_brick move_to_a_moveit.py 550 0 600    # your own cup x y z (mm)
ros2 run m1013_brick move_to_b_moveit.py [x y z]      # above the brick, then slowly down until contact
ros2 run m1013_brick brick_pattern.py                 # several touch-downs in a row (edit PATTERN in the file)
```

Where to change what (all in `ros2_ws/src/m1013_brick/scripts/`):

| File | What it is |
|---|---|
| `brick_pattern.py` | **The main file.** `PATTERN` contains one line per touch-down: flange (`link_6`) position `[x, y, z]` in mm relative to `base_link`, tool direction, and max descent. Coordinates are absolute in the robot base frame, not offsets. `DIRECTION` and `MAX_DESCENT_MM` are defaults; the last line uses 0 = no descent. Also contains `REPEAT`, `STOP_IF_NO_CONTACT`, and `between_steps()`. |
| `robot_config.py` | Shared settings: tool length, tool box size, tool roll (`TOOL_ROLL_DEG`, how the tool is mounted on joint 6), speeds, contact force, `VACUUM_DELAY_S` (wait after contact before toggling the vacuum), allowed tilt `PATH_TILT_TOL_DEG`, tool weight (gripper + brick), sim brick. |
| `robot_motion.py` | The building blocks (`Robot.move_to`, `Robot.touch_down`, ...). Every touch-down that makes contact toggles the vacuum (off → on to pick, on → off to release). Normally no need to edit. |
| `vacuum.py` | Vacuum on/off/toggle (`get_vacuum`, `set_vacuum`, `toggle_vacuum`): control box digital output 12, plus the sim suction topic. |
| `move_to_a_moveit.py`, `move_to_b_moveit.py` | Single moves (A, or one touch-down at B), with their own target at the top of the file. |

* Every MoveIt move attaches a 300 x 300 x 100 mm box to `link_6` (stand-in for the real tool) and plans around the robot's own links. Tables are not in MoveIt's scene.
* Pattern positions target the flange directly, without a cup offset. The standalone A and B MoveIt scripts still target the cup using `TOOL_LENGTH_MM`. The controller's reported TCP pose matches the flange only if its active TCP has zero offset; verify the TCP and base frame before moving the real robot.
* `dsr_moveit_controller` runs next to `dsr_controller2`, so `./run.sh pick`, the control panel and other `DSR_ROBOT2` scripts still work. Ctrl+C on `moveit.launch.py` stops MoveIt only.
* A touch-down goes straight down at 12.5 mm/s (`DESCENT_SPEED_MM_S`, independent of `VELOCITY_SCALING`; at most `MAX_DESCENT_MM`) and stops on contact. Real robot: the measured tool force rises by 20 N. Simulation: the emulator measures no forces, so contact is when the tool box reaches the sim brick's top (380 mm).
* Pattern steps (`brick_pattern.py`): move above the point, go down (until contact or `MAX_DESCENT_MM`), then straight up by exactly the distance it went down, before moving to the next point. A step without contact also lifts back and the pattern continues (`STOP_IF_NO_CONTACT = True` stops it instead). After an error or a safety stop the pattern stops without moving further.
* End-of-move arm posture (`CHECK_END_POSTURE` in `robot_config.py`, on by default): for every MoveIt move, the last planned waypoint is checked with forward kinematics; if joint 3, 4 or 5 (link_3..link_5 origins) is below joint 6 (link_6 origin) by more than `ARM_ABOVE_FLANGE_TOL_MM` (2 mm), the plan is rejected without executing and another plan is requested, sharing the `PATH_PLANNING_ATTEMPTS` (20) budget with the ceiling. If no plan passes, the robot does not move; if the check itself fails (FK unavailable), it stops without retrying. With the tool horizontal (the pattern's `-x`/`+y` directions), joints 4, 5 and 6 are at the same height by geometry, so "not below" (equal allowed) is the strongest rule that can pass there. Only joint centres at the end of the travel move are checked: not link casings, intermediate waypoints, or the controller's descent.
* Optional arm posture (`CHECK_ARM_ABOVE_FLANGE` in `robot_config.py`, disabled by default): when enabled, at every pattern point the move is planned first and only executed if joints 3, 4 and 5 are not below joint 6 (the flange) at the point and at every `DESCENT_CHECK_STEP_MM` (10 mm) of the descent down to `MAX_DESCENT_MM`. The descent is the controller's own straight line, so its arm poses are predicted with IK, each step seeded with the previous one; if a joint would jump more than `DESCENT_MAX_JOINT_STEP_DEG` between steps (arm changing configuration) the robot does not move. `ARM_ABOVE_FLANGE_TOL_MM` absorbs rounding: with the tool horizontal, joints 4, 5 and 6 are at the same height by geometry. This is a heuristic on joint centres only. It does not check link casings, the tool or brick, or the table (not in MoveIt's scene), it predicts rather than reads the controller's path, and it is not a controller safety limit; it does not guarantee the arm cannot touch the table.
  The tested first-point pose already intersects the 100 mm floor at `link_1` and `link_2`; expect travel planning to refuse that pose. Check the collision geometry and physical clearance before choosing a different minimum. Do not assume a high flange position means every arm link clears the floor.
* All MoveIt travel (`brick_pattern.py` and the A/B scripts) uses OMPL with a height-only ceiling by default: every planned flange waypoint must be at or below the absolute base-frame `PATH_MAX_Z_MM` (900 mm), including the first move. Plans are checked without execution; a height rejection or `PLANNING_FAILED` requests another plan, up to `PATH_PLANNING_ATTEMPTS` (20) requests per move. Among plans under the ceiling, the brick is kept as level as possible (soft preference, never a reason to fail): tilt is the absolute angle of every planned waypoint from the level target tool orientation (turns about global Z ignored; tilt already present at the start counts too). The first plan whose largest tilt is at most `PATH_TILT_PREFERRED_DEG` (10°) executes; otherwise, after all attempts, the flattest plan under the ceiling executes (smallest largest tilt, then smallest mean tilt). From a tilted start pose this usually means all attempts are planned first, and the brick still starts tilted. If no plan is under the ceiling, it stops without moving. FK/service failures and execution failures stop immediately, without retrying motion. These are separate plan requests, not a guarantee that OMPL will find or return a different acceptable path. Each request allows `PLANNING_TIME_S`, so retries can take time. Target heights are unchanged. Hard tilt, lower-height and arm-posture checks remain disabled (`KEEP_TOOL_LEVEL = False`, `CHECK_ARM_ABOVE_FLANGE = False`). Targets still specify their final tool orientation, and descent/lift remain straight with no rotation, but travel may tilt the brick, drop substantially and sweep sideways. MoveIt's normal joint-limit and collision checks, the tool collision box and controller safety/arrival checks remain active. Tables are not in MoveIt's scene; verify physical clearance and suction retention before running. The height check samples planned waypoints; it is not a controller safety limit or a continuous-path clearance guarantee. The optional checks remain available if explicitly re-enabled: `KEEP_TOOL_LEVEL = True` also validates tilt/lower height and restricts pattern directions to turns about global Z; `CHECK_ARM_ABOVE_FLANGE = True` enables the posture heuristic described above.
* Tool weight: a held brick that is not in the controller's tool weight looks like an external force, which can trigger alarm 7060 (`COLLISION_VIOLATION`). Fill in `GRIPPER_WEIGHT_KG`, `GRIPPER_COG_MM` and `BRICK_COG_MM` in `robot_config.py` (`BRICK_WEIGHT_KG` = 5 kg). The tool weight is set **once**, at the start of the run: the script registers two tool profiles (`brick_gripper`, `brick_gripper_brick` = gripper + brick) and activates the one matching the vacuum state at that moment. This needs MANUAL mode, so it waits until the robot is still and in STANDBY, switches to MANUAL, activates the profile, checks it and switches back. After that the tool is **never switched again** during the run (switching after a vacuum toggle made the controller stop); a vacuum toggle only reads the output back to check it changed. If the values are not filled in, the controller's tool setting is left alone and a warning is logged.
* Joint limits: `config/moveit_joint_limits.yaml` widens joints 1, 4, 6 to +-360 deg and joint 3 to +-160 deg (the robot's own range); joints 2 and 5 keep Doosan's MoveIt limits. MoveIt refuses to plan (`START_STATE_INVALID`) when the robot starts outside these limits; the scripts check this first and print which joint is out and by how much (jog it back with the control panel or pendant). Restart `moveit.launch.py` after changing the file.
* Arrival check: MoveIt's "success" only means the trajectory time is over, not that the robot got there (e.g. after a collision-detection safety stop). So after every MoveIt move and before every descent the scripts check that the robot is in `STANDBY` and that the real flange pose is within `ARRIVAL_TOL_MM` / `ARRIVAL_TOL_DEG` (`robot_config.py`) of the target. Otherwise they stop and print the robot state and the last controller alarm. To check them by hand: `ros2 service call /dsr01/system/get_robot_state dsr_msgs2/srv/GetRobotState` (1 = STANDBY, 5 = SAFE_STOP) and `ros2 service call /dsr01/system/get_last_alarm dsr_msgs2/srv/GetLastAlarm`.
* If the panel's Disconnect stops the driver, stop `moveit.launch.py` too and start it again after reconnecting.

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

1. Pick **Simulator** or **Real robot** (and the IP), press **Test connection**, then **Connect**. Connect starts the Doosan driver; if one is already running (`./run.sh brick`, `./run.sh real`), the panel attaches to it instead.
2. **Servo on / reset** after power-up or a protective stop. **Jog** moves while you hold a button. **Move to a position**: press **Use current**, change a value, press **Move** (or tick *Relative*). **Vacuum ON / OFF** switches control box output 12.
3. **STOP** (or the Esc key) sends a quick stop. It does not replace the emergency stop.

The **Command status** box shows every command with a countdown and ends in OK, FAILED or TIMEOUT. The **Live log** shows the controller's answers, the driver's output, ROS messages, alarms and state changes. Each session's log is saved in `ros2_ws/gui_logs/`.

Real-robot speed limits (enforced by the panel): joints 20 deg/s, linear 50 mm/s, jog 10%. To change limits or timeouts, add options after the IP, for example `./run.sh gui 192.168.137.100 --real-joint-vel 30 --timeout 8` (see `python3 ros2_ws/tools/robot_gui/robot_gui.py --help` inside `./run.sh shell`).

The first `./run.sh gui` after this update restarts the `ros` container once to open port 8080.

## Folder layout

| Path | What it is |
|---|---|
| `docker/` | Dockerfile and desktop start script |
| `docker-compose.yml` | The `ros` container and the `emulator` container |
| `run.sh` | Shortcuts for build / sim / demo / brick / pick / real / gui / shell / stop |
| `ros2_ws/tools/robot_gui/` | The control panel (`./run.sh gui`) |
| `ros2_ws/src/` | Your own ROS 2 packages (the brick pick-and-drop goes here) |
