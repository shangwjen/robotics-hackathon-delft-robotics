# Husky A200 with an ABB GoFa CRB 15000-12/1.27

A Clearpath Husky A200 with an ABB GoFa CRB 15000-12/1.27 (12 kg, 1.27 m reach) on its top plate,
in Gazebo, on ROS 2 Humble. The Husky comes from Clearpath's simulator. The arm comes from
ROS-Industrial's description package ([abb_crb15000_support](https://github.com/ros-industrial/abb/tree/noetic-devel/abb_crb15000_support))
and has a joint trajectory controller and MoveIt. Runs without a GPU.

## Start

```bash
docker compose up --build -d          # first build: about 10 minutes
```

Open <http://localhost:6080/vnc.html> and click *Connect*. Gazebo starts first. About two minutes
later, RViz opens with MoveIt's *MotionPlanning* panel. Pick a goal state for `arm_0` and press
*Plan & Execute*. Progress: `docker logs -f husky-gofa`; details in `/tmp/*.log` in the container.
The virtual desktop uses display `:100`; if that display is already in use, choose another with
`SIM_DISPLAY=:101 docker compose up --build -d`.
Its resolution defaults to `1920x1080`; set `SIM_SCREEN` to another `WIDTHxHEIGHTxDEPTH` value if
needed. If the larger desktop does not fit in your browser, select *Local Scaling* in noVNC's
*Settings*.

Stop with `docker compose down`.

## Paving workcell

The default Gazebo scene places the purple frame, bedding, and loaded pallet on an outdoor
sidewalk with a curb, marked road, building façades, and street trees. The complete
Fischgrät (herringbone) layout in `config/brick_layout.yaml` is the goal. The rectangular
field follows the BS M013a repeat documented in the [organizer’s laying-pattern reference](https://github.com/ctrl-rwth/ctrl-hackathon-2026/tree/main/paving-the-way/laying-patterns).
The workcell uses straight borders and square infill where the repeat meets those borders.
The `brick_layout` origin is the inside corner at the top of the bedding at the pallet end
of the paved strip. +Y runs away from the pallet and +X runs across the bed from the paved
side. The herringbone is shifted to align the vertical paver and square infill at the
opposite end. The pallet runs parallel to the end rail, offset toward the paved side.
Its dimensions, the 20 mm rail clearance, and the frame dimensions are photo-based estimates.
The plan generates footprints with stable `RxxCyy` IDs within this layout revision.
Nominal brick sizes are 200 × 100 × 80 mm and 100 × 100 × 80 mm. With a 0.35 mm joint,
the fitted reference uses 200.117 mm and 99.883 mm sides so the repeat closes. Measure the
real frame and brick tolerances before using the plan for physical placement.

Start with a partially paved test scene and a few pallet bricks, including a two-brick stack:

```bash
BRICK_SCENARIO=/opt/kit/config/brick_demo.yaml docker compose up --build -d
```

The default scenario, `config/brick_full_pallet.yaml`, starts with bare bedding and a full
pallet of 147 dynamic bricks in three layers. `BRICK_SCENARIO=empty` starts with an empty
pallet. Edit a scenario to vary stock or prefill paving slots. Prefilled pavers are fixed.
Reset restores the chosen inventory and clears camera observations. The layout and scene
paths refer to files inside the container. `BRICK_SCENE=tabletop docker compose up --build -d`
selects the original demo.

### Switch the brick view

The simulation opens in **as-performed** mode. With Gazebo running and unpaused, switch both
Gazebo and RViz from your terminal:

```bash
docker exec husky-gofa brick-view planned
docker exec husky-gofa brick-view performed
```

The same switch is available from `/root/examples`, alongside `drive_and_reach.py`. Run
`python3 /root/examples/brick_view.py planned` inside the container, or call the function from
the main loop of a script that owns its ROS node:

```python
from brick_view import set_brick_view

set_brick_view(node, "planned")
set_brick_view(node, "performed")
```

The function waits for the simulator to confirm the switch. It raises an error if the
service is unavailable, times out, or refuses the change.

**As-planned** shows the full target in blue. In Gazebo, the blue tiles sit over the physical
scene as a visual aid. **As-performed** shows the physical Gazebo scene and the latest
camera observations in RViz. Green outlines mark observed bricks and orange outlines mark
misaligned paving. The switch preserves the wrist image, physics, and MoveIt collision scene.

The default RViz configuration includes the **Brick layout** display. In a custom RViz
configuration, add a **MarkerArray** display on `/a200_0000/brick_view_markers`. This display
switches with Gazebo. `/a200_0000/brick_plan_markers` remains available as a plan-only display.

### Camera state

The paving camera node consumes the wrist image, calibration, and timestamped TF. In Gazebo,
the scene manager supplies the layout transform. On the real robot, register `brick_layout`
against the actual frame and run `paving_camera.py` and `brick_state.py` in the robot namespace.
Both nodes use the same layout revision and resolve the wrist camera topic names relative to
their namespace. Remap TF topics to match the robot if needed.

`/a200_0000/brick_state` publishes a latest-state `std_msgs/msg/String` containing JSON.
It contains `layout_revision`, `frame_id`, `published_ns`, `survey_ns`, and the slot map.
Each slot has `status` (`occupied`, `empty`, `misaligned`, or `unknown`), `observed_ns`, and
`pose` when a full brick footprint could be fitted. `visible_slot_ids` lists footprints
whose projection falls inside the latest image. `pallet` includes current `visible_count`
and `visible_track_ids`, recent measured `tracks`, and image coverage flags. A null count
means that the pallet has not recently been in view. A visible count measures detectable
tops. It can undercount stock in stacks, under occlusion, or with merged contours.

Use a parked, overhead wrist view for the first survey. The RGB estimator uses provisional
appearance thresholds for the bedding and paving, leaves ambiguous or stale observations
unknown, and tests flat pallet tops against the configured layer heights. Validate the
thresholds, survey poses, and clearance in the live simulation before acting on the state.
The state is kept in memory. Record the state, images, calibration, and TF with rosbag2 if
you need to replay a survey. Diagnostic logs are `/tmp/perception.log` and `/tmp/brick-state.log`.
To view a snapshot while the simulation is running:

```bash
docker exec husky-gofa bash -lc 'source /opt/ros/humble/setup.bash; ros2 topic echo --once --qos-durability transient_local /a200_0000/brick_state'
```

## Tabletop demo (`BRICK_SCENE=tabletop`)

The simulation starts with a 1.5 x 1 x 1 m table and three 0.20 x 0.10 x 0.08 m dynamic gray
bricks with different yaw angles. They appear in Gazebo and in RViz's MotionPlanning planning
scene. Their positions are provisional: arm reachability and clearance in the warehouse have
not been verified. The table stays fixed in Gazebo's world; a scene manager uses Gazebo poses to
update the MoveIt objects as the robot or bricks move. Updates are periodic, not instantaneous:
stop the base before planning arm motions.

A fixed RGB camera is mounted beside the GoFa flange. Its image and calibration are bridged to
`/a200_0000/wrist_camera/image_raw` and `/a200_0000/wrist_camera/camera_info`. The initial
perception milestone detects gray, flat brick tops using the known brick height and camera
geometry, then publishes labeled footprint markers on `/a200_0000/brick_markers`. In RViz, add
a **MarkerArray** display for that topic and an **Image** display for
`/a200_0000/wrist_camera/image_raw`. Keep the Husky parked and let the wrist settle while
surveying. The sensor is configured for 10 Hz; a live software-rendered smoke test measured
about 3.5–4 Hz. The camera mount and detector thresholds are provisional. The live test verified
the image, calibration, and TF connections, but did not yet validate brick footprints at the
default or existing named arm poses; localization still needs surveyed overhead poses and
calibration. This prototype does not provide a pick action or robust occlusion handling.

To reset the table and bricks, with Gazebo unpaused, the robot stationary and no arm motion in
progress:

```bash
docker exec husky-gofa bash -lc 'source /opt/ros/humble/setup.bash; ros2 service call /a200_0000/reset_pick_place_scene std_srvs/srv/Trigger "{}"'
```

Check `/tmp/scene.log`, `/tmp/scene-bridge.log`, and `/tmp/perception.log` inside the container
for scene, camera bridge, or detector errors. If the scene manager, bridge, or detector exits,
the simulator shuts down rather than continuing without the expected scene/perception services.
Do not manually attach or remove bricks while the vacuum controller is running.

## Simulated vacuum tool

The arm description includes a provisional two-cup vacuum tool mounted on `arm_0_tool0`.
The cups are 20 mm in diameter and 100 mm apart; `arm_0_vacuum_tcp` is midway between
their contact surfaces. The cup contact frames are `arm_0_vacuum_left_contact` and
`arm_0_vacuum_right_contact`. The tool and camera mounts are provisional.

The cups share a binary vacuum command. With Gazebo unpaused, switch it on and off inside the
container:

```bash
source /opt/ros/humble/setup.bash
ros2 service call /a200_0000/vacuum/set std_srvs/srv/SetBool "{data: true}"
ros2 service call /a200_0000/vacuum/set std_srvs/srv/SetBool "{data: false}"
ros2 topic echo --qos-durability transient_local --qos-reliability reliable /a200_0000/vacuum/status
```

The on command attaches a brick only if both cups are actually contacting its top, aligned
within 15 degrees. The response names the attached brick. An on command without the required
contact returns failure but leaves the simulated vacuum **on**; position the cups and issue
the on command again, or switch it off. Off releases a held brick. The status topic is JSON
with `vacuum_on`, `attached_brick`, and `state`; `vacuum_on` can be `null` if the state is
unknown or a command is in transition. Wait for the service result and an `attached` status
before moving a brick. A commanded on state alone does not mean a brick is held.

The gripper supports the dynamic tabletop bricks and pallet inventory in the paving scene.
The 100 mm square pallet bricks are too small for both 20 mm cups, spaced 100 mm apart, to
fit fully on their top surface. The simulation's contact test does not validate seal area.

The simulated grasp uses a fixed joint, not suction pressure or a validated holding force.
The scene manager synchronizes the held brick with MoveIt and refuses scene reset until vacuum
is off and the brick is released. If the Gazebo and MoveIt states cannot be synchronized, the
simulation stops rather than continuing with a misleading planning scene. Arm motions and
collision permissions for the final approach remain the responsibility of the separate
pick-and-place task. The internal `vacuum/sim_command` and `vacuum/sim_result` topics are for
the simulator bridge; use the service rather than publishing to them directly.

The GPIO backend in `pick_and_place/vacuum_gpio.py` remains an unconnected placeholder that
raises an error and never accesses hardware. See the [gripper plan](plan_md/GRIPPER_PLAN.md).

## Use it from ROS 2

Inside the container:

```bash
docker exec -it husky-gofa bash
python3 /root/examples/drive_and_reach.py     # drives 0.8 m, then moves the arm
```

The `move_to_pose.py` example is at `/opt/kit/pick_and_place/move_to_pose.py`. Its default
targets use the tabletop setup. For paving, pass target coordinates in `arm_0_base_link`
for the current robot position and verify reachability before executing.

From ROS 2 Humble on your laptop, set `ROS_LOCALHOST_ONLY=1` first (the simulation keeps its
traffic on loopback):

```bash
export ROS_LOCALHOST_ONLY=1
ros2 topic list | grep a200_0000
```

| What | Name | Type |
|---|---|---|
| Drive | `/a200_0000/cmd_vel` | `geometry_msgs/Twist` |
| Odometry | `/a200_0000/platform/odom/filtered` | `nav_msgs/Odometry` |
| Joint states (wheels and arm) | `/a200_0000/platform/joint_states` | `sensor_msgs/JointState` |
| Arm trajectories | `/a200_0000/arm_0_joint_trajectory_controller/follow_joint_trajectory` | `control_msgs/FollowJointTrajectory` |
| MoveIt | `/a200_0000/move_action`, planning group `arm_0` | `moveit_msgs/MoveGroup` |

The arm's joints are `arm_0_joint_1` to `arm_0_joint_6`; its flange is `arm_0_flange` and its tool
frame `arm_0_tool0`. With all joints at zero, the upper arm points up and the forearm forward.
MoveIt knows the named poses `home` (all zero), `ready` (tool pointing down in front of the arm)
and `reach_front`.

## Files

| File | What |
|---|---|
| `robot.yaml` | Clearpath's configuration: Husky A200, bumpers, top plate, and the arm as a URDF extra |
| `tools/make_gofa_macro.py` | Builds the arm's description from ROS-Industrial's at image build time, adding what Gazebo needs |
| `urdf/gofa_on_husky.urdf.xacro` | Puts the arm on `top_plate_default_mount` |
| `config/arm_controller.yaml` | The arm's joint trajectory controller |
| `config/moveit.yaml`, `launch/moveit.launch.py` | MoveIt for the arm, with the joint limits from ROS-Industrial's package |
| `bin/start-sim` | Starts Gazebo, the controllers, MoveIt and RViz |
| `pick_and_place/scene.py`, `pick_and_place/scene_manager.py` | Shared scene geometry, Gazebo spawning and MoveIt synchronization |
| `pick_and_place/wrist_camera_detector.py` | Known-height gray-brick localization and RViz footprint markers |
| `examples/drive_and_reach.py` | A plain ROS 2 example: drive, then send the arm a trajectory |

## Notes

- ROS-Industrial's package has the arm's shape, kinematics and joint limits, but no masses and no
  torque limits. `make_gofa_macro.py` adds estimates: ABB's 48 kg for the arm, shared over the
  links, and torque limits that hold the arm stretched out with 12 kg. They are good enough to
  try code, not to judge payloads or the Husky's stability.
- ROS-Industrial's package is made for ROS 1. Only its description files and meshes are used here.
- Clearpath's tools support Kinova, Universal Robots and Franka arms, not ABB, so the arm is added
  through Clearpath's `extras` and its controller is started by `start-sim`.
- Without a GPU, Gazebo and RViz render with Mesa's software renderer. On a slow laptop, Gazebo can
  take longer than Clearpath's 60-second timeout to start its controllers; `start-sim` then starts
  them itself.
- The real arm and vacuum-tool mounting are not known yet. To move the arm, change `parent_link`
  and `origin` in `urdf/gofa_on_husky.urdf.xacro`.
