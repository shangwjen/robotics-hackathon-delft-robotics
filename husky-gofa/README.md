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

## Table and brick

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
calibration. This prototype does not provide a pick action, robust occlusion handling, or a
grasp model.

To reset the table and bricks, with Gazebo unpaused, the robot stationary and no arm motion in
progress:

```bash
docker exec husky-gofa bash -lc 'source /opt/ros/humble/setup.bash; ros2 service call /a200_0000/reset_pick_place_scene std_srvs/srv/Trigger "{}"'
```

Check `/tmp/scene.log`, `/tmp/scene-bridge.log`, and `/tmp/perception.log` inside the container
for scene, camera bridge, or detector errors. If the scene manager, bridge, or detector exits,
the simulator shuts down rather than continuing without the expected scene/perception services.
Do not manually attach a brick in MoveIt: grasping and attached-object synchronization are not
implemented yet.

## Use it from ROS 2

Inside the container:

```bash
docker exec -it husky-gofa bash
python3 /root/examples/drive_and_reach.py     # drives 0.8 m, then moves the arm
```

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
- Where the arm sits on the real Husky, and which gripper it carries, is not known yet. To move the
  arm, change `parent_link` and `origin` in `urdf/gofa_on_husky.urdf.xacro`.
