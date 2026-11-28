# As-planned brick layout, storage, and observation

This note describes the earlier tabletop design. The paving workcell and its runtime
interfaces are documented in the [Husky–GoFa README](../README.md#paving-workcell).

The Husky–GoFa needs a versioned layout that describes where bricks start and where they should finish. Gazebo can initialize a scene from that layout. The wrist camera can survey the same workspace, and MoveIt can plan against the observed bricks. A comparison in the workspace frame reports which slots match the plan and which need another observation or a move.

## Example tabletop layout

This sample uses three unstacked bricks on the existing table. Two are available for placement and one stays in reserve. Build targets are empty at startup. Storage bricks have the same dimensions and physical behavior as bricks in the build area. The example keeps the existing first pickup and placement positions and adds a second pair and a reserve. Dimensions and positions are provisional pending the real workspace survey, tool clearance, and MoveIt reachability checks.

Use the supplied layout images to establish the actual build targets and storage positions. Identify a visible reference of known size, the workspace origin and axes, and the support surface for each brick. With perspective images, rectify the support plane before measuring positions. Record any heights or hidden bricks that require a second view or a measurement. If an image shows only the finished arrangement, use a separate view or annotation for the starting inventory, including any bricks that should remain in storage.

```text
Top view, schematic. +X points right, +Y points away from the near edge.

                  BUILD                       STORAGE
        +-----------------------------------------------+
        |                                               |
        |                           S03                 |
        |                                               |
        |   T02     T01             S01       S02       |
        +-----------------------------------------------+
                         near edge (-Y)
```

Put the layout in `husky-gofa/config/brick_layout.yaml` when implementing the loader. In `brick_layout`, the origin is at the center of the tabletop with +Z up. Each pose is at the center of the brick box, so a resting 80 mm brick has `z = 0.04 m`. Yaw is measured about +Z from +X to the long edge. The grasp surface is at `z = 0.08 m`. The simulator can add the existing 1 mm drop clearance when spawning.

```yaml
schema_version: 1
layout_id: tabletop_demo
frame_id: brick_layout
brick_types:
  standard:
    size_m: [0.20, 0.10, 0.08]
slots:
  S01: {role: supply,  brick_type: standard, center_m: [ 0.20, -0.38, 0.04], yaw_rad: 0.0}
  S02: {role: supply,  brick_type: standard, center_m: [ 0.46, -0.33, 0.04], yaw_rad: 0.523599}
  S03: {role: reserve, brick_type: standard, center_m: [ 0.24, -0.12, 0.04], yaw_rad: 1.570796}
  T01: {role: build,   brick_type: standard, center_m: [-0.20, -0.38, 0.04], yaw_rad: 0.0}
  T02: {role: build,   brick_type: standard, center_m: [-0.46, -0.33, 0.04], yaw_rad: 0.0}
initial_bricks:
  pick_place_brick_1: S01
  pick_place_brick_2: S02
  pick_place_brick_3: S03
expected_final:
  S01: null
  S02: null
  S03: standard
  T01: standard
  T02: standard
```

`null` in `expected_final` means an expected empty slot. Either compatible supply brick can fill either build target. The initial instance names give Gazebo stable entity IDs. Slot IDs identify locations and remain stable across runs. Camera track IDs identify observations across views. If individual bricks need persistent identity, use visible tags or another physical identifier. For a separate storage table or rack, give each support surface a pose in `brick_layout` and let slots reference their own surface. Include the support geometry in collision checks and use that surface during camera projection.

## Where the implementation fits

| Location | Responsibility |
|---|---|
| `config/brick_layout.yaml` | Nominal brick sizes, slot positions and roles, initial inventory, and expected final occupancy. Record the layout revision with observations and training episodes. |
| `pick_and_place/layout.py` (new) | Load and validate the layout without ROS. Check references, unique IDs, support height, oriented footprints, tabletop bounds, and overlap. Return typed geometry to callers. |
| [pick_and_place/scene.py](../pick_and_place/scene.py) | Keep the table geometry and its Gazebo placement. Derive the layout origin from the tabletop and reuse the existing box and SDF builders for each configured brick. Compute inertia from the selected brick size and simulation mass. |
| [pick_and_place/scene_manager.py](../pick_and_place/scene_manager.py) | Reuse the current Gazebo spawn/reset and MoveIt collision helpers. Load model IDs from the initial inventory and reset owned entities to their source slots. Apply the configured yaw at spawn. Split Gazebo lifecycle from the collision writer when adding camera input. One writer owns brick collision IDs and attached-object updates. |
| [urdf/gofa_on_husky.urdf.xacro](../urdf/gofa_on_husky.urdf.xacro) and [bin/start-sim](../bin/start-sim) | Include the wrist mount and optical frame. In simulation, start the RGB sensor and bridge image and camera calibration to the same ROS topic names used by the real driver. Use simulation time in Gazebo and verify topic and frame names in the built image. [ROS–Gazebo bridge for Humble](https://github.com/gazebosim/ros_gz/tree/humble/ros_gz_bridge) |
| `pick_and_place/perception/` and `pick_and_place/training/` (new when needed) | Put camera localization, tracking, and slot matching in perception. Put seeded episode generation, label export, and evaluation in training. Both consume the layout loader. |

Extend the existing [geometry checks](../pick_and_place/test_scene.py) and [scene synchronization integration check](../pick_and_place/integration_scene_sync.py) for the multi-brick case. Reset should wait for fresh poses, clear obsolete owned IDs, and invalidate old tracks or in-flight placement plans before marking the scene ready. Show all slots and desired footprints in an RViz marker overlay. Add the fixture and actual bricks to MoveIt, where a brick entering the gripper transfers from the world to the attached-object scene after the grasp is confirmed. [MoveIt planning scene API](https://moveit.picknik.ai/humble/doc/examples/planning_scene_ros_api/planning_scene_ros_api_tutorial.html)

## Connecting the as-is camera feed

1. **Register a fixed workspace frame.** In Gazebo, derive `brick_layout` from the table in the world. On the robot, calibrate the wrist camera to the flange and register the tabletop with a surveyed fixture or table fiducials. Anchor `brick_layout` in the same TF tree as the robot so a base move changes the table-to-base transform. Look up the camera-to-layout transform at the image timestamp. Invalidate the survey if workspace registration becomes unreliable. [ROS 2 Humble TF lookup](https://github.com/ros2/geometry2/blob/humble/tf2_ros_py/tf2_ros/buffer.py)
2. **Publish one observation contract.** Use the wrist plan's namespaced `brick_detections` interface. Give each batch its image timestamp and frame, and each tracked observation an ID, type, box-center pose, dimensions, and confidence or pose uncertainty. Track survey coverage separately so downstream consumers know which slots were visible. Start with the existing RGB footprint method for flat bricks on a known plane. For stacks or tipped bricks, use a depth or multi-view method and report unresolved poses until supported. [Wrist camera plan](WRIST_CAMERA_BRICK_PICK_AND_PLACE.md)
3. **Compare observed footprints to slots.** Match one-to-one by brick type, position, and yaw modulo 180° for an unmarked rectangular brick. Use a wider association gate to identify misaligned bricks, then apply tighter tolerances to decide whether a slot matches the plan. Publish observed occupancy (`occupied`, `empty`, or `unknown`) and the comparison (`match`, `missing`, `misaligned`, `unexpected`, or `unresolved`). Allow an `empty` observation only after a clear, recent view of the slot. Report extra tracks outside the slots and block picks and placements that depend on stale, occluded, or ambiguous observations.
4. **Choose the observation source at launch.** Start with Gazebo ground truth to test the scene and task interface. Then run the same detector and tracker on Gazebo images, recorded images, and the real wrist camera. In camera mode, keep Gazebo truth available for evaluation on a separate stream. Plan from the current collision scene and request a new survey when the destination or approach depends on unresolved occupancy. Keep last-seen obstacles until they are cleared by a fresh observation or an authoritative reset. A post-place survey determines whether the observed pose meets the target tolerance.

## Using Gazebo for learning

1. **Establish a geometric grasp baseline.** Use the surveyed top face for a candidate grasp, then have MoveIt check the approach, lift, transfer, place, and retreat. Measure pose error, successful pickup and lift, drops, placement error, and failures by stage. A proximity-checked attach/release can test sequencing. For grasp reliability data, model the actual tool center point and gripper contact or suction, and use lift-and-hold as the success label.
2. **Collect reproducible episodes.** Load the same layout and vary allowed starting poses, clutter, lighting, camera noise, and calibration offsets within plausible ranges. After calibrating the gripper model, vary mass and friction within measured ranges. Log the layout revision, seed, realized settings, timestamped images and camera calibration, TF, joint states, grasp command, and outcome. Synchronize simulator brick poses with images to generate labels. Split data by episode and test on held-out layouts and real wrist-camera recordings. [rosbag2 for ROS 2 Humble](https://github.com/ros2/rosbag2/tree/humble#using-rosbag2)
3. **Train against measured failure modes.** Train a detector or pose estimator first if the geometric detector struggles with lighting, appearance, or occlusion. If pose estimates are good and grasp selection still limits success, learn to rank grasp candidates using contact-based outcomes. Feed the selected candidate through the existing MoveIt planning and execution checks. Keep both models behind the observation and grasp-candidate interfaces so the layout and task code can use the same contracts.

The first implementation milestone is to load a layout using this schema, spawn the starting inventory, draw the planned footprint overlay, and show the initial slot status against Gazebo poses. Verify that a moved brick updates its observed slot while the planned target stays fixed, that a reset restores the starting inventory, and that the layout stays stationary when the Husky moves. The camera milestone repeats the same checks from two views and includes a deliberately occluded slot, which should report `unknown`.
