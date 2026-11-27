# Plan: bricks and a pick-and-place table

## Goal

Add a table and bricks to the Husky–GoFa simulation, show them in RViz, and provide a
repeatable pick-and-place example. This plan targets `husky-gofa`; the Unitree G1 Isaac
simulation already has its own pick-and-place table.

RViz is a visualizer, not a physics simulator. MoveIt collision objects can show a table and
bricks in RViz and plan around them, but they do not have gravity or contact dynamics. Gazebo
must model those if the bricks are to be physically picked up.

## Implementation status

`pick_and_place/scene.py` defines provisional geometry for a 1.5 x 1 x 1 m table and a
0.20 x 0.10 x 0.08 m brick. The scene manager spawns them in Gazebo and synchronizes their
poses and geometry into MoveIt; see the README for startup and reset. Their positions have not
yet been checked for robot clearance or reachability. Simulated grasping and the pick-and-place
example remain to be implemented.

## Starting point

- `bin/start-sim` starts Gazebo, MoveIt and RViz in namespace `/a200_0000`.
- MoveIt plans for the `arm_0` group; the arm has `arm_0_flange` and `arm_0_tool0` frames.
- The current robot has no gripper. Its real gripper and mounting are not yet specified.
- The arm's masses and torque limits are estimates, so this is not a payload or stability test.

## Work

1. **Define the scene**
   - Choose provisional table and brick dimensions, colors, poses, and pickup and placement
     locations in meters. Confirm that the arm can reach both locations without the Husky
     intersecting the table; adjust using MoveIt rather than assuming reachability.
   - Pick a fixed Gazebo world frame and identify the corresponding ROS TF frame. The table
     must remain stationary when the Husky moves. Verify the transform and namespace in the
     running setup before relying on them.
   - Keep scene geometry and initial poses in one source of truth for both Gazebo and MoveIt.

2. **Build a planning-only preview**
   - Add the table and bricks as named MoveIt collision objects with matching box geometry.
     Use the planning-scene API in the robot's namespace and wait for MoveIt and the required
     TF transforms before applying the scene.
   - Show the planning scene in RViz's MotionPlanning display. Test that arm plans avoid the
     table and bricks. Make clear that this preview alone does not move Gazebo objects.

3. **Add the Gazebo scene**
   - Spawn a static table and dynamic bricks with matching dimensions and initial poses,
     collision geometry, mass and friction. Use the Gazebo version and spawning interface
     installed by the existing Clearpath image; check the available interface first.
   - Make startup and reset repeatable without duplicate models. Report spawn failures and
     keep the existing robot, controllers, desktop and MoveIt startup working.
   - Synchronize the bricks' Gazebo poses with their MoveIt collision objects, including after
     a reset and after the Husky moves. Use stable object IDs and explicit frame transforms;
     do not leave stale collision geometry in the planning scene.

4. **Choose and implement a grasp model**
   - Confirm the intended gripper and its geometry, controller and tool frame. If those are
     not available, start with an explicitly labeled simulated grasp: attach a brick to the
     tool in Gazebo on pickup and release it on placement. This demonstrates task sequencing,
     not realistic gripping forces. A physical gripper and contact-based grasp can follow.
   - On grasp, replace the world collision object with a MoveIt attached object at the
     measured tool-relative pose; on release, detach it and restore a world object using the
     Gazebo pose. Allow contact only with the intended grasping links, and avoid conflicting
     pose updates while attached. Handle failed attach, release or scene updates explicitly.

5. **Add an example and documentation**
   - Provide a runnable example that selects a brick, plans and executes approach, pickup,
     lift, transfer, placement and retreat. Check planning and execution results and stop
     safely on failure. Do not execute a transfer if the grasp failed.
   - Document startup, scene/reset commands, how to view the objects in RViz and Gazebo,
     the gripper assumption, configuration, and known simulation limitations in the Husky
     README. Keep the existing localhost-only ROS configuration.

## Acceptance checks

- Starting or resetting the scene produces exactly one table and the configured bricks in
  Gazebo and matching collision objects in RViz, with aligned sizes and poses.
- A planned arm motion avoids the table and an ungrasped brick; moving the Husky does not
  move the table in the world or leave collision objects at incorrect poses.
- A complete example picks up one brick, moves it to the placement area and releases it on
  the table in Gazebo. RViz shows the brick attached during transfer and at its final pose
  afterward; the brick does not fall through the table.
- An unreachable target or failed grasp stops the example with a visible error; restarting
  and resetting the scene works without duplicate or stale objects.
- The original drive-and-reach example and RViz arm planning still work with the scene.

## Decisions before implementation

- Table and brick dimensions and desired pickup/placement positions.
- Whether a provisional simulated grasp is acceptable, or a particular gripper is required.
- Whether a planning-only RViz preview is sufficient initially, or Gazebo physics and a
  complete pick-and-place demonstration are required.
