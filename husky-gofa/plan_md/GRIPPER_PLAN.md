# Plan: add a vacuum gripper to the Husky–GoFa

## Goal

Add a simulated vacuum gripper with two downward-facing suction cups to the GoFa arm. The
cups must contact the top of a brick before vacuum is switched on; switching vacuum off
releases it. Show the tool and carried brick in Gazebo and RViz, and provide a placeholder
for a future GPIO interface for the binary vacuum state. Coordinate with the
[pick-and-place plan](PICK_AND_PLACE_PLAN.md) and
[wrist camera plan](WRIST_CAMERA_BRICK_PICK_AND_PLACE.md).

Arm movement, trajectory planning and pick-and-place sequencing are handled by another task.
This plan supplies the tool, vacuum control and grasp status for that task. It is a simulation
plan, not a design or safety assessment for hardware.

## Implementation status

The provisional two-cup tool geometry, contact frames and MoveIt end-effector description
have been added. A shared on/off service controls a simulated, contact-gated Gazebo attachment,
and the scene manager synchronizes held bricks with MoveIt. The GPIO backend remains a
non-operational placeholder. Arm motion and final-approach collision permissions remain outside
this task.

## Starting point

- [gofa_on_husky.urdf.xacro](../urdf/gofa_on_husky.urdf.xacro) mounts the arm, a
  provisional wrist camera and the vacuum tool model.
- [scene.py](../pick_and_place/scene.py) defines three dynamic bricks, each
  0.20 x 0.10 x 0.08 m and 1 kg.
- The arm has a trajectory controller and MoveIt group `arm_0`.
- Arm masses and torque limits are estimates; simulation cannot establish real payload
  capacity, suction holding force or mobile-base stability.

## Proposed approach

Mount a rigid tool with two suction cups at separate positions, with both cup contact
surfaces facing downward during pickup. Define the TCP between the two cup contact points
for use by the separate arm-motion task. That task positions the cups against the selected
brick and commands vacuum **on** after contact. Vacuum **off** releases the brick.
Start with one shared binary command for both cups; confirm whether the real system instead
requires independent control before implementing hardware integration.

In Gazebo, use a clearly labeled simulated vacuum attachment gated by actual cup-to-brick
contact and the on command. It demonstrates the on/off workflow, not a realistic vacuum seal
or holding force. A command being on is not proof of a successful grasp.

## Work

1. **Define the tool geometry**
   - Choose provisional cup diameter, spacing, height and flange mounting transform. Both
     contact patches must fit on the brick's top face with margins for positioning error.
     Confirm the real dimensions and mounting when available.
   - Define the TCP and individual cup contact frames relative to the flange. Verify their
     orientations and compatibility with the existing wrist camera.
   - Add the tool body and two cup links with visual, collision and plausible inertial
     properties. Preserve the existing arm and camera configuration.

2. **Add binary vacuum control and GPIO placeholder**
   - Define a single explicit on/off command interface with separate commanded vacuum state
     and grasp/attachment status. Report command failures and unavailable status; do not
     infer a successful seal from an on command.
   - Provide a simulation backend and a clearly marked, unimplemented GPIO backend/interface
     placeholder with the same binary command contract. The placeholder must not claim to
     operate hardware or report an unverified command as a confirmed physical grasp.
   - Leave GPIO pin, polarity, electrical interface, driver, feedback, and startup/shutdown
     behavior to be specified for the actual hardware. Do not select or actuate a real pin
     by default. Define failure handling with the hardware's safe behavior before enabling
     a real backend, especially when a brick may be held.
   - Integrate the simulated control and status with
     [start-sim](../bin/start-sim), including visible startup and command errors.

3. **Integrate MoveIt**
   - Extend [moveit.launch.py](../launch/moveit.launch.py) and, where needed,
     [moveit.yaml](../config/moveit.yaml) with the fixed tool, TCP and end-effector
     configuration. A binary vacuum command does not require finger joints.
   - Review generated collision exclusions: the semantic generator classifies non-`arm_0_`
     links as platform links and disables collisions among them. Ensure tool and camera links
     are classified correctly and exclude only verified adjacent or non-colliding pairs.
   - Expose tool collision geometry and cup link names for the motion task. Coordinate
     ownership of collision permissions so only intended cup contact with the selected
     brick is permitted during grasp and normal permissions are restored afterward.

4. **Implement vacuum grasp and scene synchronization**
   - Check actual Gazebo contacts for both cups against the same selected brick, along with
     suitable surface alignment. An on command without the required contact must report a
     failed grasp and must not attach the brick.
   - When contact and vacuum-on are confirmed, attach the selected brick in Gazebo at its
     measured tool-relative pose and report the resulting attachment status. When vacuum is
     switched off, detach it and verify release. Handle failed attachment or release explicitly.
   - On successful grasp, replace the MoveIt world object with an attached collision object
     at the measured offset; suppress periodic world updates for that brick while continuing
     to update its neighbors. On release, restore the world object from the Gazebo pose.
   - Coordinate reset with the separate manipulation task. On inconsistent Gazebo and MoveIt
     states, report failure and reconcile before permitting further commands; do not silently
     drop a held object or leave duplicate or stale collision objects.

5. **Verify and document**
   - Test vacuum on and off with the tool and brick positioned in a controlled simulation
     fixture; arm trajectories and a complete pick-and-place example are outside this task.
   - Expose contact, vacuum command, attachment and release outcomes so the separate motion
     task can stop on failure and avoid moving an unverified grasp.
   - Update the Husky README with tool and TCP frames, vacuum command and status interfaces,
     GPIO placeholder, reset behavior and simulation limitations.

## Acceptance checks

- Gazebo and RViz show two correctly mounted cups with contact frames; both contact patches
  fit on the brick's top face at the intended tool orientation.
- Vacuum on before contact, contact with only one cup, or contact with different objects
  cannot attach a brick. Both cups contacting the selected brick followed by vacuum on
  produces a confirmed attachment; vacuum off releases it.
- In a controlled stationary test, the selected brick attaches in Gazebo and RViz, and
  release restores its world pose without affecting neighboring bricks.
- Commanded vacuum state and grasp status remain distinguishable. The GPIO placeholder
  performs no hardware I/O and reports that hardware control is unavailable.
- Failed grasps, failed releases and reset/restart produce visible errors or
  recovery, without stale attachments or duplicate scene objects.
- The existing arm and wrist camera remain functional.

## Decisions before implementation

- What are the cup dimensions, spacing, mounting and acceptable contact tolerances?
answer: its mounted on the end-effector. dimensions of the cup is roughly 2cm diameter they are spaced roughly 10cm apart
- Should both cups share one vacuum output, or require independent binary outputs?
answer: share one vacuum output
- Which GPIO device, pin, polarity and feedback, if any, will the real system use?
answer: we still need to check this. Add some comments to the code to make it obvious and feel free to add something that works in the simulation.
