# Plan: add a vacuum gripper to the Husky–GoFa

## Goal

Add a simulated vacuum gripper with two downward-facing suction cups to the GoFa arm. The
cups must contact the top of a brick before vacuum is switched on; switching vacuum off
releases it. Show the tool and carried brick in Gazebo and RViz, and provide a placeholder
for a future GPIO interface for the binary vacuum state. Coordinate with the
[pick-and-place plan](PICK_AND_PLACE_PLAN.md) and
[wrist camera plan](WRIST_CAMERA_BRICK_PICK_AND_PLACE.md).

This is a simulation plan, not a design or safety assessment for hardware.

## Starting point

- [gofa_on_husky.urdf.xacro](../urdf/gofa_on_husky.urdf.xacro) mounts the arm and a
  provisional wrist camera. The arm has `arm_0_flange` and `arm_0_tool0` frames but no
  gripper.
- [scene.py](../pick_and_place/scene.py) defines three dynamic bricks, each
  0.20 x 0.10 x 0.08 m and 1 kg. Their positions and arm reachability are provisional.
- The arm has a trajectory controller and MoveIt group `arm_0`. Grasping and attached-object
  synchronization are not implemented.
- Arm masses and torque limits are estimates; simulation cannot establish real payload
  capacity, suction holding force or mobile-base stability.

## Proposed approach

Mount a rigid tool with two suction cups at separate positions, with both cup contact
surfaces facing downward during pickup. Define the TCP between the two cup contact points
and align both cups with the selected brick's top face. The arm descends until both cups
contact that brick, then commands vacuum **on**. Vacuum **off** releases the brick.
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
     orientations, the downward pickup pose, table clearance and compatibility with the
     existing wrist camera and its field of view.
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
   - Check the arm, camera and tool against the table, neighboring bricks and robot. Allow
     only the intended cup contact with the selected brick during final descent and grasp;
     restore normal collision permissions afterward.

4. **Implement vacuum grasp and scene synchronization**
   - Check actual Gazebo contacts for both cups against the same selected brick, along with
     suitable surface alignment. An on command without the required contact must report a
     failed grasp and must not attach or lift the brick.
   - When contact and vacuum-on are confirmed, attach the selected brick in Gazebo at its
     measured tool-relative pose and report the resulting attachment status. When vacuum is
     switched off, detach it and verify release. Handle failed attachment or release explicitly.
   - On successful grasp, replace the MoveIt world object with an attached collision object
     at the measured offset; suppress periodic world updates for that brick while continuing
     to update its neighbors. On release, restore the world object from the Gazebo pose.
   - Serialize reset and manipulation. On inconsistent Gazebo and MoveIt states, stop and
     reconcile before moving; do not silently drop a held object or leave duplicate or stale
     collision objects.

5. **Demonstrate and document**
   - Add an example: vacuum off, approach above the selected brick, descend to contact,
     switch vacuum on, verify attachment, lift, transfer, place, switch vacuum off, verify
     release and retreat. Verify reachability and clearance before execution.
   - Stop visibly on failed planning, execution, contact, vacuum command or attachment. Never
     transfer after an unverified grasp.
   - Update the Husky README with tool and TCP frames, vacuum command and status interfaces,
     GPIO placeholder, reset behavior and simulation limitations.

## Acceptance checks

- Gazebo and RViz show two correctly mounted cups, facing down at the pickup pose; both
  contact patches fit on the selected brick without intersecting the table or nearby objects.
- Vacuum on before contact, contact with only one cup, or contact with different objects
  cannot attach a brick. Both cups contacting the selected brick followed by vacuum on
  produces a confirmed attachment; vacuum off releases it.
- A complete pick-and-place run carries the selected brick in Gazebo and shows it attached
  in RViz, then restores its released world pose without affecting neighboring bricks.
- Commanded vacuum state and grasp status remain distinguishable. The GPIO placeholder
  performs no hardware I/O and reports that hardware control is unavailable.
- Failed or unreachable grasps, failed releases and reset/restart produce visible errors or
  recovery, without stale attachments or duplicate scene objects.
- Existing arm planning, wrist camera and drive-and-reach example still work.

## Decisions before implementation

- What are the cup dimensions, spacing, mounting and acceptable contact tolerances?
- Should both cups share one vacuum output, or require independent binary outputs?
- Which GPIO device, pin, polarity and feedback, if any, will the real system use?
- What pickup and placement poses and clearances are reachable with the camera and tool?
