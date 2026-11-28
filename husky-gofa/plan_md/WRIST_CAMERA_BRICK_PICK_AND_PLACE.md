# GoFa wrist camera and multi-brick pick-and-place

## Objective

Use a single RGB camera mounted near the GoFa end effector to survey several gray concrete-like bricks. Let a caller select one detected brick, pick it, and place it elsewhere on the same table. Check the motion of the arm, tool, camera housing, and carried brick against the table and neighboring bricks throughout the operation.

The first milestone is perception alone. With the Husky parked, move the wrist between two survey poses and show a labeled footprint for each brick in RViz. The footprints should stay on the same physical bricks as the image changes.

## Implementation status

The initial perception prototype is implemented: three differently oriented gray bricks are
spawned and synchronized to MoveIt; a flange-mounted RGB camera publishes image and calibration
topics; and a known-height, grayscale quadrilateral detector projects brick footprints into
table coordinates and publishes labeled RViz markers when detections pass physical-size
checks. Add MarkerArray and Image displays in RViz to inspect them. A live software-rendered
smoke test verified the image, calibration, TF and marker topics, but did not yet validate brick
footprints from the default or existing named arm poses; the current view needs surveyed
overhead poses and camera calibration before this milestone can be accepted. The sensor is
configured for 10 Hz; the live image stream ran at about 3.5–4 Hz. Camera TF is looked up at
the image timestamp, with a bounded 1 s latest-transform fallback for sensor/TF timing skew.
The detector also uses the latest Gazebo world poses, so the Husky and arm should remain parked
while surveying. Stable IDs are nearest-center tracks and are not robust to long occlusion or a
scene reset. No caller selection, grasping, manipulation action, or recovery workflow is
implemented yet.

## Starting point in this repository

| Existing component | Integration point |
|---|---|
| [Scene geometry](../pick_and_place/scene.py) | Defines a 1.50 × 1.00 m table and three 0.20 × 0.10 × 0.08 m bricks of mass 1 kg, with provisional poses. The tabletop is 1.00 m above the world origin. |
| [Scene manager](../pick_and_place/scene_manager.py) | Spawns and resets Gazebo entities and expresses their collision geometry in `base_link` for MoveIt. |
| [Arm mounting Xacro](../urdf/gofa_on_husky.urdf.xacro) | Adds the GoFa and provisional fixed wrist-camera housing/sensor to the Husky. |
| [Startup](../bin/start-sim) | Starts Gazebo, controllers, MoveIt, scene/image bridges, scene synchronization, perception, and RViz. |
| [MoveIt configuration](../config/moveit.yaml) | Plans for the six-joint group `arm_0`. Use the actual tool-center transform when constructing an end-effector goal. |
| [Pick-and-place plan](PICK_AND_PLACE_PLAN.md) | Describes the simulated grasp and the relationship between Gazebo objects and MoveIt collision objects. |

## Scene and sensor setup

1. Replace the single spawn specification with a collection containing a unique entity name, initial pose, and yaw for each brick. Reuse the brick dimensions for rendering, physics, collision geometry, and perception. Start with three separated bricks at different orientations. Keep the brown tabletop and use matte, slightly varied gray materials. Treat material variation as part of the test data.
2. Define a camera housing on a fixed joint near `arm_0_flange`. Put it beside the tool, aimed toward the work area below the gripping surface. Represent its physical envelope in the collision model. Store the mount translation and rotation in one place. The flange, the camera lens, and the actual gripping point have different origins.
3. Add a Gazebo RGB camera sensor and a ROS optical frame. The optical frame uses +Z forward, +X image-right, and +Y image-down. Verify the image orientation with a known asymmetric layout. An off-axis camera must show the pickup area from both survey and approach poses. Close to contact the tool may obscure the selected brick, so acquire the final target pose before that happens.
4. Start with a configurable image size, field of view, and update rate. A trial setting of 640 × 480 at 10 Hz is sufficient to begin measuring visibility and simulation performance. Choose the final settings from the smallest observed brick footprint, the available wrist clearance, and the actual rate on the target machine.
5. Bridge the Gazebo RGB image and calibration to ROS. Inspect the installed bridge's supported types and the sensor's actual transport topics before configuring remaps. Check that image dimensions, timestamps, intrinsics, and optical frame agree. Use ROS simulation time for image processing and TF lookups.

## ROS interfaces and coordinate frames

The following names are proposed interfaces under the existing robot namespace. Verify the resolved TF frame names in the running simulation. A ROS namespace alone does not establish a TF prefix.

| Proposed interface | Contents and consumer |
|---|---|
| `/a200_0000/wrist_camera/image_raw` | RGB frames for the detector and image viewer. Use a sensor-compatible QoS profile. |
| `/a200_0000/wrist_camera/camera_info` | Calibration for the corresponding image stream. Use rectified pixels or account for distortion before projection. |
| `/a200_0000/brick_detections` | Array with observation timestamp, common reference frame, stable track ID, center pose, dimensions, and quality or uncertainty for each brick. Use a message that carries IDs alongside poses. |
| `/a200_0000/brick_markers` | RViz outlines, labels, and top-surface grasp points. Remove expired markers when a track expires or the scene resets. |
| Pick-and-place action | Goal contains a detected brick ID and a destination pose in the table frame. Return the selected ID, outcome, and failure stage. Report progress during planning, grasp, transfer, release, and verification. |

Define a table frame with its origin on the tabletop and +Z along the surface normal. Connect it to the robot's TF tree using the table pose and a consistent world-to-base relationship. The existing scene manager computes a base-relative pose from Gazebo transforms. Check this against the published TF tree before adding a broadcaster. Give each TF child one owner. In particular, a stationary table must keep its world pose if the Husky moves.

## Localizing bricks with RGB alone

The initial model assumes every candidate brick is flat, unstacked, and of known height. A pixel gives a ray. Intersecting that ray with the known top-face plane supplies the missing distance measurement. Stacked or tipped bricks violate this model and should be marked unresolved.

1. Move to a surveyed, reachable arm pose and let the wrist settle. Obtain the transform from the camera optical frame to the table frame at the image timestamp. Drop the observation if that transform is unavailable. Clip detection to the projected tabletop region.
2. Find candidate top-face outlines using contrast, edges, and contour fitting. Low saturation can help identify gray surfaces, but shadows, highlights, and the robot itself can also be gray. Detect perspective quadrilaterals and evaluate their physical shape after projection. An oblique image of a rectangular brick may have no right angles.
3. For each undistorted corner pixel `(u,v)`, form a camera ray `[(u-cx)/fx, (v-cy)/fy, 1]`. Rotate it into the table frame to obtain direction `d`. Let `o` be the camera center in that frame. With the tabletop at zero and brick height `h`, the intersection is `o + t*d`, where `t = (h-o.z)/d.z`. Reject near-parallel rays, intersections behind the camera, and footprints outside the table.
4. Fit a rectangle to the projected corners and compare its sides with 0.20 m and 0.10 m. Use the center and long edge to estimate position and yaw. The top grasp surface is at `z=h`. The collision-box center is at `z=h/2`. Preserve this distinction when publishing poses. A plain rectangular brick has a 180-degree yaw ambiguity, so treat opposite long-axis directions as equivalent.
5. Associate detections one-to-one with recent tracks using table-frame distance, footprint overlap, and yaw modulo 180 degrees. Gate associations by observed error. If two assignments are plausible, request another view. Keep a partially hidden neighbor as an obstacle until a new observation or reset resolves it. Expire stale observations for grasp selection.
6. If bricks touch or one occludes another, acquire a second view from a different collision-checked wrist pose. Fuse consistent footprints. If the requested brick or destination remains ambiguous, return a perception failure before starting the pick.

Gazebo entity poses are available as a simulation reference. Compare detector output against those poses in tests. Supply camera-derived poses to the picker so that a successful pick actually exercises perception.

## Selecting, carrying, and placing one brick

1. **Survey and select.** Publish the detected set and take the requested ID from the caller. Record the scene revision, source footprint, and observation time. Revalidate after a reset, a base movement, or a change in the observed layout. Keep the Husky stationary during grasp and transfer.
2. **Check the destination.** Transform the requested center and yaw into a target footprint. Its four corners must fit on the usable tabletop with a clearance margin. Test the oriented footprint against every other brick, including room for the end effector to descend and retreat. Choose margins from measured localization error, calibration error, and tool clearance. Confirm inverse kinematics and reachability for pre-grasp, lift, pre-place, and retreat.
3. **Plan the approach.** Insert the table and all detected bricks into MoveIt with stable collision IDs. Derive the tool pose from the selected top-face center, surface normal, grasp yaw, and tool offset. First approach a point above the target. Check the final descent as well as the move to the approach point. Allow only the intended tool contact with the selected brick for the grasp.
4. **Confirm attachment.** The wrist camera provides targeting. A separate grasp mechanism must hold the brick. For a first simulation, a proximity-checked attachment at the gripping surface can represent a vacuum grasp. Verify the selected entity and its tool-relative pose before attaching. On confirmation, represent it in MoveIt as an attached collision object with that measured offset. The scene synchronizer must suppress world-object updates for the carried brick while continuing to update its neighbors.
5. **Lift and transfer.** Check the full trajectory with the attached brick, including the swept corners during wrist rotation. Lift to a feasible clearance, move above the destination, then descend. Permit the intended support contact with the tabletop only during the relevant pickup or placement phase. Reject partial Cartesian paths and failed execution results.
6. **Release and verify.** Confirm release in Gazebo, restore the brick as a world collision object, restore ordinary collision permissions, and retreat along a checked path. Once the view clears, resurvey. Verify the selected brick settled inside its requested placement tolerance and neighboring bricks stayed in place.

If a physical attachment succeeds but the planning-scene update fails, hold position and reconcile both states before transfer. If release fails, keep modeling the payload as attached. After cancellation or reset, inspect the actual grasp state before retrying. Serialize reset and active manipulation so stale detections or queued scene updates cannot reintroduce a carried object at its old location.

## Verification milestones

| Milestone | Test and evidence |
|---|---|
| Camera geometry | View the live image and camera TF in RViz. Move the wrist between two poses. Confirm lens orientation, tool visibility, and coverage of the pick and place areas. |
| Single-brick localization | Overlay the detected top face on the RGB image. Compare table-frame center and yaw with Gazebo after settling. Record position and angular error over multiple views. |
| Multiple bricks | Detect three gray bricks at different yaws. Change viewpoint and lighting. Verify stable IDs, correct object count, and explicit rejection or resurvey of merged contours. |
| Frame consistency | Reposition the Husky, park, and repeat the survey. Check that the table-frame brick poses agree while their base-relative coordinates change. |
| Selection and planning | Choose each ID in turn. Preview the arm, tool, camera, and payload path in RViz. Try an occupied destination, a placement over the table edge, and an unreachable pose. Each must fail before transfer. |
| Execution | Place one brick at a free destination. Log the object's initial and settled poses and those of all neighbors. Verify attachment state in Gazebo and MoveIt after grasp and release. |
| Recovery | Exercise stale TF, occlusion, failed attachment, failed release, and scene reset. Verify that a fresh survey and planning scene agree before the next pick. |

Record numeric tolerances before claiming success. For example, a grasp requires the tool's effective gripping area to fit within the observed top face after allowing for perception and motion error. A placement requires both its final pose error and its minimum clearance to neighbors to satisfy the task's chosen limits. Camera pose, tool dimensions, gripping method, and acceptable tolerances still need confirmation on the intended setup.
