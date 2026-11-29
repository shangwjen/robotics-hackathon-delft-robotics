"""Settings shared by all motion scripts (robot_motion.py, brick_pattern.py, move_to_*.py).
Positions are in mm relative to the robot base and refer to the suction CUP, unless noted.
"""

# --- Robot ---
ROBOT_ID = 'dsr01'
ROBOT_MODEL = 'm1013'
NS = f'/{ROBOT_ID}'

# --- Tool ---
TOOL_LENGTH_MM = 150.0                # flange to cup face (sim suction tool, see config/brick_task.yaml)
TOOL_BOX_MM = [300.0, 300.0, 100.0]   # collision box: width a, width b (across the tool axis), depth (along it)
# The tool is mounted turned about its own axis; this many degrees of joint 6 compensate for it.
TOOL_ROLL_DEG = 90.0

# --- MoveIt moves ---
VELOCITY_SCALING = 0.1                # fraction of the joint speed limits
ACCELERATION_SCALING = 0.2
PLANNING_TIME_S = 10.0
# After a move the real flange pose must be this close to the target, otherwise the script stops.
# (The controller reports "success" when the trajectory time is over, even if the robot did not get there.)
ARRIVAL_TOL_MM = 5.0
ARRIVAL_TOL_DEG = 2.0
# Pattern travel after the first point: the tool may only turn about the global Z axis (rz).
# Allowed tilt of the tool (any direction), checked on every planned waypoint before the robot moves.
# No orientation path constraint is sent to the planner.
PATH_TILT_TOL_DEG = 3.0
# Carrying moves: allowed drop below the lower start/goal flange height.
PATH_HEIGHT_TOL_MM = 20.0
# Absolute maximum flange height in the base frame, checked on every planned waypoint of every MoveIt
# move (brick_pattern.py, move_to_a_moveit.py, move_to_b_moveit.py) before it executes.
PATH_MAX_Z_MM = 900.0
# Maximum plan requests per height-limited move; rejected plans never execute.
PATH_PLANNING_ATTEMPTS = 20
# Soft preference, never a reason to fail: within those attempts the first plan that stays under the
# ceiling and keeps every waypoint within this many degrees of level (the target's tool orientation,
# ignoring turns about global Z) is used; otherwise the flattest plan under the ceiling is used
# (smallest max tilt, then smallest mean tilt). Tilt already present at the start is not excused.
PATH_TILT_PREFERRED_DEG = 10.0
# Arm posture at every pattern point: joints 3, 4 and 5 (link_3..link_5 origins) may not be below the
# flange (joint 6, link_6 origin). Checked on the planned goal before moving and along the descent
# (predicted with IK, see below). Heuristic on joint centres only: not the link casings, not the
# brick/tool, not the table (which MoveIt does not know), and not a controller safety limit.
CHECK_ARM_ABOVE_FLANGE = False
# End of every planned MoveIt trajectory: joints 3, 4 and 5 (link_3..link_5 origins) may not be below
# joint 6 (link_6 origin), within ARM_ABOVE_FLANGE_TOL_MM. A plan that fails is rejected and the next
# one is requested (counts towards PATH_PLANNING_ATTEMPTS); it never executes. Joint centres only.
CHECK_END_POSTURE = True
# For pattern points using joint-goal search, try this many IK seeds and planning requests at most.
# An IK solution must pass the same end-posture check before it is sent to the planner.
IK_GOAL_SEARCH_ATTEMPTS = 20
# With the tool horizontal, joints 4, 5 and 6 are at the same height by geometry; this absorbs rounding.
ARM_ABOVE_FLANGE_TOL_MM = 2.0
# Descent prediction: IK every this many mm down, each seeded with the previous step. If any joint
# would jump more than DESCENT_MAX_JOINT_STEP_DEG between steps the arm changes configuration, so the
# prediction is not trusted and the robot does not move.
DESCENT_CHECK_STEP_MM = 10.0
DESCENT_MAX_JOINT_STEP_DEG = 10.0

# --- Slow descent until contact (touch_down) ---
# Fixed, NOT tied to VELOCITY_SCALING: 12.5 mm/s stopped cleanly on contact; 25 mm/s (after raising
# VELOCITY_SCALING to 0.1) ended in collision alarm 7060 at the contact, most likely from the harder hit.
DESCENT_SPEED_MM_S = 12.5
DESCENT_ACC_MM_S2 = 100.0
FORCE_LIMIT_N = 20.0                  # real robot: this much extra force on the tool = contact
VACUUM_DELAY_S = 2.0                  # after contact, wait this long, then toggle the vacuum (vacuum.py)

# --- Tool weight on the controller (payload) ---
# The controller's collision detection needs the weight it carries. If its tool profile only has the
# gripper, a held brick looks like an external force (alarm 7060 COLLISION_VIOLATION).
# When all values below are filled in, the scripts register two tool profiles on the controller
# (gripper alone, gripper + brick) and activate the one matching the vacuum state ONCE, at the start of the run.
# It is never switched afterwards (not on vacuum toggles).
# None = leave the controller's tool setting alone (a warning is logged).
# Take the gripper values from its tool profile on the teach pendant (Tool Weight).
# Estimates from the sizes, assuming both are centred on the tool axis (flange Z) and stacked along it:
#   gripper 200 x 100 mm, 60 mm deep from the flange -> centre 30 mm out
#   brick   200 x 100 mm, 80 mm thick, held under the gripper -> centre 60 + 40 = 100 mm out
# Setting the profile puts the robot in MANUAL mode for a moment (robot standing still), then back.
GRIPPER_WEIGHT_KG = 1.0
GRIPPER_COG_MM = [0.0, 0.0, 30.0]     # gripper centre of gravity [x, y, z] in mm, flange frame
BRICK_WEIGHT_KG = 5.0                 # weighed brick
BRICK_COG_MM = [0.0, 0.0, 100.0]      # centre of the held brick [x, y, z] in mm, flange frame
TOOL_NAME_EMPTY = 'brick_gripper'
TOOL_NAME_WITH_BRICK = 'brick_gripper_brick'

# Simulation brick (mujoco/brick_scene.xml): centre (550, -350), 200 x 100 mm, top at z = 380 mm.
# The emulator measures no forces, so in the sim contact = tool box bottom reaching this brick.
SIM_BRICK_X_MM = (450.0, 650.0)
SIM_BRICK_Y_MM = (-400.0, -300.0)
SIM_BRICK_TOP_MM = 380.0
