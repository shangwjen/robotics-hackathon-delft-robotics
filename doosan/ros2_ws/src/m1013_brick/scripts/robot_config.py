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
VELOCITY_SCALING = 0.05                # fraction of the joint speed limits
ACCELERATION_SCALING = 0.2
PLANNING_TIME_S = 10.0
# After a move the real flange pose must be this close to the target, otherwise the script stops.
# (The controller reports "success" when the trajectory time is over, even if the robot did not get there.)
ARRIVAL_TOL_MM = 5.0
ARRIVAL_TOL_DEG = 2.0
# Pattern travel after the first point: the tool may only turn about the global Z axis (rz).
# Allowed tilt of the tool (any direction) during a move: MoveIt path constraint, and checked on every
# planned waypoint before the robot moves.
PATH_TILT_TOL_DEG = 15.0
CONSTRAINED_PLANNING_TIME_S = 20.0    # planning with a path constraint needs more time

# --- Best of several plans ---  # [Added by Claude, 2026-11-29]
# Every MoveIt move plans up to CANDIDATE_PLANS paths (one straight Pilz LIN line + OMPL plans), scores
# them and runs the best one. Score = peak flange height (mm) * PLAN_HEIGHT_WEIGHT
#                                    + worst tool tilt along the path (deg) * PLAN_TILT_WEIGHT  (lower = better)
# With the weights below, 1 deg of tilt counts as much as 10 mm of extra height.
CANDIDATE_PLANS = 20
PLAN_HEIGHT_WEIGHT = 1.0
PLAN_TILT_WEIGHT = 10.0
PLAN_BUDGET_S = 60.0                  # stop collecting plans after this long (keeps what it has)
PLAN_SCORE_SAMPLES = 20               # waypoints per plan used for the score (the chosen plan is checked fully)
# No plan at all: wait, then plan again, this many rounds before giving up.
PLAN_ROUNDS = 3
PLAN_RETRY_WAIT_S = 2.0
# [End of Claude addition]

# --- Slow descent until contact (touch_down) ---
M1013_MAX_TCP_SPEED_MM_S = 1000.0
DESCENT_SPEED_MM_S = VELOCITY_SCALING / 4 * M1013_MAX_TCP_SPEED_MM_S   # ~17 mm/s
DESCENT_ACC_MM_S2 = 100.0
FORCE_LIMIT_N = 20.0                  # real robot: this much extra force on the tool = contact
VACUUM_DELAY_S = 2.0                  # after contact, wait this long, then toggle the vacuum (vacuum.py)

# --- Tool weight on the controller (payload) ---
# The controller's collision detection needs the weight it carries. If its tool profile only has the
# gripper, a held brick looks like an external force (alarm 7060 COLLISION_VIOLATION).
# When all values below are filled in, the scripts register two tool profiles on the controller
# (gripper alone, gripper + brick) and switch between them whenever the vacuum is switched.
# None = leave the controller's tool setting alone (a warning is logged).
# Take the gripper values from its tool profile on the teach pendant (Tool Weight).
GRIPPER_WEIGHT_KG = 1.0              # e.g. 2.0
GRIPPER_COG_MM = [0.1, 0.1, 0.5]     # gripper centre of gravity [x, y, z] in the flange frame
BRICK_WEIGHT_KG = 5.0                 # weighed brick
BRICK_COG_MM = [0.5, 0.5, 0.5]                  # centre of the held brick [x, y, z] in the flange frame
TOOL_NAME_EMPTY = 'brick_gripper'
TOOL_NAME_WITH_BRICK = 'brick_gripper_brick'

# Simulation brick (mujoco/brick_scene.xml): centre (550, -350), 200 x 100 mm, top at z = 380 mm.
# The emulator measures no forces, so in the sim contact = tool box bottom reaching this brick.
SIM_BRICK_X_MM = (450.0, 650.0)
SIM_BRICK_Y_MM = (-400.0, -300.0)
SIM_BRICK_TOP_MM = 380.0
