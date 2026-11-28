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
VELOCITY_SCALING = 0.2                # fraction of the joint speed limits
ACCELERATION_SCALING = 0.2
PLANNING_TIME_S = 10.0

# --- Slow descent until contact (touch_down) ---
M1013_MAX_TCP_SPEED_MM_S = 1000.0
DESCENT_SPEED_MM_S = VELOCITY_SCALING / 12 * M1013_MAX_TCP_SPEED_MM_S   # ~17 mm/s
DESCENT_ACC_MM_S2 = 100.0
FORCE_LIMIT_N = 20.0                  # real robot: this much extra force on the tool = contact
VACUUM_DELAY_S = 2.0                  # after contact, wait this long, then toggle the vacuum (vacuum.py)

# Simulation brick (mujoco/brick_scene.xml): centre (550, -350), 200 x 100 mm, top at z = 380 mm.
# The emulator measures no forces, so in the sim contact = tool box bottom reaching this brick.
SIM_BRICK_X_MM = (450.0, 650.0)
SIM_BRICK_Y_MM = (-400.0, -300.0)
SIM_BRICK_TOP_MM = 380.0
