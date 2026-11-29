#!/usr/bin/env python3
"""Brick pattern: for every point, move above it, slowly down until contact (at most the max descent),
then straight back up the same distance before moving on to the next point.
Every point is reached in its own tool orientation. Travel uses OMPL with a maximum flange height
and end-posture check, and replans rejected paths. The optional descent-posture check is disabled.
Edit the SETTINGS below; everything else is in robot_config.py and robot_motion.py.

    ros2 run m1013_brick brick_pattern.py

Needs the robot driver and MoveIt running:
    sim:  ./run.sh brick moveit:=true
    real: GUI connect, then  ros2 launch m1013_brick moveit.launch.py
"""
import sys

from robot_config import CHECK_ARM_ABOVE_FLANGE, PATH_MAX_Z_MM, TOOL_ROLL_DEG
from robot_motion import TOOL_DIRECTIONS, Robot, _qmul, _qz, turns_only_about_z

# ======================= SETTINGS =======================
DIRECTION = '-x'                    # default tool direction: '+x', '-x', '+y', '-y' or 'down'
MAX_DESCENT_MM = 350.0               # default: each touch-down goes down at most this far (0 = only the MoveIt move)

# One line per touch-down, run top to bottom:
#   (flange/link_6 position [x, y, z] in mm relative to base_link, tool direction, max descent mm)
PATTERN = [
    ([38.0, -510.0, 400.0], DIRECTION, MAX_DESCENT_MM),
    ([-685.0 - 100.0, 0.0 + 300.0, 400.0], DIRECTION, MAX_DESCENT_MM),
    ([38.0, -510.0, 400.0], DIRECTION, MAX_DESCENT_MM),
    ([-685.0 - 100.0, -202.0  + 300.0, 400.0], '+y', MAX_DESCENT_MM),
    ([-685.0, -510.0, 400.0], DIRECTION, 0.0),             # last point: only move above, no descent
]
REPEAT = 1                  # how many times to run the whole PATTERN
KEEP_TOOL_LEVEL = False     # True: check planned travel waypoints for tilt and height before execution
IK_GOAL_SEARCH_POINTS = {4} # 1-based pattern points: search for an acceptable IK joint goal first
STOP_IF_NO_CONTACT = False  # True: stop the pattern when a descent touches nothing (after lifting back up)
# ========================================================


def between_steps(robot, step):
    """Runs after every touch-down and lift. Placeholder for the next action (e.g. a colleague's function)."""
    pass


def pattern_problems():
    """Points whose tool orientation is not the first point's turned about the global Z axis only."""
    first = _qmul(TOOL_DIRECTIONS[PATTERN[0][1]], _qz(TOOL_ROLL_DEG))
    return [f'point {i + 1} ({direction})' for i, (_, direction, _) in enumerate(PATTERN)
            if not turns_only_about_z(first, _qmul(TOOL_DIRECTIONS[direction], _qz(TOOL_ROLL_DEG)))]


def main():
    bad = pattern_problems() if KEEP_TOOL_LEVEL else []
    if bad:
        print('These pattern points would tilt the tool compared with the first point: ' + ', '.join(bad),
              file=sys.stderr)
        return 1
    with Robot('brick_pattern') as robot:
        robot.log.info(f'Start pose (x y z rx ry rz): {robot.pose()}')
        if not robot.sync_payload():
            return 1
        total = len(PATTERN) * REPEAT
        step = 0
        for _ in range(REPEAT):
            for point, (above_mm, direction, max_descent_mm) in enumerate(PATTERN, 1):
                step += 1
                result = robot.touch_down(above_mm, direction, max_descent_mm,
                                          label=f'step {step}/{total}', flange_target=True,
                                          keep_level=KEEP_TOOL_LEVEL, lift_back=True,
                                          check_posture=CHECK_ARM_ABOVE_FLANGE, max_z_mm=PATH_MAX_Z_MM,
                                          search_joint_goal=point in IK_GOAL_SEARCH_POINTS)
                if result is None or (result is False and STOP_IF_NO_CONTACT):
                    robot.log.error(f'Step {step}/{total} failed; stopping the pattern.')
                    return 1
                between_steps(robot, step)
        robot.log.info(f'Pattern done: {total} touch-downs.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
