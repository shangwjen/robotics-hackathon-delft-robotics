#!/usr/bin/env python3
"""Brick pattern: run touch-downs (move above a brick, then slowly down until contact) one after another.
Edit the SETTINGS below; everything else is in robot_config.py and robot_motion.py.

    ros2 run m1013_brick brick_pattern.py

Needs the robot driver and MoveIt running:
    sim:  ./run.sh brick moveit:=true
    real: GUI connect, then  ros2 launch m1013_brick moveit.launch.py
"""
import sys

from robot_motion import Robot

# ======================= SETTINGS =======================
B_ABOVE_MM = [-685.0, 0.0, 400.0]   # reference cup position above the brick [x, y, z] (mm, robot base)
DIRECTION = '-x'                    # default tool direction: '+x', '-x', '+y', '-y' or 'down'
MAX_DESCENT_MM = 50.0               # default: each touch-down goes down at most this far (0 = only the MoveIt move)

# One line per touch-down, run top to bottom:
#   (offset [dx, dy, dz] mm added to B_ABOVE_MM, tool direction, max descent mm)
PATTERN = [
    ([0.0, -200.0, 0.0], DIRECTION, MAX_DESCENT_MM),
    ([0.0, -100.0, 0.0], DIRECTION, MAX_DESCENT_MM),
    ([0.0,    0.0, 0.0], DIRECTION, MAX_DESCENT_MM),
    ([0.0,  100.0, 0.0], DIRECTION, MAX_DESCENT_MM),
    ([0.0,  200.0, 0.0], DIRECTION, 0.0),             # last point: only move above, no descent
]
REPEAT = 1                  # how many times to run the whole PATTERN
STOP_IF_NO_CONTACT = True   # stop when a touch-down reaches its max descent without touching anything
# ========================================================


def between_steps(robot, step):
    """Runs after every touch-down. Placeholder for the next action (e.g. a colleague's function)."""
    pass


def main():
    with Robot('brick_pattern') as robot:
        robot.log.info(f'Start pose (x y z rx ry rz): {robot.pose()}')
        total = len(PATTERN) * REPEAT
        step = 0
        for _ in range(REPEAT):
            for offset_mm, direction, max_descent_mm in PATTERN:
                step += 1
                above_mm = [b + o for b, o in zip(B_ABOVE_MM, offset_mm)]
                result = robot.touch_down(above_mm, direction, max_descent_mm, label=f'step {step}/{total}')
                if result is None or (result is False and STOP_IF_NO_CONTACT):
                    robot.log.error(f'Step {step}/{total} failed; stopping the pattern.')
                    return 1
                between_steps(robot, step)
        robot.log.info(f'Pattern done: {total} touch-downs.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
