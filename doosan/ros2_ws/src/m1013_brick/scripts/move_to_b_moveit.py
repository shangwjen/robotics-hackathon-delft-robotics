#!/usr/bin/env python3
"""One touch-down at B: MoveIt above the brick, then slowly straight down until contact
(real robot: measured tool force; sim: tool box reaching the sim brick). See Robot.touch_down.

    ros2 run m1013_brick move_to_b_moveit.py              # default B_ABOVE_MM
    ros2 run m1013_brick move_to_b_moveit.py -685 0 500   # your own start x y z (cup, mm)

For several touch-downs in a row use brick_pattern.py. Shared settings: robot_config.py.
"""
import sys

from rclpy.utilities import remove_ros_args

from robot_motion import Robot

B_ABOVE_MM = [-685.0, 0.0, 400.0]   # cup x, y, z where the descent starts
DIRECTION = '-x'                    # '+x', '-x', '+y', '-y' or 'down'
MAX_DESCENT_MM = 0.0                # never go further down than this (0 = only the MoveIt move)


def main():
    args = remove_ros_args(sys.argv)[1:]
    start = [float(v) for v in args[:3]] if len(args) >= 3 else B_ABOVE_MM
    with Robot('move_to_b_moveit') as robot:
        robot.log.info(f'Current controller TCP pose (x y z rx ry rz): {robot.pose()}')
        return 0 if robot.touch_down(start, DIRECTION, MAX_DESCENT_MM) else 1


if __name__ == '__main__':
    sys.exit(main())
