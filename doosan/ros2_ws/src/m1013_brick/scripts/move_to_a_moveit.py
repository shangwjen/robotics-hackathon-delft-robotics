#!/usr/bin/env python3
"""Move the cup to point A with MoveIt (self-collision free, tool box attached), tool looking +X.

    ros2 run m1013_brick move_to_a_moveit.py              # default A
    ros2 run m1013_brick move_to_a_moveit.py 550 0 600    # your own x y z (cup, mm)

Needs the robot driver and MoveIt running (see robot_motion.py). Shared settings: robot_config.py.
"""
import sys

from rclpy.utilities import remove_ros_args

from robot_config import VELOCITY_SCALING
from robot_motion import Robot

POINT_A_MM = [550.0, -350.0, 580.0]   # cup x, y, z
DIRECTION = '+x'
ROLL_DEG = 180.0                      # the same tool pose A has always used
VELOCITY = VELOCITY_SCALING / 4       # a quarter of the normal MoveIt speed


def main():
    args = remove_ros_args(sys.argv)[1:]
    cup = [float(v) for v in args[:3]] if len(args) >= 3 else POINT_A_MM
    with Robot('move_to_a_moveit') as robot:
        robot.log.info(f'Current controller TCP pose (x y z rx ry rz): {robot.pose()}')
        return 0 if robot.move_to(cup, DIRECTION, ROLL_DEG, velocity_scaling=VELOCITY, label='A') else 1


if __name__ == '__main__':
    sys.exit(main())
