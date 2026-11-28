#!/usr/bin/env python3
"""Move the suction cup from wherever it is to point A with a natural joint motion (movejx),
tool pointing straight down.

Default A: 20 cm above the centre of the brick (brick top is at z = 380 mm).
Positions are in mm, relative to the robot base, and refer to the suction CUP.

    ros2 run m1013_brick move_to_a.py              # default A
    ros2 run m1013_brick move_to_a.py 550 0 600    # your own x y z (cup, mm)
"""
import sys
import rclpy
from rclpy.utilities import remove_ros_args

ROBOT_ID = "dsr01"
ROBOT_MODEL = "m1013"

import DR_init  # noqa: E402  (Doosan's API must be configured before DSR_ROBOT2 is imported)
DR_init.__dsr__id = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL

# Middle of the table: [-0.685, -0.022, 0.702]
POINT_A_MM = [-500.0, -350.0, 400.0]   # cup x, y, z: 200 mm above the brick top (380 mm)
TOOL_LENGTH_MM = 150.0                # flange to cup face (same as config/brick_task.yaml)
TOOL_YAW_DEG = 0.0
JOINT_VEL_DEG_S = 5.0
JOINT_ACC_DEG_S2 = 5.0


def main():
    rclpy.init(args=sys.argv)
    node = rclpy.create_node('move_to_a', namespace=ROBOT_ID)
    DR_init.__dsr__node = node
    log = node.get_logger()

    from DSR_ROBOT2 import (movejx, posx, set_robot_mode, get_current_posx,
                            get_current_solution_space, ROBOT_MODE_AUTONOMOUS)

    args = remove_ros_args(sys.argv)[1:]
    x, y, z = [float(v) for v in args[:3]] if len(args) >= 3 else POINT_A_MM

    set_robot_mode(ROBOT_MODE_AUTONOMOUS)
    log.info(f"Current flange pose: {get_current_posx()}")

    # Keep the arm's current elbow/wrist arrangement so it doesn't flip on the way.
    sol = get_current_solution_space()
    target = posx(x, y, z + TOOL_LENGTH_MM, TOOL_YAW_DEG, 180.0, 0.0)   # flange pose, tool down
    log.info(f"Moving cup to A = ({x:.0f}, {y:.0f}, {z:.0f}) mm with movejx (sol={sol})")
    movejx(target, vel=JOINT_VEL_DEG_S, acc=JOINT_ACC_DEG_S2, sol=sol)

    log.info(f"Arrived. Flange pose: {get_current_posx()}")
    rclpy.shutdown()


if __name__ == '__main__':
    main()
