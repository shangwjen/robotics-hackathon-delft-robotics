#!/usr/bin/env python3
"""Moves the tool (arm_0_tool0) with MoveIt, pointing straight down:

1. to A, from wherever the arm is now (MoveIt plans a free path around the table and the brick);
2. from A to B in a straight line, keeping the tool pointing down the whole way (a Cartesian
   path: the orientation stays fixed, and it fails if the line would hit something).

Positions are in the arm's base frame (arm_0_base_link: x forward, y left, z up, in metres).
Set them in TARGET_A and TARGET_B below, or give them on the command line:

    python3 move_to_pose.py                                       # uses TARGET_A and TARGET_B
    python3 move_to_pose.py 0.104 0.913 1.045 0.106 0.915 0.747   # ax ay az bx by bz
"""
import sys

import rclpy
from geometry_msgs.msg import Pose, Quaternion
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (BoundingVolume, Constraints, MoveItErrorCodes,
                             OrientationConstraint, PositionConstraint)
from moveit_msgs.srv import GetCartesianPath
from rclpy.action import ActionClient
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive

NS = "/a200_0000"
GROUP = "arm_0"
BASE = "arm_0_base_link"
TOOL = "arm_0_tool0"

TARGET_A = (0.104, 0.913, 1.045)
TARGET_B = (0.106, 0.915, 0.747)
# Quaternion (x, y, z, w) that points the tool straight down.
LOOK_DOWN = Quaternion(x=0.0, y=1.0, z=0.0, w=0.0)
SPEED = 0.3  # fraction of the arm's maximum joint speed and acceleration


def tool_pose(xyz):
    pose = Pose(orientation=LOOK_DOWN)
    pose.position.x, pose.position.y, pose.position.z = xyz
    return pose


class MoveToPose(Node):
    def __init__(self):
        super().__init__("move_to_pose")
        self.move_group = ActionClient(self, MoveGroup, f"{NS}/move_action")
        self.execute = ActionClient(self, ExecuteTrajectory, f"{NS}/execute_trajectory")
        self.cartesian = self.create_client(GetCartesianPath, f"{NS}/compute_cartesian_path")

    def wait(self, future):
        rclpy.spin_until_future_complete(self, future)
        return future.result()

    def run_action(self, client, goal, name):
        if not client.wait_for_server(timeout_sec=10.0):
            raise RuntimeError(f"MoveIt is not running (no action server for {name})")
        handle = self.wait(client.send_goal_async(goal))
        if not handle.accepted:
            raise RuntimeError(f"MoveIt rejected the goal for {name}")
        code = self.wait(handle.get_result_async()).result.error_code.val
        if code != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(f"moving to {name} failed, MoveIt error code {code} "
                               "(see moveit_msgs/msg/MoveItErrorCodes)")
        self.get_logger().info(f"reached {name}")

    def move_to(self, xyz, name):
        """Plans a free path from wherever the arm is and ends with the tool pointing down."""
        region = BoundingVolume()
        region.primitives.append(SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.005]))
        region.primitive_poses.append(tool_pose(xyz))
        position = PositionConstraint(link_name=TOOL, constraint_region=region, weight=1.0)
        position.header.frame_id = BASE
        orientation = OrientationConstraint(
            link_name=TOOL, orientation=LOOK_DOWN, absolute_x_axis_tolerance=0.01,
            absolute_y_axis_tolerance=0.01, absolute_z_axis_tolerance=0.01, weight=1.0)
        orientation.header.frame_id = BASE

        goal = MoveGroup.Goal()
        request = goal.request
        request.group_name = GROUP
        request.goal_constraints.append(
            Constraints(position_constraints=[position], orientation_constraints=[orientation]))
        request.num_planning_attempts = 5
        request.allowed_planning_time = 5.0
        request.max_velocity_scaling_factor = SPEED
        request.max_acceleration_scaling_factor = SPEED
        request.start_state.is_diff = True  # start from wherever the arm is now
        goal.planning_options.plan_only = False  # plan and execute
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True

        self.get_logger().info(f"moving the tool to {name}: x={xyz[0]} y={xyz[1]} z={xyz[2]}, "
                               "pointing down")
        self.run_action(self.move_group, goal, name)

    def move_straight_to(self, xyz, name):
        """Moves the tool in a straight line from where it is now, keeping it pointing down."""
        request = GetCartesianPath.Request()
        request.header.frame_id = BASE
        request.start_state.is_diff = True
        request.group_name = GROUP
        request.link_name = TOOL
        request.waypoints = [tool_pose(xyz)]
        request.max_step = 0.01  # check the line every centimetre
        request.avoid_collisions = True
        request.max_velocity_scaling_factor = SPEED
        request.max_acceleration_scaling_factor = SPEED

        if not self.cartesian.wait_for_service(timeout_sec=10.0):
            raise RuntimeError(f"MoveIt is not running ({NS}/compute_cartesian_path not found)")
        self.get_logger().info(f"moving the tool in a straight line to {name}: x={xyz[0]} "
                               f"y={xyz[1]} z={xyz[2]}, pointing down the whole way")
        response = self.wait(self.cartesian.call_async(request))
        if response.error_code.val != MoveItErrorCodes.SUCCESS or response.fraction < 0.999:
            raise RuntimeError(
                f"the straight line to {name} is not possible: only {response.fraction:.0%} of "
                "it is reachable without collisions or joint limits")
        goal = ExecuteTrajectory.Goal(trajectory=response.solution)
        self.run_action(self.execute, goal, name)


def main():
    if len(sys.argv) == 7:
        values = [float(v) for v in sys.argv[1:7]]
        target_a, target_b = tuple(values[:3]), tuple(values[3:])
    elif len(sys.argv) == 1:
        target_a, target_b = TARGET_A, TARGET_B
    else:
        sys.exit("usage: move_to_pose.py [ax ay az bx by bz]")
    rclpy.init()
    node = MoveToPose()
    try:
        node.move_to(target_a, "A")
        node.move_straight_to(target_b, "B")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
