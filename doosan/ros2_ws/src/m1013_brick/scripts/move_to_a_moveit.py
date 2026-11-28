#!/usr/bin/env python3
"""Move the tool to point A with MoveIt, tool pointing sideways (along base +X),
avoiding collisions of the robot with itself, including a box that stands in for the real tool.

Needs MoveIt running:  ./run.sh brick moveit:=true

The tool box (attached to link_6, the flange) is centred on the tool axis:
  300 x 300 mm across the axis (150 mm to each side), 100 mm deep, starting at the flange face.

Positions are in mm, relative to the robot base, and refer to the suction CUP
(TOOL_LENGTH_MM in front of the flange along the tool axis).

    ros2 run m1013_brick move_to_a_moveit.py              # default A
    ros2 run m1013_brick move_to_a_moveit.py 550 0 600    # your own x y z (cup, mm)
"""
import math
import sys

import rclpy
from rclpy.action import ActionClient
from rclpy.utilities import remove_ros_args
from geometry_msgs.msg import Pose
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (AttachedCollisionObject, CollisionObject, Constraints, MoveItErrorCodes,
                             OrientationConstraint, PlanningScene, PositionConstraint)
from moveit_msgs.srv import ApplyPlanningScene
from shape_msgs.msg import SolidPrimitive
from dsr_msgs2.srv import GetCurrentPosx

NS = '/dsr01'
GROUP = 'manipulator'
BASE_FRAME = 'base_link'
FLANGE_LINK = 'link_6'

POINT_A_MM = [550.0, -350.0, 580.0]   # cup x, y, z
TOOL_LENGTH_MM = 150.0                # flange to cup face (sim suction tool, see config/brick_task.yaml)

TOOL_BOX_MM = [300.0, 300.0, 100.0]   # width a, width b (across the tool axis), depth (along the tool axis)

# Flange orientation with the tool axis (link_6 +Z) along base +X: 90 deg about base Y. (x, y, z, w)
TOOL_ALONG_X = (0.0, math.sqrt(0.5), 0.0, math.sqrt(0.5))

VELOCITY_SCALING = 0.2                # fraction of the joint speed limits
ACCELERATION_SCALING = 0.2
PLANNING_TIME_S = 10.0
ACCEPT_TIMEOUT_S = 15.0               # MoveIt must accept the goal within this time
MOTION_TIMEOUT_S = 120.0              # planning + execution must finish within this time


def attach_tool_box(node):
    box = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[v / 1000.0 for v in TOOL_BOX_MM])
    pose = Pose()
    pose.position.z = TOOL_BOX_MM[2] / 2000.0   # box goes from the flange face to 100 mm in front of it
    pose.orientation.w = 1.0

    obj = CollisionObject(id='tool_box', operation=CollisionObject.ADD, primitives=[box], primitive_poses=[pose])
    obj.header.frame_id = FLANGE_LINK
    # The box may touch the flange it is mounted on; every other robot link is checked.
    attached = AttachedCollisionObject(link_name=FLANGE_LINK, object=obj, touch_links=[FLANGE_LINK])

    scene = PlanningScene(is_diff=True)
    scene.robot_state.is_diff = True
    scene.robot_state.attached_collision_objects = [attached]

    cli = node.create_client(ApplyPlanningScene, f'{NS}/apply_planning_scene')
    if not cli.wait_for_service(timeout_sec=10.0):
        raise RuntimeError(f'{NS}/apply_planning_scene not available. Is MoveIt running (moveit:=true)?')
    fut = cli.call_async(ApplyPlanningScene.Request(scene=scene))
    rclpy.spin_until_future_complete(node, fut)
    if not fut.result().success:
        raise RuntimeError('Could not attach the tool box')


def goal_constraints(flange_xyz_m):
    pos = PositionConstraint(link_name=FLANGE_LINK, weight=1.0)
    pos.header.frame_id = BASE_FRAME
    region = SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.001])   # 1 mm
    centre = Pose()
    centre.position.x, centre.position.y, centre.position.z = flange_xyz_m
    centre.orientation.w = 1.0
    pos.constraint_region.primitives = [region]
    pos.constraint_region.primitive_poses = [centre]

    ori = OrientationConstraint(link_name=FLANGE_LINK, weight=1.0,
                                absolute_x_axis_tolerance=0.01,
                                absolute_y_axis_tolerance=0.01,
                                absolute_z_axis_tolerance=0.01)
    ori.header.frame_id = BASE_FRAME
    ori.orientation.x, ori.orientation.y, ori.orientation.z, ori.orientation.w = TOOL_ALONG_X

    return Constraints(position_constraints=[pos], orientation_constraints=[ori])


def current_flange_posx(node):
    cli = node.create_client(GetCurrentPosx, f'{NS}/aux_control/get_current_posx')
    if not cli.wait_for_service(timeout_sec=5.0):
        return None
    fut = cli.call_async(GetCurrentPosx.Request(ref=0))
    rclpy.spin_until_future_complete(node, fut, timeout_sec=5.0)
    res = fut.result()
    return [round(v, 1) for v in res.task_pos_info[0].data[:6]] if res and res.success else None


def main():
    rclpy.init(args=sys.argv)
    node = rclpy.create_node('move_to_a_moveit')
    log = node.get_logger()

    args = remove_ros_args(sys.argv)[1:]
    x, y, z = [float(v) for v in args[:3]] if len(args) >= 3 else POINT_A_MM
    # The cup is TOOL_LENGTH_MM in front of the flange along +X, so the flange is that much behind it.
    flange_m = ((x - TOOL_LENGTH_MM) / 1000.0, y / 1000.0, z / 1000.0)

    log.info(f'Current flange pose (x y z rx ry rz): {current_flange_posx(node)}')

    action = ActionClient(node, MoveGroup, f'{NS}/move_action')
    if not action.wait_for_server(timeout_sec=10.0):
        log.error(f'MoveIt is not running ({NS}/move_action not found). '
                  'Start the sim with: ./run.sh brick moveit:=true')
        rclpy.shutdown()
        return 1

    attach_tool_box(node)
    log.info(f'Tool box {TOOL_BOX_MM} mm attached to {FLANGE_LINK}')

    goal = MoveGroup.Goal()
    req = goal.request
    req.group_name = GROUP
    req.start_state.is_diff = True               # start from wherever the robot is now
    req.goal_constraints = [goal_constraints(flange_m)]
    req.num_planning_attempts = 5
    req.allowed_planning_time = PLANNING_TIME_S
    req.max_velocity_scaling_factor = VELOCITY_SCALING
    req.max_acceleration_scaling_factor = ACCELERATION_SCALING
    goal.planning_options.plan_only = False      # plan and execute
    goal.planning_options.planning_scene_diff.is_diff = True
    goal.planning_options.planning_scene_diff.robot_state.is_diff = True

    log.info(f'Planning to A: cup at ({x:.0f}, {y:.0f}, {z:.0f}) mm, tool pointing +X')
    send = action.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, send, timeout_sec=ACCEPT_TIMEOUT_S)
    handle = send.result()
    if handle is None or not handle.accepted:
        log.error('MoveIt did not accept the goal. Restart the sim with: ./run.sh brick moveit:=true')
        rclpy.shutdown()
        return 1
    res_fut = handle.get_result_async()
    rclpy.spin_until_future_complete(node, res_fut, timeout_sec=MOTION_TIMEOUT_S)
    if not res_fut.done():
        log.error(f'No result after {MOTION_TIMEOUT_S:.0f} s, cancelling the motion.')
        cancel = handle.cancel_goal_async()
        rclpy.spin_until_future_complete(node, cancel, timeout_sec=5.0)
        rclpy.shutdown()
        return 1
    code = res_fut.result().result.error_code.val

    if code == MoveItErrorCodes.SUCCESS:
        log.info(f'Arrived. Flange pose (x y z rx ry rz): {current_flange_posx(node)}')
    else:
        names = {v: k for k, v in vars(MoveItErrorCodes).items() if isinstance(v, int)}
        log.error(f'MoveIt failed: {names.get(code, code)}. See the terminal running the sim for details.')

    rclpy.shutdown()
    return 0 if code == MoveItErrorCodes.SUCCESS else 1


if __name__ == '__main__':
    sys.exit(main())
