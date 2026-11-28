#!/usr/bin/env python3
"""Move the tool to point A with MoveIt, tool pointing sideways (along base +X),
avoiding collisions of the robot with itself, including a box that stands in for the real tool.

Needs MoveIt running:  ./run.sh brick moveit:=true  (sim)
                       or  ros2 launch m1013_brick moveit.launch.py  (any running driver, also the real robot)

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
from rcl_interfaces.srv import GetParameters
from sensor_msgs.msg import JointState

NS = '/dsr01'
GROUP = 'manipulator'
BASE_FRAME = 'base_link'
FLANGE_LINK = 'link_6'

POINT_A_MM = [550.0, -350.0, 580.0]   # cup x, y, z
TOOL_LENGTH_MM = 150.0                # flange to cup face (sim suction tool, see config/brick_task.yaml)

TOOL_BOX_MM = [300.0, 300.0, 100.0]   # width a, width b (across the tool axis), depth (along the tool axis)

# Where the tool can point: flange orientation (quaternion x, y, z, w; the tool axis is link_6 +Z)
# and the base direction from the flange to the cup.
TOOL_DIRECTIONS = {
    '+x': ((0.0, math.sqrt(0.5), 0.0, math.sqrt(0.5)), (1.0, 0.0, 0.0)),    # 90 deg about base Y
    '-x': ((0.0, -math.sqrt(0.5), 0.0, math.sqrt(0.5)), (-1.0, 0.0, 0.0)),  # -90 deg about base Y
    'down': ((1.0, 0.0, 0.0, 0.0), (0.0, 0.0, -1.0)),                       # 180 deg about base X
}

VELOCITY_SCALING = 0.2                # fraction of the joint speed limits
MOVE_TO_A_VELOCITY_SCALING = VELOCITY_SCALING / 4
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
        raise RuntimeError(f'{NS}/apply_planning_scene not available. Is MoveIt running? Start: ros2 launch m1013_brick moveit.launch.py')
    fut = cli.call_async(ApplyPlanningScene.Request(scene=scene))
    rclpy.spin_until_future_complete(node, fut, timeout_sec=10.0)
    if fut.result() is None or not fut.result().success:
        raise RuntimeError('Could not attach the tool box')


def goal_constraints(flange_xyz_m, orientation):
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
    ori.orientation.x, ori.orientation.y, ori.orientation.z, ori.orientation.w = orientation

    return Constraints(position_constraints=[pos], orientation_constraints=[ori])


def current_flange_posx(node):
    cli = node.create_client(GetCurrentPosx, f'{NS}/aux_control/get_current_posx')
    if not cli.wait_for_service(timeout_sec=5.0):
        return None
    fut = cli.call_async(GetCurrentPosx.Request(ref=0))
    rclpy.spin_until_future_complete(node, fut, timeout_sec=5.0)
    res = fut.result()
    return [round(v, 1) for v in res.task_pos_info[0].data[:6]] if res and res.success else None


def joints_outside_moveit_limits(node):
    """Compare the live joint angles with the limits the running MoveIt uses.
    Returns a list of readable problems (empty = all inside), or None if it could not check."""
    msgs = []
    sub = node.create_subscription(JointState, f'{NS}/joint_states', msgs.append, 10)
    for _ in range(50):
        if msgs:
            break
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_subscription(sub)
    cli = node.create_client(GetParameters, f'{NS}/move_group/get_parameters')
    if not msgs or not cli.wait_for_service(timeout_sec=5.0):
        return None
    js = msgs[-1]
    names = [n for n in js.name if n.startswith('joint_')]
    keys = [f'robot_description_planning.joint_limits.{n}.{b}_position' for n in names for b in ('min', 'max')]
    fut = cli.call_async(GetParameters.Request(names=keys))
    rclpy.spin_until_future_complete(node, fut, timeout_sec=5.0)
    if fut.result() is None:
        return None
    vals = [v.double_value for v in fut.result().values]
    problems = []
    for i, n in enumerate(names):
        lo, hi = vals[2 * i], vals[2 * i + 1]
        q = js.position[js.name.index(n)]
        if not lo <= q <= hi:
            problems.append(f'{n} is at {math.degrees(q):.1f} deg, MoveIt allows '
                            f'{math.degrees(lo):.1f} .. {math.degrees(hi):.1f} deg')
    return problems


def move_cup_to(node, cup_xyz_mm, label='target', direction='+x',
                velocity_scaling=VELOCITY_SCALING, tool_roll_deg=0.0):
    """Plan with MoveIt and move the cup to cup_xyz_mm with the tool pointing `direction`
    (a key of TOOL_DIRECTIONS), avoiding self-collision. tool_roll_deg turns the tool about its
    own axis (positive = joint 6 positive). Returns True when the robot arrived."""
    log = node.get_logger()
    x, y, z = cup_xyz_mm
    orientation, axis = TOOL_DIRECTIONS[direction]
    if tool_roll_deg:
        # Rotate about the flange's own Z axis (joint 6): q * (0, 0, sin(h), cos(h)).
        qx, qy, qz, qw = orientation
        h = math.radians(tool_roll_deg) / 2.0
        s, c = math.sin(h), math.cos(h)
        orientation = (qx * c + qy * s, qy * c - qx * s, qz * c + qw * s, qw * c - qz * s)
    # The cup is TOOL_LENGTH_MM in front of the flange along the tool axis, so the flange is that much behind it.
    flange_m = tuple((c - TOOL_LENGTH_MM * a) / 1000.0 for c, a in zip(cup_xyz_mm, axis))

    action = ActionClient(node, MoveGroup, f'{NS}/move_action')
    if not action.wait_for_server(timeout_sec=10.0):
        log.error(f'MoveIt is not running ({NS}/move_action not found). '
                  'Start it with: ros2 launch m1013_brick moveit.launch.py')
        return False

    problems = joints_outside_moveit_limits(node)
    if problems:
        for p in problems:
            log.error(f'Start position outside MoveIt joint limits: {p}')
        log.error('MoveIt cannot plan from here. Jog that joint back inside the range (control panel or '
                  'teach pendant), then run again.')
        return False
    if problems is None:
        log.warning('Could not check the joint limits before planning; continuing.')

    attach_tool_box(node)
    log.info(f'Tool box {TOOL_BOX_MM} mm attached to {FLANGE_LINK}')

    goal = MoveGroup.Goal()
    req = goal.request
    req.group_name = GROUP
    req.start_state.is_diff = True               # start from wherever the robot is now
    req.goal_constraints = [goal_constraints(flange_m, orientation)]
    req.num_planning_attempts = 5
    req.allowed_planning_time = PLANNING_TIME_S
    req.max_velocity_scaling_factor = velocity_scaling
    req.max_acceleration_scaling_factor = ACCELERATION_SCALING
    goal.planning_options.plan_only = False      # plan and execute
    goal.planning_options.planning_scene_diff.is_diff = True
    goal.planning_options.planning_scene_diff.robot_state.is_diff = True

    log.info(f'Planning to {label}: cup at ({x:.0f}, {y:.0f}, {z:.0f}) mm, tool pointing {direction}, '
             f'rolled {tool_roll_deg:+.0f} deg')
    send = action.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, send, timeout_sec=ACCEPT_TIMEOUT_S)
    handle = send.result()
    if handle is None or not handle.accepted:
        log.error('MoveIt did not accept the goal. Restart MoveIt: ros2 launch m1013_brick moveit.launch.py')
        return False
    res_fut = handle.get_result_async()
    rclpy.spin_until_future_complete(node, res_fut, timeout_sec=MOTION_TIMEOUT_S)
    if not res_fut.done():
        log.error(f'No result after {MOTION_TIMEOUT_S:.0f} s, cancelling the motion.')
        cancel = handle.cancel_goal_async()
        rclpy.spin_until_future_complete(node, cancel, timeout_sec=5.0)
        return False
    code = res_fut.result().result.error_code.val

    if code != MoveItErrorCodes.SUCCESS:
        names = {v: k for k, v in vars(MoveItErrorCodes).items() if isinstance(v, int)}
        log.error(f'MoveIt failed: {names.get(code, code)}. See the terminal running MoveIt (move_group) for details.')
        return False
    log.info(f'Arrived. Flange pose (x y z rx ry rz): {current_flange_posx(node)}')
    return True


def main():
    rclpy.init(args=sys.argv)
    node = rclpy.create_node('move_to_a_moveit')

    args = remove_ros_args(sys.argv)[1:]
    cup = [float(v) for v in args[:3]] if len(args) >= 3 else POINT_A_MM

    node.get_logger().info(f'Current flange pose (x y z rx ry rz): {current_flange_posx(node)}')
    ok = move_cup_to(node, cup, 'A', velocity_scaling=MOVE_TO_A_VELOCITY_SCALING)

    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
