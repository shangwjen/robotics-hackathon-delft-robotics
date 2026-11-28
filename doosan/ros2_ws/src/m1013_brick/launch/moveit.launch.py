"""Add MoveIt to an already running Doosan M1013 driver (simulator or real robot).

Start the driver first, any way you like:
  * real robot:  the control panel (./run.sh gui <IP>, press Connect) or ./run.sh real <IP>
  * simulator:   ./run.sh brick
then, in another terminal inside the container:
    ros2 launch m1013_brick moveit.launch.py            # gui:=false for no MoveIt RViz

It starts Doosan's dsr_moveit_controller in the running controller_manager (it runs next to
dsr_controller2, so DSR_ROBOT2 scripts and the control panel keep working), then move_group and
MoveIt RViz. Ctrl+C stops MoveIt only; the driver keeps running.

Joint limits come from config/moveit_joint_limits.yaml (joints 1, 4, 6: +-360 deg, like the robot).
"""
import re
import tempfile
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

NS = 'dsr01'
MODEL = 'm1013'


def launch_setup(context):
    from moveit_configs_utils import MoveItConfigsBuilder

    gui = LaunchConfiguration('gui')
    cfg_pkg = f'dsr_moveit_config_{MODEL}'
    limits = Path(get_package_share_directory('m1013_brick')) / 'config' / 'moveit_joint_limits.yaml'
    cfg = (MoveItConfigsBuilder(MODEL, 'robot_description', cfg_pkg)
           .robot_description(file_path=f'config/{MODEL}.urdf.xacro')
           .robot_description_semantic(file_path='config/dsr.srdf.xacro', mappings={'gripper': 'none'})
           .joint_limits(file_path=str(limits))   # absolute path: replaces the config package's file
           .trajectory_execution(file_path='config/moveit_controllers.yaml')
           .planning_pipelines(pipelines=['ompl', 'pilz_industrial_motion_planner'],
                               default_planning_pipeline='ompl')
           .to_moveit_configs())

    # Defined in dsr_controller2.yaml, which every Doosan driver launch loads.
    moveit_ctrl = Node(package='controller_manager', executable='spawner', namespace=NS,
                       arguments=['dsr_moveit_controller', '-c', 'controller_manager',
                                  '--controller-manager-timeout', '60'])
    move_group = Node(package='moveit_ros_move_group', executable='move_group', namespace=NS, output='screen',
                      parameters=[cfg.to_dict()])

    # Doosan's moveit.rviz has no namespace; point its MotionPlanning display at /dsr01.
    rviz_cfg = Path(get_package_share_directory(cfg_pkg)) / 'launch' / 'moveit.rviz'
    rviz_file = Path(tempfile.mkdtemp(prefix='m1013_moveit_')) / 'moveit.rviz'
    rviz_file.write_text(re.sub(r'Move Group Namespace:.*', f'Move Group Namespace: /{NS}', rviz_cfg.read_text()))
    rviz = Node(package='rviz2', executable='rviz2', name='rviz2_moveit', output='log',
                arguments=['-d', str(rviz_file)],
                parameters=[cfg.robot_description, cfg.robot_description_semantic, cfg.planning_pipelines,
                            cfg.robot_description_kinematics, cfg.joint_limits],
                condition=IfCondition(gui))

    return [moveit_ctrl, RegisterEventHandler(OnProcessExit(target_action=moveit_ctrl, on_exit=[move_group, rviz]))]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Start MoveIt RViz'),
        OpaqueFunction(function=launch_setup),
    ])
