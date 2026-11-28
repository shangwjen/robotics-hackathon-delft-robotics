"""M1013 + suction tool + brick in MuJoCo, driven by Doosan's virtual controller.

Based on dsr_bringup2_mujoco.launch.py, but with our own scene, tool and suction plugin.
The emulator runs in its own container (host:=emulator) and is NOT started here.

moveit:=true also starts MoveIt (move_group + MoveIt RViz) and Doosan's dsr_moveit_controller,
the same way dsr_moveit_config_m1013/start.launch.py does. DSR_ROBOT2 scripts keep working.
"""
import re
import shutil
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler,
                            TimerAction, LogInfo)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit, OnProcessStart, OnShutdown
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

from dsr_mujoco.dsr_merge_gripper import merge_gripper
from dsr_mujoco.dsr_build_scene import build_scene
from dsr_bringup2.utils import read_update_rate

NS = 'dsr01'
MODEL = 'm1013'


def launch_setup(context):
    host = LaunchConfiguration('host').perform(context)
    port = LaunchConfiguration('port').perform(context)
    gui = LaunchConfiguration('gui')
    headless = LaunchConfiguration('headless').perform(context)

    pkg = Path(get_package_share_directory('m1013_brick'))
    dsr_models = Path(get_package_share_directory('dsr_description2')) / 'mujoco_models'

    # 1) Robot + suction tool, 2) our scene with meshdir pointing at Doosan's models
    out = Path(tempfile.mkdtemp(prefix='m1013_brick_'))
    robot_xml = merge_gripper(dsr_models / MODEL / f'{MODEL}.xml', pkg / 'mujoco' / 'suction_tool.xml', out)
    tree = ET.parse(pkg / 'mujoco' / 'brick_scene.xml')
    tree.getroot().find('compiler').set('meshdir', str(dsr_models))
    scene_src = out / 'brick_scene_src.xml'
    tree.write(scene_src, encoding='utf-8', xml_declaration=True)
    scene = build_scene(scene_src, robot_xml, out, f'{MODEL}.xml')

    xacro = PathJoinSubstitution([FindExecutable(name='xacro')])
    urdf = PathJoinSubstitution([FindPackageShare('dsr_description2'), 'xacro', f'{MODEL}.urdf.xacro'])

    # ---- Doosan side: driver talking to the (virtual) controller ----
    dsr_description = {'robot_description': ParameterValue(Command([
        xacro, ' ', urdf,
        ' color:=white name:=', NS, ' host:=', host, ' rt_host:=', host, ' port:=', port,
        ' mode:=virtual model:=', MODEL, ' update_rate:=', str(read_update_rate()),
    ]), value_type=str)}
    dsr_controllers = PathJoinSubstitution([FindPackageShare('dsr_controller2'), 'config', 'dsr_controller2.yaml'])

    control_node = Node(package='controller_manager', executable='ros2_control_node', namespace=NS,
                        parameters=[dsr_description, dsr_controllers], output='screen')
    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher', namespace=NS,
               parameters=[dsr_description, {'use_sim_time': True}], output='log')
    jsb = Node(package='controller_manager', executable='spawner', namespace=NS,
               arguments=['joint_state_broadcaster', '-c', 'controller_manager'])
    dsr_ctrl = Node(package='controller_manager', executable='spawner', namespace=NS,
                    arguments=['dsr_controller2', '-c', 'controller_manager'])
    rviz = Node(package='rviz2', executable='rviz2', namespace=NS, output='log',
                arguments=['-d', str(Path(get_package_share_directory('dsr_description2')) / 'rviz' / 'default.rviz')],
                parameters=[{'use_sim_time': True}], condition=IfCondition(gui))
    # Copies the controller's joint angles into MuJoCo
    mj_bridge = Node(package='dsr_bringup2', executable='mujoco_bridge', namespace=NS,
                     parameters=[{'model': MODEL}], output='log')

    # ---- MuJoCo side ----
    mj_ns = f'{NS}/mj'
    mj_description = {'robot_description': ParameterValue(Command([
        xacro, ' ', urdf, ' use_mujoco:=true color:=white namespace:=', mj_ns,
        ' gripper:=none mujoco_model:=', str(scene), ' headless:=', headless,
    ]), value_type=str)}
    mj_rsp = Node(package='robot_state_publisher', executable='robot_state_publisher', namespace=mj_ns,
                  parameters=[mj_description, {'use_sim_time': True}], output='log',
                  remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')])
    mj_node = Node(package='mujoco_ros2_control', executable='ros2_control_node', namespace=mj_ns, output='screen',
                   parameters=[str(pkg / 'config' / 'mujoco_controllers.yaml'),
                               str(pkg / 'config' / 'suction_plugin.yaml'),
                               {'use_sim_time': True}])
    mj_jsb = Node(package='controller_manager', executable='spawner', namespace=mj_ns,
                  arguments=['joint_state_broadcaster', '-c', 'controller_manager'])
    mj_pos = Node(package='controller_manager', executable='spawner', namespace=mj_ns,
                  arguments=['dsr_position_controller', '-c', 'controller_manager'])
    mj_spawners = RegisterEventHandler(OnProcessStart(target_action=mj_node,
                                       on_start=[TimerAction(period=0.5, actions=[mj_jsb, mj_pos])]))

    # Vacuum output on the controller -> suction in MuJoCo
    io_bridge = Node(package='m1013_brick', executable='io_suction_bridge.py', output='screen',
                     parameters=[str(pkg / 'config' / 'brick_task.yaml')])

    after_dsr_ctrl = [mj_rsp, mj_node, mj_spawners, io_bridge]
    if LaunchConfiguration('moveit').perform(context).lower() == 'true':
        after_dsr_ctrl += moveit_actions(dsr_description, gui, out)
    else:
        after_dsr_ctrl.append(rviz)

    # Start MuJoCo once the Doosan controller is up (same order as Doosan's launch)
    start_mujoco = RegisterEventHandler(OnProcessExit(target_action=dsr_ctrl, on_exit=after_dsr_ctrl))

    cleanup = RegisterEventHandler(OnShutdown(on_shutdown=lambda e, c: shutil.rmtree(out, ignore_errors=True)))

    return [LogInfo(msg=f'MuJoCo scene: {scene}'), control_node, rsp, jsb, dsr_ctrl, mj_bridge,
            start_mujoco, cleanup]


def moveit_actions(dsr_description, gui, out):
    """dsr_moveit_controller (FollowJointTrajectory into Doosan's driver), then move_group + MoveIt RViz."""
    from moveit_configs_utils import MoveItConfigsBuilder

    cfg_pkg = f'dsr_moveit_config_{MODEL}'
    cfg = (MoveItConfigsBuilder(MODEL, 'robot_description', cfg_pkg)
           .robot_description(file_path=f'config/{MODEL}.urdf.xacro')
           .robot_description_semantic(file_path='config/dsr.srdf.xacro', mappings={'gripper': 'none'})
           .trajectory_execution(file_path='config/moveit_controllers.yaml')
           .planning_pipelines(pipelines=['ompl', 'pilz_industrial_motion_planner'],
                               default_planning_pipeline='ompl')
           .to_moveit_configs())

    # Already defined in dsr_controller2.yaml; runs next to dsr_controller2 like in Doosan's MoveIt launch.
    moveit_ctrl = Node(package='controller_manager', executable='spawner', namespace=NS,
                       arguments=['dsr_moveit_controller', '-c', 'controller_manager'])
    # Our robot_description (virtual controller at host:=emulator) overrides the config package's one.
    move_group = Node(package='moveit_ros_move_group', executable='move_group', namespace=NS, output='screen',
                      parameters=[cfg.to_dict(), dsr_description])

    rviz_cfg = Path(get_package_share_directory(cfg_pkg)) / 'launch' / 'moveit.rviz'
    rviz_file = out / 'moveit.rviz'
    rviz_file.write_text(re.sub(r'Move Group Namespace:.*', f'Move Group Namespace: /{NS}', rviz_cfg.read_text()))
    rviz = Node(package='rviz2', executable='rviz2', name='rviz2_moveit', output='log',
                arguments=['-d', str(rviz_file)],
                parameters=[cfg.planning_pipelines, cfg.robot_description_kinematics, cfg.joint_limits,
                            cfg.robot_description_semantic, dsr_description],
                condition=IfCondition(gui))

    return [moveit_ctrl, RegisterEventHandler(OnProcessExit(target_action=moveit_ctrl, on_exit=[move_group, rviz]))]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('host', default_value='emulator', description='Virtual controller host'),
        DeclareLaunchArgument('port', default_value='12345'),
        DeclareLaunchArgument('gui', default_value='true', description='Start RViz'),
        DeclareLaunchArgument('headless', default_value='false', description='Run MuJoCo without its window'),
        DeclareLaunchArgument('moveit', default_value='false', description='Also start MoveIt (move_group + MoveIt RViz)'),
        OpaqueFunction(function=launch_setup),
    ])
