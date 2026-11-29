"""Offline tests for the pattern motion logic; Doosan services are mocked, no robot is commanded.
Run with ROS sourced:  python3 -m pytest tests"""
import math
from pathlib import Path
import sys
from types import ModuleType, SimpleNamespace
from unittest.mock import Mock, patch

import pytest
from moveit_msgs.msg import MoveItErrorCodes, OrientationConstraint, RobotTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint

services = ModuleType('dsr_msgs2.srv')
for name in ('CheckMotion', 'ConfigCreateTool', 'ConfigDeleteTool', 'GetCurrentPosx', 'GetCurrentTool',
             'GetLastAlarm', 'GetRobotMode', 'GetRobotState', 'GetToolForce', 'MoveLine', 'MoveStop', 'SetCurrentTool',
             'SetRobotMode',
             'GetCtrlBoxDigitalOutput', 'SetCtrlBoxDigitalOutput'):
    setattr(services, name, SimpleNamespace(Request=SimpleNamespace))
scripts = str(Path(__file__).resolve().parents[1] / 'scripts')
with patch.dict(sys.modules, {'dsr_msgs2.srv': services}), patch.object(sys, 'path', [scripts, *sys.path]):
    import robot_motion as motion
    import brick_pattern as pattern

REF = motion._qmul(motion.TOOL_DIRECTIONS['-x'], motion._qz(90.0))


def _rot_axis(axis, deg):
    h = math.radians(deg) / 2
    return tuple(a * math.sin(h) for a in axis) + (math.cos(h),)


@pytest.fixture
def robot():
    robot = motion.Robot('test')
    robot.log = Mock()
    robot.node = Mock()
    robot._target = None
    robot._level_ref = None
    robot._tools_created = False
    robot._payload_warned = False
    robot._payload_done = False
    robot._line = robot._stop = robot._fk = object()
    robot._tool_create, robot._tool_delete, robot._tool_set, robot._tool_get = (object() for _ in range(4))
    robot.wait_until_still = Mock(return_value=True)
    robot.robot_ok = Mock(return_value=True)
    robot.at_target = Mock(return_value=True)
    robot._call = Mock(return_value=SimpleNamespace(success=True))
    return robot


@pytest.mark.parametrize('turn_deg', [10.0, 90.0, 179.0])
def test_turn_about_global_z_is_not_tilt(turn_deg):
    turned = motion._qmul(motion._qz(turn_deg), REF)
    assert motion._tilt_deg(motion._rot_q(REF), motion._rot_q(turned)) < 1e-6
    assert motion.turns_only_about_z(REF, turned)


@pytest.mark.parametrize('axis', [(1, 0, 0), (0, 1, 0), (math.sqrt(0.5), math.sqrt(0.5), 0)])
def test_tilt_is_measured_whatever_the_turn_about_z(axis):
    tilted = motion._qmul(_rot_axis(axis, 2.5), motion._qmul(motion._qz(60.0), REF))
    assert motion._tilt_deg(motion._rot_q(REF), motion._rot_q(tilted)) == pytest.approx(2.5)
    assert not motion.turns_only_about_z(REF, tilted)


def test_pattern_orientations_only_turn_about_z():
    assert pattern.pattern_problems() == []
    extended = pattern.PATTERN + [([0.0, 0.0, 400.0], 'down', 0.0)]
    with patch.object(pattern, 'PATTERN', extended):
        assert pattern.pattern_problems() == [f'point {len(extended)} (down)']


def _fk_reply(q, z_m=0.4):
    o = SimpleNamespace(x=q[0], y=q[1], z=q[2], w=q[3])
    pose = SimpleNamespace(orientation=o, position=SimpleNamespace(x=0.0, y=0.0, z=z_m))
    return SimpleNamespace(error_code=SimpleNamespace(val=MoveItErrorCodes.SUCCESS),
                           pose_stamped=[SimpleNamespace(pose=pose)])


def _trajectory(n):
    t = RobotTrajectory()
    t.joint_trajectory.joint_names = [f'joint_{i}' for i in range(1, 7)]
    t.joint_trajectory.points = [JointTrajectoryPoint(positions=[0.0] * 6) for _ in range(n)]
    return t


def test_planned_path_with_a_tilted_waypoint_is_refused(robot):
    robot._fk = Mock()
    robot._fk.wait_for_service.return_value = True
    level = _fk_reply(motion._qmul(motion._qz(45.0), REF))
    tilted = _fk_reply(motion._qmul(_rot_axis((0, 1, 0), motion.PATH_TILT_TOL_DEG + 1.0), REF))
    robot._call = Mock(side_effect=[level, level])
    assert robot._path_stays_level(_trajectory(2), REF)
    robot._call = Mock(side_effect=[level, tilted, level])
    assert not robot._path_stays_level(_trajectory(3), REF)


def test_first_move_is_free_later_moves_keep_level_and_lift_back(robot):
    robot.move_to = Mock(return_value=True)
    robot.descend_until_contact = Mock(return_value=True)
    robot.pose = Mock(side_effect=[[0, 0, 400, 0, 0, 0], [0, 0, 280, 0, 0, 0]] * 2)
    for _ in range(2):
        assert robot.touch_down([0, 0, 400], '-x', 350, roll_deg=90.0, flange_target=True,
                                keep_level=True, lift_back=True) is True
    assert robot.move_to.call_args_list[0].kwargs['level_ref'] is None
    assert robot.move_to.call_args_list[1].kwargs['level_ref'] == REF
    lifts = [c.args[1] for c in robot._call.call_args_list if c.args[0] is robot._line]
    assert [l.pos for l in lifts] == [[0.0, 0.0, 120.0, 0.0, 0.0, 0.0]] * 2


def test_no_lift_after_a_descent_error(robot):
    robot.move_to = Mock(return_value=True)
    robot.descend_until_contact = Mock(return_value=None)
    robot.pose = Mock(return_value=[0, 0, 400, 0, 0, 0])
    assert robot.touch_down([0, 0, 400], '-x', 350, keep_level=True, lift_back=True) is None
    assert not any(c.args[0] is robot._line for c in robot._call.call_args_list)


def test_pattern_continues_after_no_contact(robot):
    robot.touch_down = Mock(return_value=False)
    robot.pose = Mock(return_value=[0] * 6)
    robot.sync_payload = Mock(return_value=True)
    context = Mock(__enter__=Mock(return_value=robot), __exit__=Mock(return_value=False))
    with patch.object(pattern, 'Robot', return_value=context), patch.object(pattern, 'REPEAT', 2):
        assert pattern.main() == 0
    assert robot.touch_down.call_count == len(pattern.PATTERN) * 2
    assert all(c.kwargs['keep_level'] == pattern.KEEP_TOOL_LEVEL and c.kwargs['lift_back']
               for c in robot.touch_down.call_args_list)
    assert all(c.kwargs['check_posture'] == pattern.CHECK_ARM_ABOVE_FLANGE
               for c in robot.touch_down.call_args_list)


def test_payload_untouched_when_gripper_values_missing(robot):
    with patch.object(motion, 'GRIPPER_WEIGHT_KG', None):
        assert robot.set_payload(True)
    robot._call.assert_not_called()


def test_payload_with_brick_adds_brick_weight(robot):
    robot._call = Mock(return_value=SimpleNamespace(success=True, info='brick_gripper_brick'))
    robot._in_manual_mode = lambda action: action()
    with patch.multiple(motion, GRIPPER_WEIGHT_KG=2.0, GRIPPER_COG_MM=[0.0, 0.0, 50.0],
                        BRICK_WEIGHT_KG=5.0, BRICK_COG_MM=[0.0, 0.0, 190.0]):
        assert robot.set_payload(True)
    created = [c.args[1] for c in robot._call.call_args_list if c.args[0] is robot._tool_create]
    assert [(t.name, t.weight) for t in created] == [('brick_gripper', 2.0), ('brick_gripper_brick', 7.0)]
    assert created[1].cog == pytest.approx([0.0, 0.0, 150.0])
    assert robot._call.call_args_list[-2].args[1].name == 'brick_gripper_brick'


def _mode_robot(robot, set_ok=True, action_ok=True):
    mode = {'now': 1}
    robot._mode_get, robot._mode_set = object(), object()

    def call(cli, req, timeout=2.0):
        if cli is robot._mode_get:
            return SimpleNamespace(success=True, robot_mode=mode['now'])
        if cli is robot._mode_set:
            if set_ok:
                mode['now'] = req.robot_mode
            return SimpleNamespace(success=set_ok)
        return SimpleNamespace(success=True)
    robot._call = Mock(side_effect=call)
    seen = []
    return mode, seen, lambda: seen.append(mode['now']) or action_ok


@pytest.mark.parametrize('action_ok', [True, False])
def test_tool_change_runs_in_manual_and_restores_autonomous(robot, action_ok):
    mode, seen, action = _mode_robot(robot, action_ok=action_ok)
    assert robot._in_manual_mode(action) is action_ok
    assert seen == [motion.ROBOT_MODE_MANUAL]
    assert mode['now'] == 1


def test_tool_change_skipped_when_manual_mode_refused(robot):
    mode, seen, action = _mode_robot(robot, set_ok=False)
    assert robot._in_manual_mode(action) is False
    assert seen == []


def test_tool_change_refused_when_robot_not_in_standby(robot):
    mode, seen, action = _mode_robot(robot)
    robot.robot_ok = Mock(return_value=False)
    assert robot._in_manual_mode(action) is False
    assert seen == [] and mode['now'] == 1


@pytest.mark.parametrize('readback, ok', [(True, True), (False, False), (None, False)])
def test_tool_weight_only_switched_when_vacuum_really_changed(robot, readback, ok):
    robot._sim = False
    with patch.object(motion, 'get_vacuum', return_value=readback), patch.object(motion.time, 'sleep'):
        assert robot._vacuum_confirmed(True) is ok


def test_tool_weight_is_set_once_and_never_switched_again(robot):
    robot._in_manual_mode = Mock(return_value=True)
    assert robot.set_payload(False)
    assert not robot.set_payload(True)
    robot._in_manual_mode.assert_called_once()


def test_planned_path_that_lifts_the_brick_is_refused(robot):
    robot._fk = Mock()
    robot._fk.wait_for_service.return_value = True
    limits = (400.0 - motion.PATH_HEIGHT_TOL_MM, 400.0 + motion.PATH_HEIGHT_TOL_MM)
    level, high = _fk_reply(REF), _fk_reply(REF, z_m=0.6)
    robot._call = Mock(side_effect=[level, level])
    assert robot._path_stays_level(_trajectory(2), REF, limits)
    robot._call = Mock(side_effect=[level, high, level])
    assert not robot._path_stays_level(_trajectory(3), REF, limits)


def test_carrying_move_uses_straight_line_planner(robot):
    robot._move = Mock()
    robot._move.wait_for_server.return_value = True
    robot._tool_attached = True
    robot.pose = Mock(return_value=[0.0, 0.0, 400.0, 0.0, -90.0, 90.0])
    robot._joints_outside_moveit_limits = Mock(return_value=[])
    robot._wait = Mock(return_value=None)   # stop right after sending the goal
    assert not robot.move_to([0, 0, 400], '-x', 90.0, flange_target=True,
                             level_ref=motion._qmul(motion.TOOL_DIRECTIONS['-x'], motion._qz(90.0)))
    req = robot._move.send_goal_async.call_args.args[0].request
    assert (req.pipeline_id, req.planner_id) == ('pilz_industrial_motion_planner', 'LIN')
    assert not req.path_constraints.orientation_constraints


def _heights_reply(*z_mm):
    poses = [SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(z=z / 1000.0))) for z in z_mm]
    return SimpleNamespace(error_code=SimpleNamespace(val=MoveItErrorCodes.SUCCESS), pose_stamped=poses)


def _ik_reply(names, positions):
    return SimpleNamespace(error_code=SimpleNamespace(val=MoveItErrorCodes.SUCCESS),
                           solution=SimpleNamespace(joint_state=SimpleNamespace(name=names, position=positions)))


@pytest.mark.parametrize('joint_z_mm, ok', [
    ((760.0, 400.0, 400.0), True),       # elbow up, wrist level with the flange (tool horizontal)
    ((760.0, 399.0, 401.0), True),       # rounding within the tolerance
    ((380.0, 400.0, 400.0), False),      # elbow below the flange
    ((760.0, 400.0, 330.0), False),      # joint 5 hanging below the flange
])
def test_arm_posture_requires_joints_3_to_5_not_below_flange(robot, joint_z_mm, ok):
    robot._fk = Mock()
    robot._fk.wait_for_service.return_value = True
    robot._call = Mock(return_value=_heights_reply(*joint_z_mm, 400.0))
    assert robot._arm_above_flange(['joint_1'], [0.0], 'at the point') is ok
    assert robot._call.call_args.args[1].fk_link_names == ['link_3', 'link_4', 'link_5', 'link_6']


def _descent_robot(robot, ik_positions, heights):
    robot._fk, robot._ik = Mock(), Mock()
    robot._fk.wait_for_service.return_value = robot._ik.wait_for_service.return_value = True
    names = _trajectory(1).joint_trajectory.joint_names
    ik = iter(ik_positions)
    hs = iter(heights)

    def call(cli, req, timeout=2.0):
        return _ik_reply(names, next(ik)) if cli is robot._ik else _heights_reply(*next(hs))
    robot._call = Mock(side_effect=call)
    return names


def test_posture_is_checked_along_the_whole_descent(robot):
    good, low = (760, 400, 400, 400), (30, 50, 50, 50)
    steps = int(350 / motion.DESCENT_CHECK_STEP_MM)
    ik = [[0.001 * k] * 6 for k in range(1, steps + 1)]
    _descent_robot(robot, ik, [good] * 5 + [low] + [good] * steps)   # goal ok, fails at 40 mm down
    assert not robot._posture_ok(_trajectory(2), [0.0, 0.0, 0.4], REF, 350.0)
    ik_reqs = [c.args[1] for c in robot._call.call_args_list if c.args[0] is robot._ik]
    assert len(ik_reqs) == 5
    assert [r.ik_request.pose_stamped.pose.position.z for r in ik_reqs] == pytest.approx(
        [0.4 - 0.01 * k for k in range(1, 6)])
    assert list(ik_reqs[0].ik_request.robot_state.joint_state.position) == [0.0] * 6   # seeded with the goal
    assert list(ik_reqs[1].ik_request.robot_state.joint_state.position) == ik[0]       # then previous step


def test_descent_refused_when_arm_would_change_configuration(robot):
    good = (760, 400, 400, 400)
    _descent_robot(robot, [[0.0] * 6, [math.radians(30.0)] + [0.0] * 5], [good] * 3)
    assert not robot._posture_ok(_trajectory(2), [0.0, 0.0, 0.4], REF, 20.0)


def test_good_descent_passes(robot):
    good = (760, 400, 400, 400)
    _descent_robot(robot, [[0.0] * 6] * 2, [good] * 3)
    assert robot._posture_ok(_trajectory(2), [0.0, 0.0, 0.4], REF, 20.0)


def test_bad_posture_means_the_planned_move_is_never_executed(robot):
    robot._move = Mock()
    robot._move.wait_for_server.return_value = True
    robot._tool_attached = True
    robot._joints_outside_moveit_limits = Mock(return_value=[])
    planned = SimpleNamespace(result=SimpleNamespace(error_code=SimpleNamespace(val=MoveItErrorCodes.SUCCESS),
                                                     planned_trajectory=_trajectory(2)))
    robot._wait = Mock(side_effect=[SimpleNamespace(accepted=True, get_result_async=Mock()), planned])
    robot._posture_ok = Mock(return_value=False)
    robot._execute_trajectory = Mock(return_value=True)
    assert not robot.move_to([0, 0, 400], flange_target=True, check_posture=True, descent_mm=350.0)
    assert robot._move.send_goal_async.call_args.args[0].planning_options.plan_only
    robot._posture_ok.assert_called_once()
    assert robot._posture_ok.call_args.args[3] == 350.0
    robot._execute_trajectory.assert_not_called()
