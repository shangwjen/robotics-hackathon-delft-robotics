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
             'GetLastAlarm', 'GetRobotState', 'GetToolForce', 'MoveLine', 'MoveStop', 'SetCurrentTool',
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


def test_level_constraint_frees_only_global_z():
    c = motion._level_constraint(REF)
    assert c.header.frame_id == motion.BASE_FRAME
    assert c.parameterization == OrientationConstraint.ROTATION_VECTOR
    assert c.absolute_x_axis_tolerance == c.absolute_y_axis_tolerance == pytest.approx(math.radians(3.0) / math.sqrt(2))
    assert c.absolute_z_axis_tolerance == pytest.approx(math.pi)


def test_pattern_orientations_only_turn_about_z():
    assert pattern.pattern_problems() == []
    extended = pattern.PATTERN + [([0.0, 0.0, 400.0], 'down', 0.0)]
    with patch.object(pattern, 'PATTERN', extended):
        assert pattern.pattern_problems() == [f'point {len(extended)} (down)']


def _fk_reply(q):
    o = SimpleNamespace(x=q[0], y=q[1], z=q[2], w=q[3])
    return SimpleNamespace(error_code=SimpleNamespace(val=MoveItErrorCodes.SUCCESS),
                           pose_stamped=[SimpleNamespace(pose=SimpleNamespace(orientation=o))])


def _trajectory(n):
    t = RobotTrajectory()
    t.joint_trajectory.joint_names = [f'joint_{i}' for i in range(1, 7)]
    t.joint_trajectory.points = [JointTrajectoryPoint(positions=[0.0] * 6) for _ in range(n)]
    return t


def test_planned_path_with_a_tilted_waypoint_is_refused(robot):
    robot._fk = Mock()
    robot._fk.wait_for_service.return_value = True
    level = _fk_reply(motion._qmul(motion._qz(45.0), REF))
    tilted = _fk_reply(motion._qmul(_rot_axis((0, 1, 0), 4.0), REF))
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
    with patch.object(pattern, 'Robot', return_value=context):
        assert pattern.main() == 0
    assert robot.touch_down.call_count == len(pattern.PATTERN) * pattern.REPEAT
    assert all(c.kwargs['keep_level'] and c.kwargs['lift_back'] for c in robot.touch_down.call_args_list)


def test_payload_untouched_when_gripper_values_missing(robot):
    with patch.object(motion, 'GRIPPER_WEIGHT_KG', None):
        assert robot.set_payload(True)
    robot._call.assert_not_called()


def test_payload_with_brick_adds_brick_weight(robot):
    robot._call = Mock(return_value=SimpleNamespace(success=True, info='brick_gripper_brick'))
    with patch.multiple(motion, GRIPPER_WEIGHT_KG=2.0, GRIPPER_COG_MM=[0.0, 0.0, 50.0],
                        BRICK_WEIGHT_KG=5.0, BRICK_COG_MM=[0.0, 0.0, 190.0]):
        assert robot.set_payload(True)
    created = [c.args[1] for c in robot._call.call_args_list if c.args[0] is robot._tool_create]
    assert [(t.name, t.weight) for t in created] == [('brick_gripper', 2.0), ('brick_gripper_brick', 7.0)]
    assert created[1].cog == pytest.approx([0.0, 0.0, 150.0])
    assert robot._call.call_args_list[-2].args[1].name == 'brick_gripper_brick'


# ---------- best of several plans ----------  # [Added by Claude, 2026-11-29]

def _fk_pose(z_m, q):
    o = SimpleNamespace(x=q[0], y=q[1], z=q[2], w=q[3])
    pose = SimpleNamespace(position=SimpleNamespace(z=z_m), orientation=o)
    return SimpleNamespace(error_code=SimpleNamespace(val=MoveItErrorCodes.SUCCESS),
                           pose_stamped=[SimpleNamespace(pose=pose)])


def test_plan_score_uses_peak_height_and_worst_tilt(robot):
    robot._call = Mock(side_effect=[_fk_pose(0.4, REF), _fk_pose(0.7, motion._qmul(_rot_axis((1, 0, 0), 5.0), REF)),
                                    _fk_pose(0.5, REF)])
    score, peak, tilt = robot._score_plan(_trajectory(3), REF)
    assert peak == pytest.approx(700.0)
    assert tilt == pytest.approx(5.0)
    assert score == pytest.approx(700.0 * motion.PLAN_HEIGHT_WEIGHT + 5.0 * motion.PLAN_TILT_WEIGHT)


def _plan_robot(robot, results, scores):
    robot._fk = Mock()
    robot._fk.wait_for_service.return_value = True
    robot._plan_once = Mock(side_effect=results)
    robot._score_plan = Mock(side_effect=scores)
    robot._path_stays_level = Mock(return_value=True)


def test_best_plan_picks_lowest_score_and_skips_failures(robot):
    a, b, c = _trajectory(2), _trajectory(3), _trajectory(4)
    results = [(None, 'PLANNING_FAILED'), (a, None), (b, None), (c, None)]
    with patch.multiple(motion, CANDIDATE_PLANS=4, PLAN_ROUNDS=1):
        _plan_robot(robot, results, [(900.0, 800.0, 10.0), (500.0, 450.0, 5.0), (700.0, 600.0, 10.0)])
        assert robot._best_plan([0.5, 0, 0.4], REF, None, 0.05) is b
    assert robot._plan_once.call_args_list[0].kwargs['pilz_lin'] is True     # the straight LIN line goes first
    assert all(not c.kwargs['pilz_lin'] for c in robot._plan_once.call_args_list[1:])


def test_level_move_drops_plans_that_tilt_too_much(robot):
    a, b = _trajectory(2), _trajectory(3)
    too_tilted = motion.PATH_TILT_TOL_DEG + 1.0
    with patch.multiple(motion, CANDIDATE_PLANS=2, PLAN_ROUNDS=1):
        _plan_robot(robot, [(a, None), (b, None)], [(100.0, 100.0, too_tilted), (900.0, 800.0, 1.0)])
        assert robot._best_plan([0.5, 0, 0.4], REF, REF, 0.05) is b


def test_no_plan_waits_and_replans(robot):
    a = _trajectory(2)
    with patch.multiple(motion, CANDIDATE_PLANS=2, PLAN_ROUNDS=3, PLAN_RETRY_WAIT_S=0.0):
        _plan_robot(robot, [(None, 'TIMED_OUT')] * 4 + [(a, None), (None, 'TIMED_OUT')], [(1.0, 1.0, 0.0)])
        assert robot._best_plan([0.5, 0, 0.4], REF, None, 0.05) is a
        assert robot.robot_ok.call_count == 2                                  # checked before each replan

    with patch.multiple(motion, CANDIDATE_PLANS=2, PLAN_ROUNDS=2, PLAN_RETRY_WAIT_S=0.0):
        _plan_robot(robot, [(None, 'TIMED_OUT')] * 4, [])
        assert robot._best_plan([0.5, 0, 0.4], REF, None, 0.05) is None
