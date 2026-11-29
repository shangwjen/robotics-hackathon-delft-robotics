"""Motion building blocks for the M1013, shared by brick_pattern.py and the move_to_*_moveit.py scripts.

    from robot_motion import Robot

    with Robot('my_node') as robot:
        robot.move_to([550, -350, 580], direction='+x')                     # MoveIt, self-collision free
        robot.touch_down([-685, 0, 400], direction='-x', max_descent_mm=50) # above + slow down until contact

Needs the robot driver (sim or real) and MoveIt running:
    sim:  ./run.sh brick moveit:=true
    real: GUI connect, then  ros2 launch m1013_brick moveit.launch.py
Settings live in robot_config.py.
"""
import math
import random
import time

import rclpy
from rclpy.action import ActionClient
from geometry_msgs.msg import Pose
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (AttachedCollisionObject, CollisionObject, Constraints, JointConstraint, MoveItErrorCodes,
                             OrientationConstraint, PlanningScene, PositionConstraint)
from moveit_msgs.srv import ApplyPlanningScene, GetPositionFK, GetPositionIK
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from dsr_msgs2.srv import (CheckMotion, ConfigCreateTool, ConfigDeleteTool, GetCurrentPosx, GetCurrentTool,
                           GetLastAlarm, GetRobotMode, GetRobotState, GetToolForce, MoveLine, MoveStop, SetCurrentTool,
                           SetRobotMode)

from robot_config import (ACCELERATION_SCALING, ARM_ABOVE_FLANGE_TOL_MM, ARRIVAL_TOL_DEG, CHECK_END_POSTURE,
                          DESCENT_CHECK_STEP_MM,
                          DESCENT_MAX_JOINT_STEP_DEG, ARRIVAL_TOL_MM, BRICK_COG_MM, BRICK_WEIGHT_KG,
                          DESCENT_ACC_MM_S2, DESCENT_SPEED_MM_S, FORCE_LIMIT_N,
                          GRIPPER_COG_MM, GRIPPER_WEIGHT_KG, IK_GOAL_SEARCH_ATTEMPTS, NS, PATH_HEIGHT_TOL_MM, PATH_MAX_Z_MM,
                          PATH_PLANNING_ATTEMPTS, PATH_TILT_PREFERRED_DEG, PATH_TILT_TOL_DEG,
                          PLANNING_TIME_S, SIM_BRICK_TOP_MM, SIM_BRICK_X_MM, SIM_BRICK_Y_MM, TOOL_BOX_MM,
                          TOOL_LENGTH_MM, TOOL_NAME_EMPTY, TOOL_NAME_WITH_BRICK, TOOL_ROLL_DEG, VACUUM_DELAY_S,
                          VELOCITY_SCALING)
from vacuum import get_vacuum, toggle_vacuum

GROUP = 'manipulator'
BASE_FRAME = 'base_link'
FLANGE_LINK = 'link_6'
POSTURE_LINKS = ('link_3', 'link_4', 'link_5')    # joints 3, 4, 5 (joint N moves link_N)
ACCEPT_TIMEOUT_S = 15.0               # MoveIt must accept a goal within this time
MOTION_TIMEOUT_S = 120.0              # planning + execution must finish within this time
DR_BASE, DR_MV_MOD_REL, ASYNC, DR_QSTOP, DR_STATE_IDLE = 0, 1, 1, 1, 0
ROBOT_STANDBY = 1
ROBOT_MODE_MANUAL = 0
ROBOT_MODES = {0: 'MANUAL', 1: 'AUTONOMOUS', 2: 'RECOVERY', 4: 'MEASURE'}
ROBOT_STATES = {0: 'INITIALIZING', 1: 'STANDBY', 2: 'MOVING', 3: 'SAFE_OFF', 4: 'TEACHING', 5: 'SAFE_STOP',
                6: 'EMERGENCY_STOP', 7: 'HOMING', 8: 'RECOVERY', 9: 'SAFE_STOP2', 10: 'SAFE_OFF2', 15: 'NOT_READY'}


def _alarm_name(index):
    """Doosan's name for an alarm number (from DRFC), e.g. 7060 -> OPERATION_SAFETY_FUNCTION_COLLISION_VIOLATION."""
    try:
        import DRFC
        names = [k for k, v in vars(DRFC).items() if v == index and k.isupper()]
        return ' / '.join(names) or 'unknown'
    except ImportError:
        return 'unknown'


def _qmul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


def _qz(deg):
    """Quaternion (x, y, z, w) of a rotation of deg about Z."""
    h = math.radians(deg) / 2.0
    return (0.0, 0.0, math.sin(h), math.cos(h))


def _tool_axis(q):
    """Base direction of the flange's Z axis (= the tool axis) for quaternion q."""
    x, y, z, w = q
    return (2 * (x * z + y * w), 2 * (y * z - x * w), 1 - 2 * (x * x + y * y))


# Flange orientation (quaternion x, y, z, w) for each direction the tool can look in.
# Sideways directions are the same pose turned about the vertical, so with roll 0 the flange's
# X axis points up in all of them; the roll (TOOL_ROLL_DEG) then means the same thing everywhere.
_LOOK_MINUS_X = (0.0, -math.sqrt(0.5), 0.0, math.sqrt(0.5))     # -90 deg about base Y
TOOL_DIRECTIONS = {
    '-x': _LOOK_MINUS_X,
    '+x': _qmul(_qz(180.0), _LOOK_MINUS_X),
    '+y': _qmul(_qz(-90.0), _LOOK_MINUS_X),
    '-y': _qmul(_qz(90.0), _LOOK_MINUS_X),
    'down': (1.0, 0.0, 0.0, 0.0),                               # 180 deg about base X
}


def _rot_q(q):
    """Rotation matrix of quaternion (x, y, z, w)."""
    x, y, z, w = q
    return [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]


def _angle_between_deg(r1, r2):
    """Angle (deg) of the rotation that takes orientation r1 to r2."""
    tr = sum(r1[i][j] * r2[i][j] for i in range(3) for j in range(3))
    return math.degrees(math.acos(max(-1.0, min(1.0, (tr - 1.0) / 2.0))))


def _rot_zyz(a, b, c):
    """Rotation matrix of Doosan's (rx, ry, rz) = ZYZ Euler angles in degrees."""
    a, b, c = (math.radians(v) for v in (a, b, c))
    ca, sa, cb, sb, cc, sc = math.cos(a), math.sin(a), math.cos(b), math.sin(b), math.cos(c), math.sin(c)
    return [[ca * cb * cc - sa * sc, -ca * cb * sc - sa * cc, ca * sb],
            [sa * cb * cc + ca * sc, -sa * cb * sc + ca * cc, sa * sb],
            [-sb * cc, sb * sc, cb]]


def _tilt_deg(r_ref, r):
    """How far (deg) orientation r is tilted from r_ref, ignoring any turn about the global Z axis:
    the angle by which the global vertical moved, seen from the tool (0 = only turned about Z)."""
    c = sum(r[2][k] * r_ref[2][k] for k in range(3))
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


def turns_only_about_z(q_ref, q, tol_deg=0.05):
    """True if orientation q is orientation q_ref turned only about the global Z axis."""
    return _tilt_deg(_rot_q(q_ref), _rot_q(q)) <= tol_deg


def _sim_box_touches_brick(posx):
    """(touching, lowest z) of the tool box against the sim brick, from the flange pose (mm, ZYZ deg)."""
    x, y, z, a, b, c = posx[:6]
    r = _rot_zyz(a, b, c)
    wa, wb, d = TOOL_BOX_MM
    cs = [[p0 + r[i][0] * px + r[i][1] * py + r[i][2] * pz for i, p0 in enumerate((x, y, z))]
          for px in (-wa / 2, wa / 2) for py in (-wb / 2, wb / 2) for pz in (0.0, d)]
    xs, ys, zs = zip(*cs)
    above_brick = (min(xs) < SIM_BRICK_X_MM[1] and max(xs) > SIM_BRICK_X_MM[0]
                   and min(ys) < SIM_BRICK_Y_MM[1] and max(ys) > SIM_BRICK_Y_MM[0])
    return above_brick and min(zs) <= SIM_BRICK_TOP_MM, min(zs)


class Robot:
    """One ROS node with everything needed to move the robot. Use it with `with Robot(...) as robot:`
    so ROS is started and shut down cleanly (also on Ctrl+C or errors)."""

    def __init__(self, node_name):
        self.node_name = node_name

    def __enter__(self):
        rclpy.init()
        self.node = rclpy.create_node(self.node_name)
        self.log = self.node.get_logger()
        n = self.node
        self._posx = n.create_client(GetCurrentPosx, f'{NS}/aux_control/get_current_posx')
        self._force = n.create_client(GetToolForce, f'{NS}/aux_control/get_tool_force')
        self._line = n.create_client(MoveLine, f'{NS}/motion/move_line')
        self._stop = n.create_client(MoveStop, f'{NS}/motion/move_stop')
        self._check = n.create_client(CheckMotion, f'{NS}/motion/check_motion')
        self._state = n.create_client(GetRobotState, f'{NS}/system/get_robot_state')
        self._alarm = n.create_client(GetLastAlarm, f'{NS}/system/get_last_alarm')
        self._scene = n.create_client(ApplyPlanningScene, f'{NS}/apply_planning_scene')
        self._params = n.create_client(GetParameters, f'{NS}/move_group/get_parameters')
        self._move = ActionClient(n, MoveGroup, f'{NS}/move_action')
        self._execute = ActionClient(n, ExecuteTrajectory, f'{NS}/execute_trajectory')
        self._fk = n.create_client(GetPositionFK, f'{NS}/compute_fk')
        self._ik = n.create_client(GetPositionIK, f'{NS}/compute_ik')
        self._tool_create = n.create_client(ConfigCreateTool, f'{NS}/tool/config_create_tool')
        self._tool_delete = n.create_client(ConfigDeleteTool, f'{NS}/tool/config_delete_tool')
        self._tool_set = n.create_client(SetCurrentTool, f'{NS}/tool/set_current_tool')
        self._tool_get = n.create_client(GetCurrentTool, f'{NS}/tool/get_current_tool')
        self._mode_get = n.create_client(GetRobotMode, f'{NS}/system/get_robot_mode')
        self._mode_set = n.create_client(SetRobotMode, f'{NS}/system/set_robot_mode')
        self._tool_attached = False
        self._sim = None
        self._target = None   # (flange xyz mm, orientation quaternion) of the last MoveIt move that arrived
        self._level_ref = None   # orientation set by the first keep_level move; later ones only turn about Z
        self._tools_created = False
        self._payload_warned = False
        self._payload_done = False   # the tool weight is set once per run, never switched afterwards
        return self

    def __exit__(self, *exc):
        self.node.destroy_node()
        rclpy.try_shutdown()
        return False

    # ---------- small helpers ----------

    def _call(self, cli, req, timeout=2.0):
        if not cli.wait_for_service(timeout_sec=5.0):
            raise RuntimeError(f'{cli.srv_name} not available. Is the robot driver running?')
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(self.node, fut, timeout_sec=timeout)
        return fut.result()

    def _wait(self, fut, timeout):
        rclpy.spin_until_future_complete(self.node, fut, timeout_sec=timeout)
        return fut.result() if fut.done() else None

    @property
    def sim(self):
        """True in the simulator (MuJoCo topics under /dsr01/mj), False on the real robot."""
        if self._sim is None:
            self._sim = False
            for _ in range(30):   # give ROS discovery a moment
                if any(t.startswith(f'{NS}/mj/') for t, _ in self.node.get_topic_names_and_types()):
                    self._sim = True
                    break
                time.sleep(0.1)
            self.log.info('Mode: ' + ('SIMULATION (contact computed from the sim brick)' if self._sim
                                      else 'REAL ROBOT (contact = measured tool force)'))
        return self._sim

    def pose(self):
        """Controller TCP pose [x, y, z, rx, ry, rz] (mm, deg) in the base frame, or None."""
        res = self._call(self._posx, GetCurrentPosx.Request(ref=DR_BASE))
        return [round(v, 1) for v in res.task_pos_info[0].data[:6]] if res and res.success else None

    def _tool_force(self):
        res = self._call(self._force, GetToolForce.Request(ref=DR_BASE))
        return list(res.tool_force[:3]) if res and res.success else None

    def robot_ok(self, when):
        """True if the controller is in STANDBY (ready, no safety stop). Otherwise logs the state and
        the last alarm and returns False. `when` is used in the message (e.g. 'before the descent')."""
        try:
            res = self._call(self._state, GetRobotState.Request())
        except RuntimeError as e:
            self.log.warning(f'Cannot read the robot state {when} ({e}); continuing.')
            return True
        if res is None or not res.success:
            self.log.warning(f'Cannot read the robot state {when}; continuing.')
            return True
        if res.robot_state == ROBOT_STANDBY:
            return True
        self.log.error(f'Robot is in {ROBOT_STATES.get(res.robot_state, res.robot_state)} {when}, '
                       'not STANDBY. Stopping.')
        try:
            a = self._call(self._alarm, GetLastAlarm.Request())
            if a and a.success:
                la = a.log_alarm
                self.log.error(f'Last controller alarm: level {la.level}, group {la.group}, index {la.index} '
                               f'({_alarm_name(la.index)}) {[p for p in la.param if p]}')
        except RuntimeError:
            pass
        self.log.error('Read the full alarm on the teach pendant and find the cause before resetting the stop '
                       'or moving the robot again.')
        return False

    def at_target(self, flange_mm, orientation, when):
        """True if the real flange pose is within ARRIVAL_TOL_MM / ARRIVAL_TOL_DEG of the target.
        (Assumes the controller TCP is the flange, i.e. no TCP is set on the pendant.)"""
        p = self.pose()
        if p is None:
            self.log.error(f'Cannot read the robot pose {when}')
            return False
        dist = math.dist(p[:3], flange_mm)
        angle = _angle_between_deg(_rot_zyz(*p[3:6]), _rot_q(orientation))
        if dist <= ARRIVAL_TOL_MM and angle <= ARRIVAL_TOL_DEG:
            return True
        self.log.error(f'Robot is NOT at the target {when}: {dist:.1f} mm and {angle:.1f} deg away '
                       f'(allowed {ARRIVAL_TOL_MM:g} mm, {ARRIVAL_TOL_DEG:g} deg). '
                       f'Target flange xyz {[round(v, 1) for v in flange_mm]}, actual pose {p}')
        return False

    def wait_until_still(self, timeout_s=15.0):
        """MoveIt reports "arrived" while the controller may still be finishing the move.
        Starting the next move before the robot is really still mixes the two moves.
        Note: 'still' is also true after a safety stop, so check robot_ok() and at_target() as well."""
        still, deadline = 0, time.time() + timeout_s
        while still < 3 and time.time() < deadline:
            state = self._call(self._check, CheckMotion.Request())
            still = still + 1 if state and state.status == DR_STATE_IDLE else 0
            time.sleep(0.1)
        return still >= 3

    def _joints_outside_moveit_limits(self):
        """Readable list of joints outside the running MoveIt's limits ([] = fine, None = could not check)."""
        msgs = []
        sub = self.node.create_subscription(JointState, f'{NS}/joint_states', msgs.append, 10)
        for _ in range(50):
            if msgs:
                break
            rclpy.spin_once(self.node, timeout_sec=0.1)
        self.node.destroy_subscription(sub)
        if not msgs or not self._params.wait_for_service(timeout_sec=5.0):
            return None
        js = msgs[-1]
        names = [n for n in js.name if n.startswith('joint_')]
        keys = [f'robot_description_planning.joint_limits.{n}.{b}_position' for n in names for b in ('min', 'max')]
        res = self._wait(self._params.call_async(GetParameters.Request(names=keys)), 5.0)
        if res is None:
            return None
        vals = [v.double_value for v in res.values]
        problems = []
        for i, n in enumerate(names):
            lo, hi = vals[2 * i], vals[2 * i + 1]
            q = js.position[js.name.index(n)]
            if not lo <= q <= hi:
                problems.append(f'{n} is at {math.degrees(q):.1f} deg, MoveIt allows '
                                f'{math.degrees(lo):.1f} .. {math.degrees(hi):.1f} deg')
        return problems

    def _attach_tool_box(self):
        """Tell MoveIt about the tool: a box on the flange, so the arm never hits it."""
        box = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[v / 1000.0 for v in TOOL_BOX_MM])
        pose = Pose()
        pose.position.z = TOOL_BOX_MM[2] / 2000.0   # box goes from the flange face to its depth in front of it
        pose.orientation.w = 1.0
        obj = CollisionObject(id='tool_box', operation=CollisionObject.ADD, primitives=[box], primitive_poses=[pose])
        obj.header.frame_id = FLANGE_LINK
        # The box may touch the flange it is mounted on; every other robot link is checked.
        attached = AttachedCollisionObject(link_name=FLANGE_LINK, object=obj, touch_links=[FLANGE_LINK])
        scene = PlanningScene(is_diff=True)
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects = [attached]
        res = self._call(self._scene, ApplyPlanningScene.Request(scene=scene), timeout=10.0)
        if res is None or not res.success:
            raise RuntimeError('Could not attach the tool box in MoveIt')
        self.log.info(f'Tool box {TOOL_BOX_MM} mm attached to {FLANGE_LINK}')

    # ---------- tool weight (payload) on the controller ----------

    def _payload_configured(self):
        return None not in (GRIPPER_WEIGHT_KG, GRIPPER_COG_MM, BRICK_WEIGHT_KG, BRICK_COG_MM)

    def _create_tool(self, name, weight, cog):
        req = ConfigCreateTool.Request(name=name, weight=float(weight), cog=[float(c) for c in cog],
                                       inertia=[0.0] * 6)
        res = self._call(self._tool_create, req)
        if not res or not res.success:
            # It may exist from an earlier run: replace it.
            self._call(self._tool_delete, ConfigDeleteTool.Request(name=name))
            res = self._call(self._tool_create, req)
        if not res or not res.success:
            self.log.error(f'Could not register tool profile {name!r} ({weight:.2f} kg) on the controller.')
            return False
        self.log.info(f'Tool profile {name!r}: {weight:.2f} kg, centre of gravity {[round(c, 1) for c in cog]} mm')
        return True

    def _vacuum_confirmed(self, expected):
        """Read the vacuum output back and check it really changed.
        (The emulator always reports the output as off, so this is skipped in the sim.)"""
        if self.sim:
            return True
        time.sleep(0.2)
        actual = get_vacuum(self.node)
        if actual is None:
            self.log.error('Cannot read the vacuum output back.')
            return False
        if actual != expected:
            self.log.error(f'Vacuum output reads {"ON" if actual else "OFF"}, expected {"ON" if expected else "OFF"}.')
            return False
        return True

    def set_payload(self, with_brick):
        """Set the controller's tool weight profile ONCE per run (the calibration at the start).
        Any later call is refused: switching the tool mid-pattern made the controller stop.
        Returns False if setting failed. Does nothing (True) when the payload settings are not filled in."""
        if self._payload_done:
            self.log.error('Tool weight is already set for this run; refusing to switch it again.')
            return False
        if not self._payload_configured():
            if not self._payload_warned:
                self.log.warning('Tool weight NOT switched: fill in GRIPPER_WEIGHT_KG, GRIPPER_COG_MM and '
                                 'BRICK_COG_MM in robot_config.py. Without the brick in the tool weight, the '
                                 'controller may see the held brick as a collision.')
                self._payload_warned = True
            return True
        self._payload_done = True   # even a failed attempt counts: no retries mid-run
        try:
            return self._in_manual_mode(lambda: self._activate_tool(with_brick))
        except RuntimeError as e:
            self.log.error(f'Cannot switch the tool weight: {e}')
            return False

    def _in_manual_mode(self, action):
        """The controller only accepts tool weight changes in manual mode: wait until the robot is still,
        switch to manual, run action(), then always switch back to the previous mode."""
        if not self.wait_until_still():
            self.log.error('The robot is not still; not changing the robot mode.')
            return False
        # A safety stop (e.g. a collision alarm on release) makes the controller refuse tool changes
        # (alarm 7170 INVALID_SYSTEM_STATE); robot_ok logs the real state and alarm instead.
        if not self.robot_ok('before setting the tool weight'):
            return False
        res = self._call(self._mode_get, GetRobotMode.Request())
        if not res or not res.success:
            self.log.error('Cannot read the robot mode.')
            return False
        previous = res.robot_mode
        if previous != ROBOT_MODE_MANUAL and not self._set_mode(ROBOT_MODE_MANUAL):
            return False
        ok = False
        try:
            ok = action()
            if not ok:
                self.robot_ok('when setting the tool weight')
        finally:
            if previous != ROBOT_MODE_MANUAL and not self._set_mode(previous):
                self.log.error(f'Could not switch the robot back to {ROBOT_MODES.get(previous, previous)} mode; '
                               'set it on the pendant.')
                ok = False
        return ok and self.robot_ok('after setting the tool weight')

    def _set_mode(self, mode):
        res = self._call(self._mode_set, SetRobotMode.Request(robot_mode=mode))
        check = self._call(self._mode_get, GetRobotMode.Request())
        if not res or not res.success or not check or not check.success or check.robot_mode != mode:
            self.log.error(f'Could not switch the robot to {ROBOT_MODES.get(mode, mode)} mode.')
            return False
        self.log.info(f'Robot mode: {ROBOT_MODES.get(mode, mode)}')
        return True

    def _activate_tool(self, with_brick):
        if not self._tools_created:
            total = GRIPPER_WEIGHT_KG + BRICK_WEIGHT_KG
            cog = [(GRIPPER_WEIGHT_KG * g + BRICK_WEIGHT_KG * b) / total
                   for g, b in zip(GRIPPER_COG_MM, BRICK_COG_MM)]
            if not (self._create_tool(TOOL_NAME_EMPTY, GRIPPER_WEIGHT_KG, GRIPPER_COG_MM)
                    and self._create_tool(TOOL_NAME_WITH_BRICK, total, cog)):
                return False
            self._tools_created = True
        name = TOOL_NAME_WITH_BRICK if with_brick else TOOL_NAME_EMPTY
        res = self._call(self._tool_set, SetCurrentTool.Request(name=name))
        if not res or not res.success:
            self.log.error(f'Could not activate tool profile {name!r} on the controller.')
            return False
        cur = self._call(self._tool_get, GetCurrentTool.Request())
        if not cur or not cur.success or cur.info != name:
            self.log.error(f'Controller reports tool profile {cur.info if cur else None!r}, expected {name!r}.')
            return False
        self.log.info(f'Active tool profile: {name!r}')
        return True

    def sync_payload(self):
        """Set the tool weight profile matching the current vacuum state (call once at the start)."""
        if not self._payload_configured():
            return self.set_payload(False)
        vac = get_vacuum(self.node)
        if vac is None:
            self.log.error('Cannot read the vacuum state to choose the tool weight.')
            return False
        return self.set_payload(vac)

    # ---------- keep the tool level (only turns about global Z) ----------

    def _path_stays_level(self, trajectory, level_ref, z_limits_mm=None):
        """Forward kinematics of every planned waypoint: True if none tilts more than PATH_TILT_TOL_DEG
        from level_ref (turning about the global Z axis is allowed) and, if given, the flange height stays
        within z_limits_mm (min, max). level_ref=None checks height only.
        Returns None if validation fails (not a path-limit rejection)."""
        jt = trajectory.joint_trajectory
        if not jt.points:
            self.log.error('MoveIt returned an empty trajectory.')
            return None
        if not self._fk.wait_for_service(timeout_sec=5.0):
            self.log.error(f'{NS}/compute_fk not available; cannot check the planned path. Not moving.')
            return None
        r_ref = _rot_q(level_ref) if level_ref is not None else None
        worst = 0.0
        for i, pt in enumerate(jt.points):
            req = GetPositionFK.Request(fk_link_names=[FLANGE_LINK])
            req.header.frame_id = BASE_FRAME
            req.robot_state.joint_state.name = list(jt.joint_names)
            req.robot_state.joint_state.position = list(pt.positions)
            res = self._call(self._fk, req, timeout=5.0)
            if res is None or res.error_code.val != MoveItErrorCodes.SUCCESS or not res.pose_stamped:
                self.log.error(f'Forward kinematics failed for waypoint {i}; not moving.')
                return None
            pos = res.pose_stamped[0].pose.position
            if not math.isfinite(pos.z):
                self.log.error(f'Forward kinematics returned a non-finite height for waypoint {i}; not moving.')
                return None
            if z_limits_mm and not z_limits_mm[0] <= pos.z * 1000.0 <= z_limits_mm[1]:
                self.log.warning(f'Planned waypoint {i}/{len(jt.points)} has the flange at z = {pos.z * 1000.0:.1f} mm '
                                 f'(allowed {z_limits_mm[0]:.0f}..{z_limits_mm[1]:.0f}); rejecting this plan.')
                return False
            if r_ref is None:
                continue
            o = res.pose_stamped[0].pose.orientation
            tilt = _tilt_deg(r_ref, _rot_q((o.x, o.y, o.z, o.w)))
            worst = max(worst, tilt)
            if tilt > PATH_TILT_TOL_DEG:
                self.log.error(f'Planned waypoint {i}/{len(jt.points)} tilts the tool {tilt:.1f} deg '
                               f'(allowed {PATH_TILT_TOL_DEG:g}); not moving.')
                return False
        self.log.info(f'Planned path checked: {len(jt.points)} waypoints'
                      + (f', max tilt {worst:.2f} deg.' if r_ref is not None else ', height only.'))
        return True

    def _scan_path(self, trajectory, ref):
        """Forward kinematics of every planned waypoint: (highest flange z in mm, largest and mean tilt in
        deg from ref ignoring turns about global Z). None if the check itself fails."""
        jt = trajectory.joint_trajectory
        if not jt.points:
            self.log.error('MoveIt returned an empty trajectory.')
            return None
        if not self._fk.wait_for_service(timeout_sec=5.0):
            self.log.error(f'{NS}/compute_fk not available; cannot check the planned path. Not moving.')
            return None
        r_ref = _rot_q(ref)
        top_z, worst, total = -math.inf, 0.0, 0.0
        for i, pt in enumerate(jt.points):
            req = GetPositionFK.Request(fk_link_names=[FLANGE_LINK])
            req.header.frame_id = BASE_FRAME
            req.robot_state.joint_state.name = list(jt.joint_names)
            req.robot_state.joint_state.position = list(pt.positions)
            res = self._call(self._fk, req, timeout=5.0)
            if res is None or res.error_code.val != MoveItErrorCodes.SUCCESS or not res.pose_stamped:
                self.log.error(f'Forward kinematics failed for waypoint {i}; not moving.')
                return None
            pose = res.pose_stamped[0].pose
            if not math.isfinite(pose.position.z):
                self.log.error(f'Forward kinematics returned a non-finite height for waypoint {i}; not moving.')
                return None
            o = pose.orientation
            top_z = max(top_z, pose.position.z * 1000.0)
            tilt = _tilt_deg(r_ref, _rot_q((o.x, o.y, o.z, o.w)))
            worst = max(worst, tilt)
            total += tilt
        return top_z, worst, total / len(jt.points)

    def _execute_trajectory(self, trajectory):
        """Execute a planned trajectory. True on success."""
        if not self._execute.wait_for_server(timeout_sec=10.0):
            self.log.error(f'{NS}/execute_trajectory not available; not moving.')
            return False
        handle = self._wait(self._execute.send_goal_async(ExecuteTrajectory.Goal(trajectory=trajectory)),
                            ACCEPT_TIMEOUT_S)
        if handle is None or not handle.accepted:
            self.log.error('MoveIt did not accept the trajectory for execution.')
            return False
        result = self._wait(handle.get_result_async(), MOTION_TIMEOUT_S)
        if result is None:
            self.log.error(f'No execution result after {MOTION_TIMEOUT_S:.0f} s, cancelling the motion.')
            self._wait(handle.cancel_goal_async(), 5.0)
            return False
        if result.result.error_code.val != MoveItErrorCodes.SUCCESS:
            self.log.error(f'Executing the trajectory failed: {_error_name(result.result.error_code.val)}')
            return False
        return True

    # ---------- arm posture: joints 3-5 not below the flange ----------

    def _joint_heights_mm(self, joint_names, positions):
        """Base-frame z (mm) of the link_3..link_6 origins for a joint state, or None."""
        if not self._fk.wait_for_service(timeout_sec=5.0):
            self.log.error(f'{NS}/compute_fk not available; cannot check the arm posture. Not moving.')
            return None
        req = GetPositionFK.Request(fk_link_names=list(POSTURE_LINKS) + [FLANGE_LINK])
        req.header.frame_id = BASE_FRAME
        req.robot_state.joint_state.name = list(joint_names)
        req.robot_state.joint_state.position = list(positions)
        res = self._call(self._fk, req, timeout=5.0)
        if res is None or res.error_code.val != MoveItErrorCodes.SUCCESS \
                or len(res.pose_stamped) != len(POSTURE_LINKS) + 1:
            self.log.error('Forward kinematics failed for the arm posture check; not moving.')
            return None
        return [ps.pose.position.z * 1000.0 for ps in res.pose_stamped]

    def _arm_above_flange(self, joint_names, positions, where, quiet=False):
        """True if joints 3, 4 and 5 are not below joint 6 (flange), within ARM_ABOVE_FLANGE_TOL_MM."""
        zs = self._joint_heights_mm(joint_names, positions)
        if zs is None:
            return False
        flange_z = zs[-1]
        heights = ', '.join(f'joint {i} z = {z:.0f}' for i, z in zip((3, 4, 5, 6), zs))
        low = [f'joint {i}' for i, z in zip((3, 4, 5), zs[:-1]) if z < flange_z - ARM_ABOVE_FLANGE_TOL_MM]
        if low:
            self.log.error(f'Arm posture {where}: {" and ".join(low)} below the flange ({heights} mm); '
                           'the descent could hit the table with the arm. Not moving.')
            return False
        if not quiet:
            self.log.info(f'Arm posture {where} OK ({heights} mm).')
        return True

    def _end_posture_ok(self, trajectory):
        """Last planned waypoint: True if joints 3, 4 and 5 are not below joint 6 (within
        ARM_ABOVE_FLANGE_TOL_MM), False if one is (reject the plan), None if the check itself fails."""
        jt = trajectory.joint_trajectory
        if not jt.points:
            self.log.error('MoveIt returned an empty trajectory.')
            return None
        return self._joint_goal_posture_ok(jt.joint_names, jt.points[-1].positions)

    def _joint_goal_posture_ok(self, joint_names, positions, where='Plan ends'):
        zs = self._joint_heights_mm(joint_names, positions)
        if zs is None:
            return None
        if not all(math.isfinite(z) for z in zs):
            self.log.error('Forward kinematics returned non-finite joint heights; not moving.')
            return None
        heights = ', '.join(f'joint {i} z = {z:.0f}' for i, z in zip((3, 4, 5, 6), zs))
        low = [f'joint {i}' for i, z in zip((3, 4, 5), zs[:-1]) if z < zs[-1] - ARM_ABOVE_FLANGE_TOL_MM]
        if low:
            self.log.warning(f'{where} with {" and ".join(low)} below joint 6 ({heights} mm; '
                             f'tolerance {ARM_ABOVE_FLANGE_TOL_MM:g} mm); '
                             'rejecting this plan.')
            return False
        return True

    def _ik_search_seeds(self):
        """Current joint state followed by random seeds inside the running MoveIt's joint limits."""
        names = [f'joint_{i}' for i in range(1, 7)]
        msgs = []
        sub = self.node.create_subscription(JointState, f'{NS}/joint_states', msgs.append, 10)
        try:
            for _ in range(50):
                if msgs:
                    break
                rclpy.spin_once(self.node, timeout_sec=0.1)
        finally:
            self.node.destroy_subscription(sub)
        if not msgs or not self._params.wait_for_service(timeout_sec=5.0):
            self.log.error('Cannot read joint states or MoveIt joint limits for the IK search; not moving.')
            return None
        js = msgs[-1]
        current = dict(zip(js.name, js.position))
        if any(n not in current or not math.isfinite(current[n]) for n in names):
            self.log.error('Current joint state is incomplete or invalid; cannot search IK goals.')
            return None
        keys = [f'robot_description_planning.joint_limits.{n}.{b}_position'
                for n in names for b in ('min', 'max')]
        res = self._wait(self._params.call_async(GetParameters.Request(names=keys)), 5.0)
        if res is None or len(res.values) != len(keys) \
                or any(v.type != ParameterType.PARAMETER_DOUBLE for v in res.values):
            self.log.error('Cannot read all MoveIt position limits for the IK search; not moving.')
            return None
        vals = [v.double_value for v in res.values]
        limits = list(zip(vals[::2], vals[1::2]))
        if any(not math.isfinite(lo) or not math.isfinite(hi) or lo >= hi for lo, hi in limits):
            self.log.error('Invalid MoveIt position limits; cannot search IK goals.')
            return None
        if any(not lo <= current[n] <= hi for n, (lo, hi) in zip(names, limits)):
            self.log.error('Current joints are outside MoveIt position limits; cannot search IK goals.')
            return None
        if IK_GOAL_SEARCH_ATTEMPTS < 1:
            self.log.error('IK_GOAL_SEARCH_ATTEMPTS must be at least 1; not moving.')
            return None
        rng = random.Random()
        seeds = [[current[n] for n in names]]
        seeds.extend([[rng.uniform(lo, hi) for lo, hi in limits] for _ in range(IK_GOAL_SEARCH_ATTEMPTS - 1)])
        return names, limits, seeds

    def _ik_joint_goal(self, names, limits, seed, flange_m, orientation):
        """Return (status, joint positions); status is 'ok', 'retry', or 'error'."""
        req = GetPositionIK.Request()
        ik = req.ik_request
        ik.group_name = GROUP
        ik.ik_link_name = FLANGE_LINK
        ik.avoid_collisions = True
        ik.timeout.sec = 1
        ik.robot_state.is_diff = True
        ik.robot_state.joint_state.name = list(names)
        ik.robot_state.joint_state.position = list(seed)
        ik.pose_stamped.header.frame_id = BASE_FRAME
        p = ik.pose_stamped.pose
        p.position.x, p.position.y, p.position.z = flange_m
        p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = orientation
        res = self._call(self._ik, req, timeout=5.0)
        if res is None:
            self.log.error('IK request timed out; not moving.')
            return 'error', None
        if res.error_code.val in (MoveItErrorCodes.NO_IK_SOLUTION, MoveItErrorCodes.TIMED_OUT):
            self.log.info(f'IK returned {_error_name(res.error_code.val)} for this seed; trying another.')
            return 'retry', None
        if res.error_code.val != MoveItErrorCodes.SUCCESS:
            self.log.error(f'IK search failed: {_error_name(res.error_code.val)}; not moving.')
            return 'error', None
        by_name = dict(zip(res.solution.joint_state.name, res.solution.joint_state.position))
        if any(n not in by_name or not math.isfinite(by_name[n]) for n in names):
            self.log.error('IK returned an incomplete or invalid joint state; not moving.')
            return 'error', None
        positions = [by_name[n] for n in names]
        if any(not lo <= q <= hi for q, (lo, hi) in zip(positions, limits)):
            self.log.warning('IK solution is outside MoveIt joint limits; trying another seed.')
            return 'retry', None
        posture_ok = self._joint_goal_posture_ok(names, positions, where='IK solution ends')
        if posture_ok is None:
            return 'error', None
        return ('ok', positions) if posture_ok else ('retry', None)

    def _trajectory_reaches_pose(self, trajectory, flange_m, orientation):
        """Check the joint-goal trajectory still ends at the requested pose."""
        jt = trajectory.joint_trajectory
        if not jt.points or not self._fk.wait_for_service(timeout_sec=5.0):
            self.log.error('Cannot check the joint-goal trajectory endpoint; not moving.')
            return None
        req = GetPositionFK.Request(fk_link_names=[FLANGE_LINK])
        req.header.frame_id = BASE_FRAME
        req.robot_state.joint_state.name = list(jt.joint_names)
        req.robot_state.joint_state.position = list(jt.points[-1].positions)
        res = self._call(self._fk, req, timeout=5.0)
        if res is None or res.error_code.val != MoveItErrorCodes.SUCCESS or not res.pose_stamped:
            self.log.error('Forward kinematics failed for the joint-goal endpoint; not moving.')
            return None
        p = res.pose_stamped[0].pose
        xyz = (p.position.x, p.position.y, p.position.z)
        q = (p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w)
        if not all(math.isfinite(v) for v in (*xyz, *q)) or abs(sum(v * v for v in q) - 1.0) > 0.001:
            self.log.error('Forward kinematics returned an invalid endpoint pose; not moving.')
            return None
        distance = math.dist(xyz, flange_m)
        angle = _angle_between_deg(_rot_q(q), _rot_q(orientation))
        if distance > 0.001 or angle > math.degrees(0.01):
            self.log.warning(f'Joint-goal endpoint differs from target by {distance * 1000:.2f} mm and '
                             f'{angle:.2f} deg; trying another seed.')
            return False
        return True

    def _ik_below(self, joint_names, seed, flange_m, orientation, down_mm):
        """Joint positions with the flange down_mm below flange_m (same orientation), IK seeded with `seed`
        so it stays on the same arm configuration. None if unreachable."""
        req = GetPositionIK.Request()
        ik = req.ik_request
        ik.group_name = GROUP
        ik.avoid_collisions = False
        ik.robot_state.joint_state.name = list(joint_names)
        ik.robot_state.joint_state.position = list(seed)
        ik.pose_stamped.header.frame_id = BASE_FRAME
        ik.ik_link_name = FLANGE_LINK
        p = ik.pose_stamped.pose
        p.position.x, p.position.y, p.position.z = flange_m[0], flange_m[1], flange_m[2] - down_mm / 1000.0
        p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = orientation
        res = self._call(self._ik, req, timeout=5.0)
        if res is None or res.error_code.val != MoveItErrorCodes.SUCCESS:
            self.log.error(f'No arm solution {down_mm:.0f} mm below this point; not moving.')
            return None
        by_name = dict(zip(res.solution.joint_state.name, res.solution.joint_state.position))
        if any(n not in by_name for n in joint_names):
            self.log.error('IK returned an incomplete joint state for the descent check; not moving.')
            return None
        return [by_name[n] for n in joint_names]

    def _descent_posture_ok(self, joint_names, top, flange_m, orientation, descent_mm):
        """Follow the straight descent in DESCENT_CHECK_STEP_MM steps (each IK seeded with the previous
        step) and check the arm posture at every step. A joint jump larger than DESCENT_MAX_JOINT_STEP_DEG
        means the arm would change configuration, so this prediction cannot be trusted: refuse."""
        if not self._ik.wait_for_service(timeout_sec=5.0):
            self.log.error(f'{NS}/compute_ik not available; cannot check the descent posture. Not moving.')
            return False
        steps = max(1, math.ceil(descent_mm / DESCENT_CHECK_STEP_MM))
        prev = list(top)
        for k in range(1, steps + 1):
            down = descent_mm * k / steps
            cur = self._ik_below(joint_names, prev, flange_m, orientation, down)
            if cur is None:
                return False
            jump = max(abs(math.degrees(a - b)) for a, b in zip(cur, prev))
            if jump > DESCENT_MAX_JOINT_STEP_DEG:
                self.log.error(f'At {down:.0f} mm down a joint would jump {jump:.0f} deg (arm changes '
                               'configuration); the descent cannot be predicted. Not moving.')
                return False
            last = k == steps
            if not self._arm_above_flange(joint_names, cur, f'{down:.0f} mm down', quiet=not last):
                return False
            prev = cur
        return True

    def _posture_ok(self, trajectory, flange_m, orientation, descent_mm):
        """Arm posture at the planned goal and (if descent_mm > 0) along the whole straight descent."""
        jt = trajectory.joint_trajectory
        if not jt.points:
            self.log.error('MoveIt returned an empty trajectory.')
            return False
        goal = list(jt.points[-1].positions)
        if not self._arm_above_flange(jt.joint_names, goal, 'at the point'):
            return False
        if descent_mm <= 0:
            return True
        return self._descent_posture_ok(jt.joint_names, goal, flange_m, orientation, descent_mm)

    # ---------- the motions ----------

    def move_to(self, cup_mm, direction='-x', roll_deg=TOOL_ROLL_DEG,
                velocity_scaling=VELOCITY_SCALING, label='target', flange_target=False, level_ref=None,
                check_posture=False, descent_mm=0.0, max_z_mm=PATH_MAX_Z_MM,
                check_end_posture=CHECK_END_POSTURE, search_joint_goal=False):
        """MoveIt: move the cup (or flange if flange_target) to [x, y, z] with the tool looking `direction`
        ('+x', '-x', '+y', '-y' or 'down'), turned roll_deg about its own axis (joint 6),
        without the robot hitting itself or the tool box. Returns True when arrived.
        level_ref (quaternion): along the whole path the tool may only turn about the global Z axis
        relative to this orientation (tilt about global X/Y at most PATH_TILT_TOL_DEG). The path is
        planned first, every waypoint is checked, and only then executed.
        check_posture: plan first and only move if joints 3, 4 and 5 are not below the flange at the
        goal and at every DESCENT_CHECK_STEP_MM of the straight descent that follows (predicted with IK).
        max_z_mm: absolute flange ceiling (default PATH_MAX_Z_MM; None disables); a plan with any waypoint
        above it is rejected and replanned, up to PATH_PLANNING_ATTEMPTS times.
        check_end_posture: a plan whose last waypoint has joint 3, 4 or 5 below joint 6 is rejected and
        replanned the same way (default CHECK_END_POSTURE).
        search_joint_goal: use collision-checked IK seeds to find an acceptable end posture before planning."""
        if direction not in TOOL_DIRECTIONS:
            raise ValueError(f'direction must be one of {list(TOOL_DIRECTIONS)}, not {direction!r}')
        orientation = _qmul(TOOL_DIRECTIONS[direction], _qz(roll_deg))
        if level_ref is not None and not turns_only_about_z(level_ref, orientation):
            self.log.error(f'Target orientation ({direction}, roll {roll_deg:+.0f} deg) is not the first '
                           'orientation turned about the global Z axis only; not moving.')
            return False
        if flange_target:
            flange_m = [c / 1000.0 for c in cup_mm]
        else:
            # The cup is TOOL_LENGTH_MM in front of the flange along the tool axis.
            flange_m = [(c - TOOL_LENGTH_MM * a) / 1000.0 for c, a in zip(cup_mm, _tool_axis(orientation))]
        if max_z_mm is not None and (not math.isfinite(max_z_mm) or flange_m[2] * 1000.0 > max_z_mm):
            self.log.error('Target flange height exceeds the ceiling or the ceiling is invalid; not moving.')
            return False

        if not self._move.wait_for_server(timeout_sec=10.0):
            self.log.error(f'MoveIt is not running ({NS}/move_action not found). '
                           'Start it with: ros2 launch m1013_brick moveit.launch.py')
            return False
        self._target = None
        if not self.robot_ok('before the move'):
            return False
        if level_ref is not None:
            p = self.pose()
            if p is None:
                self.log.error('Cannot read the start orientation; not moving.')
                return False
            start_z_mm = p[2]
            tilt = _tilt_deg(_rot_q(level_ref), _rot_zyz(*p[3:6]))
            if tilt > PATH_TILT_TOL_DEG:
                self.log.error(f'The tool is tilted {tilt:.1f} deg from the first pattern orientation '
                               f'(allowed {PATH_TILT_TOL_DEG:g}); not moving.')
                return False
        problems = self._joints_outside_moveit_limits()
        if problems:
            for p in problems:
                self.log.error(f'Start position outside MoveIt joint limits: {p}')
            self.log.error('MoveIt cannot plan from here. Jog that joint back inside the range '
                           '(control panel or teach pendant), then run again.')
            return False
        if problems is None:
            self.log.warning('Could not check the joint limits before planning; continuing.')
        if not self._tool_attached:
            self._attach_tool_box()
            self._tool_attached = True
        if search_joint_goal:
            if not self._ik.wait_for_service(timeout_sec=5.0):
                self.log.error(f'{NS}/compute_ik not available; cannot search joint goals.')
                return False
            search = self._ik_search_seeds()
            if search is None:
                return False
            ik_names, ik_limits, ik_seeds = search

        goal = MoveGroup.Goal()
        req = goal.request
        req.group_name = GROUP
        req.start_state.is_diff = True               # start from wherever the robot is now
        req.goal_constraints = [_goal_constraints(flange_m, orientation)]
        req.pipeline_id = 'ompl'
        req.num_planning_attempts = 5
        req.allowed_planning_time = PLANNING_TIME_S
        req.max_velocity_scaling_factor = velocity_scaling
        req.max_acceleration_scaling_factor = ACCELERATION_SCALING
        goal.planning_options.plan_only = (search_joint_goal or level_ref is not None or check_posture
                                           or max_z_mm is not None or check_end_posture)
        replan = search_joint_goal or max_z_mm is not None or check_end_posture
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True

        x, y, z = cup_mm
        target_name = 'flange' if flange_target else 'cup'
        self.log.info(f'Moving to {label}: {target_name} at ({x:.0f}, {y:.0f}, {z:.0f}) mm, tool looking {direction}, '
                      f'roll {roll_deg:+.0f} deg' + (', tool kept level (only turns about Z)' if level_ref else ''))
        attempts = IK_GOAL_SEARCH_ATTEMPTS if search_joint_goal else PATH_PLANNING_ATTEMPTS if replan else 1
        # Soft tilt preference (no hard limit): absolute tilt of every waypoint from the level target
        # orientation, ignoring turns about global Z. Tilt already present at the start is not excused.
        prefer_level = max_z_mm is not None and level_ref is None
        best = None   # ((max tilt, mean tilt) deg, trajectory): flattest plan under the ceiling so far
        chosen = None
        for attempt in range(1, attempts + 1):
            if search_joint_goal:
                self.log.info(f'IK joint-goal search attempt {attempt}/{attempts}.')
                status, positions = self._ik_joint_goal(ik_names, ik_limits, ik_seeds[attempt - 1],
                                                        flange_m, orientation)
                if status == 'error':
                    return False
                if status == 'retry':
                    continue
                req.goal_constraints = [Constraints(joint_constraints=[
                    JointConstraint(joint_name=name, position=position, tolerance_above=0.0001,
                                    tolerance_below=0.0001, weight=1.0)
                    for name, position in zip(ik_names, positions)])]
            if max_z_mm is not None:
                self.log.info(f'Planning attempt {attempt}/{attempts}: flange ceiling {max_z_mm:g} mm.')
            handle = self._wait(self._move.send_goal_async(goal), ACCEPT_TIMEOUT_S)
            if handle is None or not handle.accepted:
                self.log.error('MoveIt did not accept the goal. Restart MoveIt: ros2 launch m1013_brick moveit.launch.py')
                return False
            result = self._wait(handle.get_result_async(), MOTION_TIMEOUT_S)
            if result is None:
                self.log.error(f'No result after {MOTION_TIMEOUT_S:.0f} s, cancelling the motion.')
                self._wait(handle.cancel_goal_async(), 5.0)
                return False
            code = result.result.error_code.val
            if code != MoveItErrorCodes.SUCCESS:
                retry_codes = (MoveItErrorCodes.PLANNING_FAILED, MoveItErrorCodes.TIMED_OUT,
                               MoveItErrorCodes.GOAL_IN_COLLISION) if search_joint_goal else (
                                   MoveItErrorCodes.PLANNING_FAILED,)
                if replan and code in retry_codes:
                    self.log.warning(f'MoveIt failed: {_error_name(code)}; trying another planning attempt.')
                    continue
                self.log.error(f'MoveIt failed: {_error_name(code)}. '
                               'See the terminal running MoveIt (move_group) for details.')
                return False
            if not goal.planning_options.plan_only:
                chosen = True   # MoveIt already executed the move
                break
            traj = result.result.planned_trajectory
            if search_joint_goal:
                pose_ok = self._trajectory_reaches_pose(traj, flange_m, orientation)
                if pose_ok is None:
                    return False
                if not pose_ok:
                    continue
            if check_end_posture or search_joint_goal:
                end_ok = self._end_posture_ok(traj)
                if end_ok is None:
                    return False
                if not end_ok:
                    continue
            if prefer_level:
                scan = self._scan_path(traj, orientation)
                if scan is None:
                    return False
                top_z, tilt, mean_tilt = scan
                if top_z > max_z_mm:
                    self.log.warning(f'Plan {attempt}: flange reaches z = {top_z:.1f} mm '
                                     f'(ceiling {max_z_mm:g}); rejecting this plan.')
                    continue
                if best is None or (tilt, mean_tilt) < best[0]:
                    best = ((tilt, mean_tilt), traj)
                if tilt <= PATH_TILT_PREFERRED_DEG:
                    self.log.info(f'Plan {attempt}: max tilt {tilt:.1f} deg from level, '
                                  f'top z {top_z:.0f} mm; using it.')
                    chosen = traj
                    break
                self.log.info(f'Plan {attempt}: tilts the brick up to {tilt:.1f} deg from level '
                              f'(mean {mean_tilt:.1f}; preferred <= {PATH_TILT_PREFERRED_DEG:g}); '
                              'trying for a flatter one.')
                continue
            if level_ref is not None or max_z_mm is not None:
                z_limits = (min(start_z_mm, flange_m[2] * 1000.0) - PATH_HEIGHT_TOL_MM,
                            PATH_MAX_Z_MM) if level_ref is not None else (-math.inf, max_z_mm)
                if max_z_mm is not None:
                    z_limits = (z_limits[0], min(z_limits[1], max_z_mm))
                path_ok = self._path_stays_level(traj, level_ref, z_limits)
                if path_ok is None:
                    return False
                if not path_ok:
                    continue
            chosen = traj
            break
        if chosen is None and best is not None:
            self.log.warning(f'No plan within {PATH_TILT_PREFERRED_DEG:g} deg of level after {attempts} '
                             f'attempt(s); using the flattest one under the ceiling (max {best[0][0]:.1f} deg, '
                             f'mean {best[0][1]:.1f} deg).')
            chosen = best[1]
        if chosen is None:
            self.log.error(f'No acceptable path after {attempts} planning attempt(s); not moving.')
            return False
        if chosen is not True:
            if check_posture and not self._posture_ok(chosen, flange_m, orientation, descent_mm):
                return False
            if not self._execute_trajectory(chosen):
                return False
        if not self.wait_until_still():
            self.log.error('The robot did not come to rest after the MoveIt move')
            return False
        # MoveIt/the controller say "success" when the trajectory time is over, not when the robot is there.
        flange_mm = [v * 1000.0 for v in flange_m]
        if not self.robot_ok('after the move') or not self.at_target(flange_mm, orientation, 'after the move'):
            return False
        self._target = (flange_mm, orientation)
        self.log.info(f'Arrived (checked). Controller TCP pose (x y z rx ry rz): {self.pose()}')
        return True

    def descend_until_contact(self, max_descent_mm):
        """Straight down at DESCENT_SPEED_MM_S, at most max_descent_mm, stopping on contact.
        On contact, waits VACUUM_DELAY_S and toggles the vacuum (on -> off, off -> on).
        Returns True on contact, False if it went the whole way without contact, None on an error.
        Refuses to start unless the robot is in STANDBY and still at the last move_to target."""
        if not self.wait_until_still():
            self.log.error('The robot did not come to rest before the descent')
            return None
        if not self.robot_ok('before the descent'):
            return None
        if self._target and not self.at_target(*self._target, 'before the descent'):
            return None

        free_air = None   # force with the tool in free air; contact = a change from this
        if not self.sim:
            reads = [f for f in (self._tool_force() for _ in range(10)) if f]
            if not reads:
                self.log.error('Cannot read the tool force')
                return None
            free_air = [sum(f[i] for f in reads) / len(reads) for i in range(3)]
            self.log.info(f'Free-air tool force (N): {[round(v, 1) for v in free_air]}')

        start_z = self.pose()[2]
        self.log.info(f'Going down at {DESCENT_SPEED_MM_S:.0f} mm/s (max {max_descent_mm:.0f} mm) until contact...')
        down = MoveLine.Request(pos=[0.0, 0.0, -float(max_descent_mm), 0.0, 0.0, 0.0],
                                vel=[DESCENT_SPEED_MM_S, 30.0], acc=[DESCENT_ACC_MM_S2, 60.0],
                                ref=DR_BASE, mode=DR_MV_MOD_REL, sync_type=ASYNC)
        res = self._call(self._line, down)
        if not res or not res.success:
            self.log.error('The robot refused the downward move')
            self.robot_ok('when starting the descent')   # logs the state and alarm if that is why
            return None

        contact = None
        started = time.time()
        while time.time() - started < max_descent_mm / DESCENT_SPEED_MM_S + 10.0:
            if self.sim:
                p = self.pose()
                if p:
                    touching, box_bottom = _sim_box_touches_brick(p)
                    if touching:
                        contact = (f'tool box bottom at z = {box_bottom:.1f} mm reached the brick top '
                                   f'({SIM_BRICK_TOP_MM:.0f} mm)')
            else:
                f = self._tool_force()
                if f:
                    extra = math.dist(f, free_air)
                    if extra > FORCE_LIMIT_N:
                        contact = (f'extra tool force {extra:.1f} N (> {FORCE_LIMIT_N:.0f} N), '
                                   f'force (N) {[round(v, 1) for v in f]}')
            if contact:
                self._call(self._stop, MoveStop.Request(stop_mode=DR_QSTOP))
                break
            state = self._call(self._check, CheckMotion.Request())
            if state and state.status == DR_STATE_IDLE and time.time() - started > 0.5:
                break
            time.sleep(0.01)
        else:
            self._call(self._stop, MoveStop.Request(stop_mode=DR_QSTOP))
            self.log.error('The downward move took too long; stopped it.')

        time.sleep(0.5)   # let the robot settle after the stop
        self._target = None   # the robot is no longer at the MoveIt target
        if not self.robot_ok('after the descent'):
            return None
        end = self.pose()
        went_down = start_z - end[2] if end else float('nan')
        if contact:
            self.log.info(f'CONTACT: {contact}')
            self.log.info(f'Stopped after {went_down:.1f} mm. Flange pose (x y z rx ry rz): {end}')
            self.log.info(f'Toggling the vacuum in {VACUUM_DELAY_S:g} s...')
            time.sleep(VACUUM_DELAY_S)
            vac = toggle_vacuum(self.node)
            if vac is None:
                self.log.error('Could not switch the vacuum (io/set_ctrl_box_digital_output failed)')
                return None
            self.log.info(f'Vacuum {"ON" if vac else "OFF"}')
            if not self._vacuum_confirmed(vac):
                return None
            # The tool weight is deliberately NOT switched here (only set once at the start of the run).
        else:
            self.log.warning(f'No contact within {max_descent_mm:.0f} mm; went down {went_down:.1f} mm and stopped.')
        return contact is not None

    def _lift_back(self, start, orientation):
        """Straight up (base Z, no rotation) by exactly the distance the descent went down, back to the
        pose `start` measured before the descent. True when back there."""
        if not self.wait_until_still():
            self.log.error('The robot did not come to rest before the lift')
            return False
        if not self.robot_ok('before the lift'):
            return False
        end = self.pose()
        if end is None:
            self.log.error('Cannot read the pose before the lift')
            return False
        rise = start[2] - end[2]
        if math.dist(start[:2], end[:2]) > ARRIVAL_TOL_MM or rise < -ARRIVAL_TOL_MM:
            self.log.error(f'Unexpected pose after the descent {end} (started at {start}); not lifting.')
            return False
        self._target = None
        if rise > 0.5:
            self.log.info(f'Going up {rise:.1f} mm (the distance it went down) to z = {start[2]:.1f} mm...')
            up = MoveLine.Request(pos=[0.0, 0.0, float(rise), 0.0, 0.0, 0.0],
                                  vel=[DESCENT_SPEED_MM_S, 30.0], acc=[DESCENT_ACC_MM_S2, 60.0],
                                  ref=DR_BASE, mode=DR_MV_MOD_REL, sync_type=ASYNC)
            res = self._call(self._line, up)
            if not res or not res.success:
                self.log.error('The robot refused the upward move')
                self.robot_ok('when starting the lift')
                return False
            time.sleep(0.5)
            if not self.wait_until_still(timeout_s=rise / DESCENT_SPEED_MM_S + 10.0):
                self._call(self._stop, MoveStop.Request(stop_mode=DR_QSTOP))
                self.log.error('The upward move took too long; stopped it.')
                return False
        if not self.robot_ok('after the lift') or not self.at_target(start[:3], orientation, 'after the lift'):
            return False
        self._target = (list(start[:3]), orientation)
        return True

    def touch_down(self, above_mm, direction, max_descent_mm, roll_deg=TOOL_ROLL_DEG, label='B',
                   flange_target=False, keep_level=False, lift_back=False, check_posture=False, max_z_mm=PATH_MAX_Z_MM,
                   search_joint_goal=False):
        """Go above a brick with MoveIt, then slowly down until contact (at most max_descent_mm).
        above_mm is a cup position by default, or a flange position if flange_target is True.
        max_descent_mm <= 0 only does the MoveIt move.
        On contact the vacuum is toggled (see descend_until_contact).
        keep_level: the first such move goes freely to its orientation; every later keep_level move may
        only turn the tool about the global Z axis (see move_to level_ref).
        check_posture: refuse the point if joints 3-5 would be below the flange there or at the bottom
        of the descent (see move_to).
        max_z_mm: height-only travel ceiling, with replanning before any execution (see move_to).
        search_joint_goal: search IK seeds for an acceptable end posture before planning (see move_to).
        lift_back: after the descent (contact or not) go straight up the same distance it went down.
        Returns True on contact (or no descent asked), False if no contact was found, None on an error."""
        level_ref = self._level_ref if keep_level else None
        if not self.move_to(above_mm, direction, roll_deg, label=f'{label} (above the brick)',
                            flange_target=flange_target, level_ref=level_ref,
                            check_posture=check_posture, descent_mm=max(max_descent_mm, 0.0),
                            max_z_mm=max_z_mm, search_joint_goal=search_joint_goal):
            return None
        orientation = _qmul(TOOL_DIRECTIONS[direction], _qz(roll_deg))
        if keep_level and self._level_ref is None:
            self._level_ref = orientation
            self.log.info('Orientation fixed: from now on the tool only turns about the global Z axis.')
        if max_descent_mm <= 0:
            self.log.info('max_descent_mm is 0: no descent.')
            return True if self.wait_until_still() else None
        start = self.pose() if lift_back else None
        if lift_back and start is None:
            self.log.error('Cannot read the pose before the descent')
            return None
        result = self.descend_until_contact(max_descent_mm)
        if result is None:
            return None
        if lift_back and not self._lift_back(start, orientation):
            return None
        return result


def _error_name(code):
    names = {v: k for k, v in vars(MoveItErrorCodes).items() if isinstance(v, int)}
    return names.get(code, code)


def _goal_constraints(flange_xyz_m, orientation):
    pos = PositionConstraint(link_name=FLANGE_LINK, weight=1.0)
    pos.header.frame_id = BASE_FRAME
    centre = Pose()
    centre.position.x, centre.position.y, centre.position.z = flange_xyz_m
    centre.orientation.w = 1.0
    pos.constraint_region.primitives = [SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.001])]  # 1 mm
    pos.constraint_region.primitive_poses = [centre]

    ori = OrientationConstraint(link_name=FLANGE_LINK, weight=1.0, absolute_x_axis_tolerance=0.01,
                                absolute_y_axis_tolerance=0.01, absolute_z_axis_tolerance=0.01)
    ori.header.frame_id = BASE_FRAME
    ori.orientation.x, ori.orientation.y, ori.orientation.z, ori.orientation.w = orientation
    return Constraints(position_constraints=[pos], orientation_constraints=[ori])
