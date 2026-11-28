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
import time

import rclpy
from rclpy.action import ActionClient
from geometry_msgs.msg import Pose
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (AttachedCollisionObject, CollisionObject, Constraints, MoveItErrorCodes,
                             OrientationConstraint, PlanningScene, PositionConstraint)
from moveit_msgs.srv import ApplyPlanningScene
from rcl_interfaces.srv import GetParameters
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from dsr_msgs2.srv import CheckMotion, GetCurrentPosx, GetToolForce, MoveLine, MoveStop

from robot_config import (ACCELERATION_SCALING, DESCENT_ACC_MM_S2, DESCENT_SPEED_MM_S, FORCE_LIMIT_N, NS,
                          PLANNING_TIME_S, SIM_BRICK_TOP_MM, SIM_BRICK_X_MM, SIM_BRICK_Y_MM, TOOL_BOX_MM,
                          TOOL_LENGTH_MM, TOOL_ROLL_DEG, VACUUM_DELAY_S, VELOCITY_SCALING)
from vacuum import toggle_vacuum

GROUP = 'manipulator'
BASE_FRAME = 'base_link'
FLANGE_LINK = 'link_6'
ACCEPT_TIMEOUT_S = 15.0               # MoveIt must accept a goal within this time
MOTION_TIMEOUT_S = 120.0              # planning + execution must finish within this time
DR_BASE, DR_MV_MOD_REL, ASYNC, DR_QSTOP, DR_STATE_IDLE = 0, 1, 1, 1, 0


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


def _rot_zyz(a, b, c):
    """Rotation matrix of Doosan's (rx, ry, rz) = ZYZ Euler angles in degrees."""
    a, b, c = (math.radians(v) for v in (a, b, c))
    ca, sa, cb, sb, cc, sc = math.cos(a), math.sin(a), math.cos(b), math.sin(b), math.cos(c), math.sin(c)
    return [[ca * cb * cc - sa * sc, -ca * cb * sc - sa * cc, ca * sb],
            [sa * cb * cc + ca * sc, -sa * cb * sc + ca * cc, sa * sb],
            [-sb * cc, sb * sc, cb]]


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
        self._scene = n.create_client(ApplyPlanningScene, f'{NS}/apply_planning_scene')
        self._params = n.create_client(GetParameters, f'{NS}/move_group/get_parameters')
        self._move = ActionClient(n, MoveGroup, f'{NS}/move_action')
        self._tool_attached = False
        self._sim = None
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
        """Flange pose [x, y, z, rx, ry, rz] (mm, deg) in the base frame, or None."""
        res = self._call(self._posx, GetCurrentPosx.Request(ref=DR_BASE))
        return [round(v, 1) for v in res.task_pos_info[0].data[:6]] if res and res.success else None

    def _tool_force(self):
        res = self._call(self._force, GetToolForce.Request(ref=DR_BASE))
        return list(res.tool_force[:3]) if res and res.success else None

    def wait_until_still(self, timeout_s=15.0):
        """MoveIt reports "arrived" while the controller may still be finishing the move.
        Starting the next move before the robot is really still mixes the two moves."""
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

    # ---------- the motions ----------

    def move_to(self, cup_mm, direction='-x', roll_deg=TOOL_ROLL_DEG,
                velocity_scaling=VELOCITY_SCALING, label='target'):
        """MoveIt: move the cup to cup_mm [x, y, z] with the tool looking `direction`
        ('+x', '-x', '+y', '-y' or 'down'), turned roll_deg about its own axis (joint 6),
        without the robot hitting itself or the tool box. Returns True when arrived."""
        if direction not in TOOL_DIRECTIONS:
            raise ValueError(f'direction must be one of {list(TOOL_DIRECTIONS)}, not {direction!r}')
        orientation = _qmul(TOOL_DIRECTIONS[direction], _qz(roll_deg))
        # The cup is TOOL_LENGTH_MM in front of the flange along the tool axis.
        flange_m = [(c - TOOL_LENGTH_MM * a) / 1000.0 for c, a in zip(cup_mm, _tool_axis(orientation))]

        if not self._move.wait_for_server(timeout_sec=10.0):
            self.log.error(f'MoveIt is not running ({NS}/move_action not found). '
                           'Start it with: ros2 launch m1013_brick moveit.launch.py')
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

        goal = MoveGroup.Goal()
        req = goal.request
        req.group_name = GROUP
        req.start_state.is_diff = True               # start from wherever the robot is now
        req.goal_constraints = [_goal_constraints(flange_m, orientation)]
        req.num_planning_attempts = 5
        req.allowed_planning_time = PLANNING_TIME_S
        req.max_velocity_scaling_factor = velocity_scaling
        req.max_acceleration_scaling_factor = ACCELERATION_SCALING
        goal.planning_options.plan_only = False      # plan and execute
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True

        x, y, z = cup_mm
        self.log.info(f'Moving to {label}: cup at ({x:.0f}, {y:.0f}, {z:.0f}) mm, tool looking {direction}, '
                      f'roll {roll_deg:+.0f} deg')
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
            names = {v: k for k, v in vars(MoveItErrorCodes).items() if isinstance(v, int)}
            self.log.error(f'MoveIt failed: {names.get(code, code)}. '
                           'See the terminal running MoveIt (move_group) for details.')
            return False
        if not self.wait_until_still():
            self.log.error('The robot did not come to rest after the MoveIt move')
            return False
        self.log.info(f'Arrived. Flange pose (x y z rx ry rz): {self.pose()}')
        return True

    def descend_until_contact(self, max_descent_mm):
        """Straight down at DESCENT_SPEED_MM_S, at most max_descent_mm, stopping on contact.
        On contact, waits VACUUM_DELAY_S and toggles the vacuum (on -> off, off -> on).
        Returns True on contact, False if it went the whole way without contact, None on an error."""
        if not self.wait_until_still():
            self.log.error('The robot did not come to rest before the descent')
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
        else:
            self.log.warning(f'No contact within {max_descent_mm:.0f} mm; went down {went_down:.1f} mm and stopped.')
        return contact is not None

    def touch_down(self, above_mm, direction, max_descent_mm, roll_deg=TOOL_ROLL_DEG, label='B'):
        """Go above a brick with MoveIt, then slowly down until contact (at most max_descent_mm).
        max_descent_mm <= 0 only does the MoveIt move.
        On contact the vacuum is toggled (see descend_until_contact).
        Returns True on contact (or no descent asked), False if no contact was found, None on an error."""
        if not self.move_to(above_mm, direction, roll_deg, label=f'{label} (above the brick)'):
            return None
        if max_descent_mm <= 0:
            self.log.info('max_descent_mm is 0: no descent.')
            return True if self.wait_until_still() else None
        return self.descend_until_contact(max_descent_mm)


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
