#!/usr/bin/env python3
"""Go above the brick with MoveIt (like move_to_a_moveit.py), then move slowly straight down
and stop as soon as the tool meets resistance (touches the brick).

  1) MoveIt: cup to B_ABOVE, tool pointing TOOL_DIRECTION, self-collision checked (tool box attached).
  2) Doosan movel: straight down at DESCENT_SPEED_MM_S, at most MAX_DESCENT_MM.
     Stops as soon as contact is detected:
       real robot: the tool force measured by the controller changes by more than FORCE_LIMIT_N.
       simulation: the Doosan emulator measures no forces, so contact is computed: the bottom
                   of the tool box reaches the top of the sim brick (SIM_BRICK_*).

    ros2 run m1013_brick move_to_b_moveit.py              # default B_ABOVE
    ros2 run m1013_brick move_to_b_moveit.py -685 0 500   # your own start x y z (cup, mm)
"""
import math
import sys
import time

import rclpy
from rclpy.utilities import remove_ros_args
from dsr_msgs2.srv import CheckMotion, GetCurrentPosx, GetToolForce, MoveLine, MoveStop

from move_to_a_moveit import NS, TOOL_BOX_MM, VELOCITY_SCALING, current_flange_posx, move_cup_to
from vacuum import toggle_vacuum

# Start of the descent (cup x, y, z in mm). With the tool sideways (+x/-x) the tool box hangs
# 150 mm below the flange, so its bottom is at z - 150.
B_ABOVE_MM = [-685.0, 0.0, 400.0] #[-685.0, -350.0, 400.0]
# '+x', '-x' or 'down' (see TOOL_DIRECTIONS in move_to_a_moveit.py). +x cannot reach B_ABOVE_MM.
TOOL_DIRECTION = '-x'
# Turn the tool about its own axis (joint 6 direction): the end effector is mounted 90 deg rotated.
TOOL_ROLL_DEG = 90.0

M1013_MAX_TCP_SPEED_MM_S = 1000.0
# A quarter of the speed used for the MoveIt move (VELOCITY_SCALING of the robot's maximum).
DESCENT_SPEED_MM_S = VELOCITY_SCALING / 12 * M1013_MAX_TCP_SPEED_MM_S   # = 50 mm/s
DESCENT_ACC_MM_S2 = 100.0
MAX_DESCENT_MM = 0.0       # never go further down than this, contact or not
FORCE_LIMIT_N = 20.0         # real robot: this much extra force on the tool = contact
VACUUM_DELAY_S = 2.0         # after contact, wait this long, then toggle the vacuum

# Simulation brick (mujoco/brick_scene.xml): centre (550, -350), 200 x 100 mm, top at z = 380 mm.
SIM_BRICK_X_MM = (450.0, 650.0)
SIM_BRICK_Y_MM = (-400.0, -300.0)
SIM_BRICK_TOP_MM = 380.0

DR_BASE, DR_MV_MOD_REL, ASYNC, DR_QSTOP, DR_STATE_IDLE = 0, 1, 1, 1, 0


def call(node, cli, req, timeout=2.0):
    fut = cli.call_async(req)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=timeout)
    return fut.result()


def rot_zyz(a, b, c):
    """Rotation matrix of Doosan's (rx, ry, rz) = ZYZ Euler angles in degrees."""
    a, b, c = (math.radians(v) for v in (a, b, c))
    ca, sa, cb, sb, cc, sc = math.cos(a), math.sin(a), math.cos(b), math.sin(b), math.cos(c), math.sin(c)
    return [[ca * cb * cc - sa * sc, -ca * cb * sc - sa * cc, ca * sb],
            [sa * cb * cc + ca * sc, -sa * cb * sc + ca * cc, sa * sb],
            [-sb * cc, sb * sc, cb]]


def tool_box_corners(posx):
    """The 8 corners of the tool box in base coordinates (mm), from the flange pose."""
    x, y, z, a, b, c = posx[:6]
    r = rot_zyz(a, b, c)
    wa, wb, d = TOOL_BOX_MM
    corners = []
    for px in (-wa / 2, wa / 2):
        for py in (-wb / 2, wb / 2):
            for pz in (0.0, d):
                corners.append([x + r[0][0] * px + r[0][1] * py + r[0][2] * pz,
                                y + r[1][0] * px + r[1][1] * py + r[1][2] * pz,
                                z + r[2][0] * px + r[2][1] * py + r[2][2] * pz])
    return corners


def sim_box_touches_brick(posx):
    cs = tool_box_corners(posx)
    xs, ys, zs = [p[0] for p in cs], [p[1] for p in cs], [p[2] for p in cs]
    above_brick = (min(xs) < SIM_BRICK_X_MM[1] and max(xs) > SIM_BRICK_X_MM[0]
                   and min(ys) < SIM_BRICK_Y_MM[1] and max(ys) > SIM_BRICK_Y_MM[0])
    return above_brick and min(zs) <= SIM_BRICK_TOP_MM, min(zs)


def main():
    rclpy.init(args=sys.argv)
    node = rclpy.create_node('move_to_b_moveit')
    log = node.get_logger()

    args = remove_ros_args(sys.argv)[1:]
    start = [float(v) for v in args[:3]] if len(args) >= 3 else B_ABOVE_MM

    # The simulator runs MuJoCo under /dsr01/mj; the real robot does not. Give ROS discovery a moment.
    sim = False
    for _ in range(30):
        if any(name.startswith(f'{NS}/mj/') for name, _ in node.get_topic_names_and_types()):
            sim = True
            break
        time.sleep(0.1)
    log.info(f'Mode: {"SIMULATION (contact computed from the sim brick)" if sim else "REAL ROBOT (measured force)"}')
    log.info(f'Current flange pose (x y z rx ry rz): {current_flange_posx(node)}')

    # 1) Above the brick with MoveIt.
    if not move_cup_to(node, start, 'B (above the brick)', TOOL_DIRECTION,
                       tool_roll_deg=TOOL_ROLL_DEG):
        rclpy.shutdown()
        return 1

    posx_cli = node.create_client(GetCurrentPosx, f'{NS}/aux_control/get_current_posx')
    force_cli = node.create_client(GetToolForce, f'{NS}/aux_control/get_tool_force')
    line_cli = node.create_client(MoveLine, f'{NS}/motion/move_line')
    stop_cli = node.create_client(MoveStop, f'{NS}/motion/move_stop')
    check_cli = node.create_client(CheckMotion, f'{NS}/motion/check_motion')
    for cli in (posx_cli, force_cli, line_cli, stop_cli, check_cli):
        if not cli.wait_for_service(timeout_sec=5.0):
            log.error(f'{cli.srv_name} not available. Is the robot driver running?')
            rclpy.shutdown()
            return 1

    def posx():
        res = call(node, posx_cli, GetCurrentPosx.Request(ref=DR_BASE))
        return list(res.task_pos_info[0].data[:6]) if res and res.success else None

    def force():
        res = call(node, force_cli, GetToolForce.Request(ref=DR_BASE))
        return list(res.tool_force[:3]) if res and res.success else None

    # MoveIt reports "arrived" while the controller may still be finishing the move.
    # Starting the next move before it is really still mixes the two moves.
    still = 0
    deadline = time.time() + 15.0
    while still < 3 and time.time() < deadline:
        state = call(node, check_cli, CheckMotion.Request())
        still = still + 1 if state and state.status == DR_STATE_IDLE else 0
        time.sleep(0.1)
    if still < 3:
        log.error('The robot did not come to rest after the MoveIt move')
        rclpy.shutdown()
        return 1

    # Force with the tool in free air; contact = a change from this.
    free_air = None
    if not sim:
        reads = [f for f in (force() for _ in range(10)) if f]
        if not reads:
            log.error('Cannot read the tool force')
            rclpy.shutdown()
            return 1
        free_air = [sum(f[i] for f in reads) / len(reads) for i in range(3)]
        log.info(f'Free-air tool force (N): {[round(v, 1) for v in free_air]}')

    # 2) Slowly straight down (relative move, async so we can watch while it moves).
    start_z = posx()[2]
    log.info(f'Going down at {DESCENT_SPEED_MM_S:.0f} mm/s (max {MAX_DESCENT_MM:.0f} mm) until contact...')
    down = MoveLine.Request(pos=[0.0, 0.0, -MAX_DESCENT_MM, 0.0, 0.0, 0.0],
                            vel=[DESCENT_SPEED_MM_S, 30.0], acc=[DESCENT_ACC_MM_S2, 60.0],
                            ref=DR_BASE, mode=DR_MV_MOD_REL, sync_type=ASYNC)
    res = call(node, line_cli, down)
    if not res or not res.success:
        log.error('The robot refused the downward move')
        rclpy.shutdown()
        return 1

    contact = None
    started = time.time()
    while time.time() - started < MAX_DESCENT_MM / DESCENT_SPEED_MM_S + 10.0:
        if sim:
            p = posx()
            if p:
                touching, box_bottom = sim_box_touches_brick(p)
                if touching:
                    contact = f'tool box bottom at z = {box_bottom:.1f} mm reached the brick top ({SIM_BRICK_TOP_MM:.0f} mm)'
        else:
            f = force()
            if f:
                extra = math.dist(f, free_air)
                if extra > FORCE_LIMIT_N:
                    contact = f'extra tool force {extra:.1f} N (> {FORCE_LIMIT_N:.0f} N), force (N) {[round(v, 1) for v in f]}'
        if contact:
            call(node, stop_cli, MoveStop.Request(stop_mode=DR_QSTOP))
            break
        state = call(node, check_cli, CheckMotion.Request())
        if state and state.status == DR_STATE_IDLE and time.time() - started > 0.5:
            break
        time.sleep(0.01)
    else:
        call(node, stop_cli, MoveStop.Request(stop_mode=DR_QSTOP))
        log.error('The downward move took too long; stopped it.')

    time.sleep(0.5)   # let the robot settle after the stop
    end = posx()
    went_down = start_z - end[2] if end else float('nan')
    if contact:
        log.info(f'CONTACT: {contact}')
        log.info(f'Stopped after {went_down:.1f} mm. Flange pose (x y z rx ry rz): {[round(v, 1) for v in end]}')
        log.info(f'Toggling the vacuum in {VACUUM_DELAY_S:g} s...')
        time.sleep(VACUUM_DELAY_S)
        vac = toggle_vacuum(node)
        if vac is None:
            log.error('Could not switch the vacuum (io/set_ctrl_box_digital_output failed)')
            rclpy.shutdown()
            return 1
        log.info(f'Vacuum {"ON" if vac else "OFF"}')
    else:
        log.warning(f'No contact within {MAX_DESCENT_MM:.0f} mm; went down {went_down:.1f} mm and stopped.')

    rclpy.shutdown()
    return 0 if contact else 1


if __name__ == '__main__':
    sys.exit(main())
