#!/usr/bin/env python3
"""Pick up a brick with the suction cup and drop it on the drop table.

Runs unchanged in the simulator (Doosan virtual controller + MuJoCo) and on the real M1013.
All positions and speeds come from config/brick_task.yaml.

    ros2 run m1013_brick brick_pick_drop.py --ros-args --params-file <brick_task.yaml>
"""
import sys
import rclpy
from std_msgs.msg import Bool

ROBOT_ID = "dsr01"
ROBOT_MODEL = "m1013"

import DR_init  # noqa: E402  (Doosan's API must be configured before DSR_ROBOT2 is imported)
DR_init.__dsr__id = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL

PARAMS = {
    'io_type': 'ctrl_box', 'io_index': 12, 'vacuum_on_value': 1,
    'tool_length_mm': 150.0, 'brick_height_mm': 80.0,
    'pick_xy_mm': [550.0, -350.0], 'pick_surface_z_mm': 300.0,
    'drop_xy_mm': [550.0, 350.0], 'drop_surface_z_mm': 300.0,
    'release_gap_mm': 20.0, 'approach_mm': 100.0, 'travel_z_mm': 600.0,
    'home_joints_deg': [0.0, 0.0, 90.0, 0.0, 90.0, 0.0], 'tool_yaw_deg': 0.0,
    'speed_scale': 1.0, 'joint_vel_deg_s': 60.0, 'joint_acc_deg_s2': 60.0,
    'linear_vel_mm_s': 250.0, 'linear_acc_mm_s2': 250.0,
    'vacuum_settle_s': 0.6, 'cycles': 1,
}


def main():
    rclpy.init(args=sys.argv)
    node = rclpy.create_node('brick_pick_drop', namespace=ROBOT_ID)
    DR_init.__dsr__node = node
    p = {k: node.declare_parameter(k, v).value for k, v in PARAMS.items()}
    log = node.get_logger()
    # Simulator only: Doosan's emulator doesn't report digital outputs back, so the MuJoCo
    # suction plugin listens to this topic too. Nothing subscribes to it on the real robot.
    suction_pub = node.create_publisher(Bool, f'/{ROBOT_ID}/suction/command', 10)

    from DSR_ROBOT2 import (movej, movel, posj, posx, set_velx, set_accx, set_robot_mode,
                            set_digital_output, set_tool_digital_output, wait,
                            ROBOT_MODE_AUTONOMOUS)

    s = max(0.01, min(1.0, float(p['speed_scale'])))
    jv, ja = p['joint_vel_deg_s'] * s, p['joint_acc_deg_s2'] * s
    lv, la = p['linear_vel_mm_s'] * s, p['linear_acc_mm_s2'] * s

    def vacuum(on):
        val = int(p['vacuum_on_value']) if on else 1 - int(p['vacuum_on_value'])
        if p['io_type'] == 'flange':
            set_tool_digital_output(int(p['io_index']), val)
        else:
            set_digital_output(int(p['io_index']), val)
        suction_pub.publish(Bool(data=bool(on)))
        log.info(f"Vacuum {'ON' if on else 'OFF'} ({p['io_type']} output {p['io_index']} = {val})")
        wait(p['vacuum_settle_s'])

    def flange_pose(xy, cup_z):
        # posx is the FLANGE pose (no TCP set): the cup is tool_length below the flange, pointing down.
        return posx(xy[0], xy[1], cup_z + p['tool_length_mm'], p['tool_yaw_deg'], 180.0, 0.0)

    def line(xy, cup_z, what):
        log.info(f"{what}: cup at x={xy[0]:.0f} y={xy[1]:.0f} z={cup_z:.0f} mm")
        movel(flange_pose(xy, cup_z), vel=lv, acc=la)

    pick_z = p['pick_surface_z_mm'] + p['brick_height_mm']                         # top of the brick
    release_z = p['drop_surface_z_mm'] + p['brick_height_mm'] + p['release_gap_mm']
    travel_z = max(p['travel_z_mm'], pick_z + p['approach_mm'], release_z + p['approach_mm'])

    set_robot_mode(ROBOT_MODE_AUTONOMOUS)
    set_velx(lv, 60.0 * s)
    set_accx(la, 60.0 * s)
    vacuum(False)

    home = posj(*p['home_joints_deg'])
    log.info("Moving to home")
    movej(home, vel=jv, acc=ja)

    for cycle in range(int(p['cycles'])):
        log.info(f"--- Cycle {cycle + 1} ---")
        line(p['pick_xy_mm'], travel_z, "Above pick")
        line(p['pick_xy_mm'], pick_z + p['approach_mm'], "Approach pick")
        line(p['pick_xy_mm'], pick_z, "Touch brick")
        vacuum(True)
        line(p['pick_xy_mm'], pick_z + p['approach_mm'], "Lift")
        line(p['pick_xy_mm'], travel_z, "Up to travel height")
        line(p['drop_xy_mm'], travel_z, "Above drop")
        line(p['drop_xy_mm'], release_z, "Lower to release height")
        vacuum(False)
        line(p['drop_xy_mm'], release_z + p['approach_mm'], "Retreat")

    log.info("Back to home")
    movej(home, vel=jv, acc=ja)
    log.info("Done")
    rclpy.shutdown()


if __name__ == '__main__':
    main()
