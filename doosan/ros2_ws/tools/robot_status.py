#!/usr/bin/env python3
"""Plain-language live view of the simulated robot. Used by `./run.sh status` and `./run.sh watch`.

Prints whether the driver is up, the six joint angles in degrees, whether the arm is moving,
and the gripper opening. With --watch it refreshes every second until Ctrl+C.
"""
import math
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


class Status(Node):
    def __init__(self):
        super().__init__('robot_status_viewer')
        self.arm = None
        self.arm_time = 0.0
        self.sim = None
        self.create_subscription(JointState, '/dsr01/joint_states', self.on_arm, 10)
        self.create_subscription(JointState, '/dsr01/mj/joint_states', self.on_sim, 10)

    def on_arm(self, msg):
        self.arm = dict(zip(msg.name, msg.position))
        self.arm_time = time.time()

    def on_sim(self, msg):
        self.sim = dict(zip(msg.name, msg.position))


def collect(node, seconds):
    end = time.time() + seconds
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)


def render(node, previous):
    lines = []
    if node.arm is None:
        lines.append('Driver:   NOT RUNNING (no /dsr01/joint_states). Start it with ./run.sh sim')
        return lines, previous
    age = time.time() - node.arm_time
    lines.append('Driver:   running' + ('' if age < 2 else f' (no new data for {age:.0f} s)'))
    joints = [node.arm.get(f'joint_{i}', float('nan')) for i in range(1, 7)]
    degrees = [math.degrees(j) for j in joints]
    moving = previous is not None and max(abs(a - b) for a, b in zip(degrees, previous)) > 0.05
    lines.append('Arm:      ' + ('MOVING' if moving else 'still'))
    lines.append('Joints:   ' + '  '.join(f'J{i + 1} {d:7.1f}°' for i, d in enumerate(degrees)))
    if node.sim:
        grip = next((v for k, v in node.sim.items() if 'knuckle' in k or 'driver' in k), None)
        if grip is not None:
            # 2F-85 knuckle: about 0 = open, about 0.8 = closed
            pct = max(0.0, min(100.0, grip / 0.8 * 100.0))
            lines.append(f'Gripper:  {"closed" if pct > 50 else "open"} ({pct:.0f}% closed)')
        lines.append('MuJoCo:   running (physics view follows the arm)')
    else:
        lines.append('MuJoCo:   no data yet')
    return lines, degrees


def main():
    watch = '--watch' in sys.argv
    rclpy.init()
    node = Status()
    collect(node, 1.5)
    # Take a first sample so the first printout can already tell moving from still.
    _, previous = render(node, None)
    collect(node, 1.0)
    try:
        while True:
            lines, previous = render(node, previous)
            if watch:
                sys.stdout.write('\033[2J\033[H')
                print('M1013 live status  (Ctrl+C to quit)\n')
            print('\n'.join(lines))
            if not watch:
                break
            collect(node, 1.0)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
