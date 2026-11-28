#!/usr/bin/env python3
"""Simulation only: mirrors the robot controller's suction output into MuJoCo.

Reads the digital output (from Doosan's virtual controller) that drives the vacuum valve
and publishes it as std_msgs/Bool on /dsr01/suction/command for the SuctionPlugin.
Your robot program just calls set_digital_output(...) as it would on the real robot.
"""
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool
from dsr_msgs2.srv import GetCtrlBoxDigitalOutput, GetToolDigitalOutput


class IoSuctionBridge(Node):
    def __init__(self):
        super().__init__('io_suction_bridge')
        self.io_type = self.declare_parameter('io_type', 'ctrl_box').value
        self.io_index = int(self.declare_parameter('io_index', 12).value)
        self.on_value = int(self.declare_parameter('vacuum_on_value', 1).value)
        ns = self.declare_parameter('robot_ns', 'dsr01').value
        if self.io_type == 'flange':
            self.cli = self.create_client(GetToolDigitalOutput, f'/{ns}/io/get_tool_digital_output')
            self.req = GetToolDigitalOutput.Request()
        else:
            self.cli = self.create_client(GetCtrlBoxDigitalOutput, f'/{ns}/io/get_ctrl_box_digital_output')
            self.req = GetCtrlBoxDigitalOutput.Request()
        self.req.index = self.io_index
        self.pub = self.create_publisher(Bool, f'/{ns}/suction/command', 10)
        self.state = False
        self.pending = None
        self.create_timer(0.05, self.poll)
        self.get_logger().info(f'Watching {self.io_type} digital output {self.io_index} for the vacuum valve')

    def poll(self):
        if self.pending is not None and not self.pending.done():
            return
        if self.pending is not None:
            res = self.pending.result()
            self.pending = None
            if res is not None and res.success:
                on = int(res.value) == self.on_value
                # Publish only on changes: Doosan's emulator (3.0.1) doesn't report outputs back,
                # so the task program also publishes on this topic and must not be overwritten.
                if on != self.state:
                    self.get_logger().info(f'Vacuum {"ON" if on else "OFF"}')
                    self.pub.publish(Bool(data=on))
                self.state = on
        if self.cli.service_is_ready():
            self.pending = self.cli.call_async(self.req)


def main():
    rclpy.init()
    node = IoSuctionBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
