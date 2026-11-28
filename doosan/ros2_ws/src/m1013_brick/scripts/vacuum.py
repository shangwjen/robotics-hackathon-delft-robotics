"""Vacuum (suction) control, the same way the control panel's Vacuum ON/OFF buttons do it.

  * sets control box digital output IO_INDEX (drives the vacuum valve on the real robot)
  * publishes std_msgs/Bool on /dsr01/suction/command (the MuJoCo suction plugin in the
    simulator; Doosan's emulator does not report outputs back, so io_suction_bridge.py
    cannot pass the change on). Nothing listens to that topic on the real robot.

Keep IO_INDEX / ON_VALUE in sync with config/brick_task.yaml.
"""
import time

import rclpy
from std_msgs.msg import Bool
from dsr_msgs2.srv import GetCtrlBoxDigitalOutput, SetCtrlBoxDigitalOutput

from robot_config import NS

IO_INDEX = 12
ON_VALUE = 1


def _call(node, srv_type, name, req, timeout=2.0):
    cli = node.create_client(srv_type, f'{NS}/{name}')
    try:
        if not cli.wait_for_service(timeout_sec=timeout):
            return None
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=timeout)
        res = fut.result() if fut.done() else None
        return res if res is not None and res.success else None
    finally:
        node.destroy_client(cli)


def get_vacuum(node):
    """True / False as read from the controller output, or None if it cannot be read.
    (The emulator always reports the output as off.)"""
    res = _call(node, GetCtrlBoxDigitalOutput, 'io/get_ctrl_box_digital_output',
                GetCtrlBoxDigitalOutput.Request(index=IO_INDEX))
    return None if res is None else int(res.value) == ON_VALUE


def set_vacuum(node, on):
    """Switch the vacuum on or off. Returns True if the controller accepted it."""
    val = ON_VALUE if on else 1 - ON_VALUE
    ok = _call(node, SetCtrlBoxDigitalOutput, 'io/set_ctrl_box_digital_output',
               SetCtrlBoxDigitalOutput.Request(index=IO_INDEX, value=val)) is not None
    if ok:
        pub = node.create_publisher(Bool, f'{NS}/suction/command', 10)
        # A brand-new publisher needs a moment to be discovered, or the message is lost.
        deadline = time.time() + 1.0
        while pub.get_subscription_count() == 0 and time.time() < deadline:
            time.sleep(0.05)
        pub.publish(Bool(data=bool(on)))
        time.sleep(0.1)
        node.destroy_publisher(pub)
    return ok


def toggle_vacuum(node):
    """Flip the vacuum. Returns the new state (True = ON), or None if switching failed."""
    new = not bool(get_vacuum(node))
    return new if set_vacuum(node, new) else None
