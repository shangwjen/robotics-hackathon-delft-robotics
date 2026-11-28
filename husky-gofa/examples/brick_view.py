#!/usr/bin/env python3
"""Switch the Gazebo and RViz brick view from a ROS 2 script."""

import argparse
import time

import rclpy
from std_srvs.srv import SetBool


def set_brick_view(node, mode, *, timeout=45.0, namespace="/a200_0000"):
    """Set the view from the main loop of a script that owns its ROS node."""
    if mode not in ("planned", "performed"):
        raise ValueError("mode must be 'planned' or 'performed'")
    deadline = time.monotonic() + timeout
    client = node.create_client(SetBool, f"{namespace.rstrip('/')}/set_brick_view_planned")
    try:
        if not client.wait_for_service(timeout_sec=max(0.0, deadline - time.monotonic())):
            raise RuntimeError("the paving simulation's brick-view service is unavailable")
        pending = client.call_async(SetBool.Request(data=mode == "planned"))
        rclpy.spin_until_future_complete(node, pending, timeout_sec=max(0.0, deadline - time.monotonic()))
        if not pending.done():
            pending.cancel()
            raise RuntimeError("the brick-view service did not respond")
        response = pending.result()
        if response is None or not response.success:
            raise RuntimeError(response.message if response else "the brick-view switch failed")
        return response.message
    finally:
        node.destroy_client(client)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("planned", "performed"))
    args = parser.parse_args()
    rclpy.init(args=[])
    node = rclpy.create_node("brick_view_example")
    try:
        node.get_logger().info(set_brick_view(node, args.mode))
    except RuntimeError as error:
        node.get_logger().error(str(error))
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
