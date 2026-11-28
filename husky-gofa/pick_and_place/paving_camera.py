#!/usr/bin/env python3
"""Publish camera observations in the layout frame, in Gazebo or on the robot."""

import json
import os
from collections import deque

import numpy as np
import rclpy
from cv_bridge import CvBridge, CvBridgeError
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener

from layout import DEFAULT_LAYOUT, Layout
from paving_perception import observe
from wrist_camera_detector import frame


class PavingCamera(Node):
    def __init__(self):
        super().__init__("paving_camera")
        self.layout = Layout(os.environ.get("BRICK_LAYOUT", DEFAULT_LAYOUT))
        self.bridge = CvBridge()
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.calibration = None
        self.pending = deque(maxlen=8)
        self.ready = not self.declare_parameter("wait_for_sim_scene", False).value
        if not self.ready:
            self.create_subscription(Bool, "paving_scene_ready", self.on_ready,
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(CameraInfo, "wrist_camera/camera_info", self.on_calibration,
                                 qos_profile_sensor_data)
        self.create_subscription(Image, "wrist_camera/image_raw", self.on_image,
                                 qos_profile_sensor_data)
        self.publisher = self.create_publisher(String, "brick_observations", 1)
        self.create_timer(.10, self.process)

    def on_ready(self, message):
        self.ready = message.data
        self.pending.clear()

    def on_calibration(self, message):
        self.calibration = message

    def on_image(self, message):
        if self.ready:
            self.pending.append(message)

    def next_frame(self, info):
        now = self.get_clock().now()
        while self.pending:
            oldest = Time.from_msg(self.pending[0].header.stamp, clock_type=now.clock_type)
            if oldest.nanoseconds and now.nanoseconds - oldest.nanoseconds <= 800_000_000:
                break
            self.pending.popleft()

        # Camera and TF travel on different topics. Retain a newer frame while
        # processing the newest older frame for which the exact TF is available.
        for index in range(len(self.pending) - 1, -1, -1):
            image = self.pending[index]
            stamp = Time.from_msg(image.header.stamp, clock_type=now.clock_type)
            if not 0 <= now.nanoseconds - stamp.nanoseconds <= 800_000_000 or not stamp.nanoseconds:
                continue
            source = image.header.frame_id or info.header.frame_id
            if (not source or (info.header.frame_id and source != info.header.frame_id)
                    or (image.width, image.height) != (info.width, info.height)):
                continue
            try:
                transform = self.buffer.lookup_transform(self.layout.frame_id, source, stamp)
            except TransformException:
                continue
            for _ in range(index + 1):
                self.pending.popleft()
            return image, stamp, transform
        return None

    def process(self):
        info = self.calibration
        if info is None or not self.pending or info.k[0] <= 0 or info.k[4] <= 0:
            return
        sample = self.next_frame(info)
        if sample is None:
            return
        image, stamp, transform = sample
        try:
            pixels = self.bridge.imgmsg_to_cv2(image, desired_encoding="bgr8")
        except CvBridgeError as error:
            self.get_logger().warning(str(error))
            return
        evidence = observe(pixels, frame(transform.transform), info.k,
                           np.asarray(info.d, dtype=np.float64), self.layout)
        evidence.update(layout_revision=self.layout.revision, frame_id=self.layout.frame_id,
                        stamp_ns=stamp.nanoseconds)
        self.publisher.publish(String(data=json.dumps(evidence, allow_nan=False)))


def main():
    rclpy.init()
    node = PavingCamera()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
