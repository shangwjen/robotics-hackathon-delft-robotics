#!/usr/bin/env python3
"""Detect known-height gray brick tops and publish table-aligned RViz markers."""

import math
import sys

import cv2
import numpy as np
import PyKDL
import rclpy
from cv_bridge import CvBridge, CvBridgeError
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Point
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray
from tf2_msgs.msg import TFMessage

import scene


WORLD = "warehouse"
ROBOT_MODEL = "a200_0000/robot"
NS = "/a200_0000"
TRACK_GATE = 0.10
TRACK_LIFETIME = 3.0
MIN_EDGE_SCALE = 0.65
MAX_EDGE_SCALE = 1.35
MAX_TF_SKEW = 1.0


def frame(transform):
    p = transform.translation
    q = transform.rotation
    return PyKDL.Frame(PyKDL.Rotation.Quaternion(q.x, q.y, q.z, q.w),
                       PyKDL.Vector(p.x, p.y, p.z))


def project_pixel(u, v, intrinsics, distortion, camera_to_table, height=scene.BRICK_HEIGHT):
    """Intersect an undistorted optical ray with the brick-top plane."""
    matrix = np.asarray(intrinsics, dtype=np.float64).reshape(3, 3)
    point = np.asarray([[[u, v]]], dtype=np.float64)
    undistorted = cv2.undistortPoints(point, matrix, distortion, P=matrix)[0, 0]
    ray = PyKDL.Vector(
        (undistorted[0] - matrix[0, 2]) / matrix[0, 0],
        (undistorted[1] - matrix[1, 2]) / matrix[1, 1],
        1.0,
    )
    direction = camera_to_table.M * ray
    origin = camera_to_table.p
    if abs(direction[2]) < 1e-5:
        return None
    distance = (height - origin[2]) / direction[2]
    if distance <= 0:
        return None
    return (origin[0] + distance * direction[0],
            origin[1] + distance * direction[1])


def gray_brick_quads(image, min_value=35, max_value=215):
    """Return convex quadrilateral contours likely to be gray brick top faces."""
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, np.array((0, 0, min_value)), np.array((180, 75, max_value)))
    kernel = np.ones((3, 3), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    quads = []
    for contour in contours:
        if cv2.contourArea(contour) < 100:
            continue
        perimeter = cv2.arcLength(contour, True)
        polygon = cv2.approxPolyDP(contour, 0.025 * perimeter, True)
        if len(polygon) == 4 and cv2.isContourConvex(polygon):
            quads.append(polygon.reshape(4, 2))
    return quads


def fit_brick(pixels, intrinsics, distortion, camera_to_table):
    corners = [
        project_pixel(float(point[0]), float(point[1]), intrinsics, distortion,
                      camera_to_table)
        for point in pixels
    ]
    if any(point is None for point in corners):
        return None
    if any(abs(x) > 0.75 or abs(y) > 0.50 for x, y in corners):
        return None
    edges = [
        math.hypot(corners[(i + 1) % 4][0] - corners[i][0],
                   corners[(i + 1) % 4][1] - corners[i][1])
        for i in range(4)
    ]
    pair_lengths = ((edges[0] + edges[2]) / 2, (edges[1] + edges[3]) / 2)
    short, long = sorted(pair_lengths)
    if not (MIN_EDGE_SCALE * scene.BRICK_BOX.size[1] <= short
            <= MAX_EDGE_SCALE * scene.BRICK_BOX.size[1]):
        return None
    if not (MIN_EDGE_SCALE * scene.BRICK_BOX.size[0] <= long
            <= MAX_EDGE_SCALE * scene.BRICK_BOX.size[0]):
        return None
    long_edge = 0 if pair_lengths[0] >= pair_lengths[1] else 1
    p0, p1 = corners[long_edge], corners[(long_edge + 1) % 4]
    yaw = math.atan2(p1[1] - p0[1], p1[0] - p0[0]) % math.pi
    return (sum(point[0] for point in corners) / 4,
            sum(point[1] for point in corners) / 4, yaw, corners)


class WristCameraDetector(Node):
    def __init__(self):
        super().__init__("wrist_camera_brick_detector")
        self.bridge = CvBridge()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.camera_info = None
        self.world_poses = {}
        self.last_pose_time = 0.0
        self.tracks = {}
        self.next_track_id = 1
        self.create_subscription(
            Image, f"{NS}/wrist_camera/image_raw", self.on_image, qos_profile_sensor_data
        )
        self.create_subscription(
            CameraInfo, f"{NS}/wrist_camera/camera_info", self.on_camera_info,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            TFMessage, f"/world/{WORLD}/pose/info", self.on_poses, 10
        )
        self.publisher = self.create_publisher(
            MarkerArray, f"{NS}/brick_markers", 10
        )

    def on_camera_info(self, message):
        self.camera_info = message

    def on_poses(self, message):
        required = {ROBOT_MODEL, scene.TABLE_NAME}
        poses = {
            item.child_frame_id: item.transform
            for item in message.transforms
            if item.child_frame_id in required
        }
        if required.issubset(poses):
            self.world_poses = poses
            self.last_pose_time = self.get_clock().now().nanoseconds / 1e9

    def camera_transform(self, stamp, camera_frame):
        target = "base_link"
        source = camera_frame or "arm_0_wrist_camera_optical_frame"
        try:
            return self.tf_buffer.lookup_transform(
                target, source, rclpy.time.Time.from_msg(stamp),
                timeout=Duration(seconds=0.1),
            )
        except TransformException as exact_error:
            latest = self.tf_buffer.lookup_transform(
                target, source, rclpy.time.Time(),
                timeout=Duration(seconds=0.1),
            )
            image_time = stamp.sec + stamp.nanosec / 1e9
            tf_stamp = latest.header.stamp
            tf_time = tf_stamp.sec + tf_stamp.nanosec / 1e9
            skew = abs(image_time - tf_time)
            if skew > MAX_TF_SKEW:
                raise TransformException(
                    f"timestamped transform unavailable and latest TF differs by "
                    f"{skew:.3f}s (limit {MAX_TF_SKEW:.2f}s): {exact_error}"
                ) from exact_error
            self.get_logger().debug(
                f"using nearest buffered camera TF ({skew:.3f}s from image timestamp)"
            )
            return latest

    def associate(self, candidates, timestamp):
        unused = set(self.tracks)
        detected = []
        for candidate in candidates:
            x, y, yaw, corners = candidate
            nearest = None
            nearest_distance = TRACK_GATE
            for track_id in unused:
                track = self.tracks[track_id]
                distance = math.hypot(x - track[0], y - track[1])
                if distance < nearest_distance:
                    nearest, nearest_distance = track_id, distance
            if nearest is None:
                nearest = self.next_track_id
                self.next_track_id += 1
            else:
                unused.remove(nearest)
            self.tracks[nearest] = (x, y, yaw, timestamp)
            detected.append((nearest, x, y, yaw, corners))
        self.tracks = {
            track_id: track for track_id, track in self.tracks.items()
            if timestamp - track[3] <= TRACK_LIFETIME
        }
        return detected

    def on_image(self, message):
        if self.camera_info is None or not self.world_poses:
            return
        now = self.get_clock().now().nanoseconds / 1e9
        if now - self.last_pose_time > 1.0:
            self.get_logger().warning("discarding image: Gazebo world poses are stale")
            return
        image_frame = message.header.frame_id
        info_frame = self.camera_info.header.frame_id
        if image_frame and info_frame and image_frame != info_frame:
            self.get_logger().error(
                f"discarding image: image frame {image_frame!r} does not match "
                f"camera-info frame {info_frame!r}"
            )
            return
        try:
            camera_to_base_msg = self.camera_transform(
                message.header.stamp, image_frame or info_frame
            )
        except TransformException as error:
            self.get_logger().warning(f"discarding image: camera TF unavailable: {error}")
            return

        base_world = frame(self.world_poses[ROBOT_MODEL])
        table_model_world = frame(self.world_poses[scene.TABLE_NAME])
        table_top_world = table_model_world * PyKDL.Frame(
            PyKDL.Rotation.Identity(), PyKDL.Vector(0, 0, scene.TABLETOP_Z)
        )
        camera_to_table = (
            table_top_world.Inverse() * base_world * frame(camera_to_base_msg.transform)
        )
        try:
            image = self.bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")
        except CvBridgeError as error:
            self.get_logger().error(f"cannot decode wrist camera image: {error}")
            return
        distortion = np.asarray(self.camera_info.d, dtype=np.float64)
        candidates = []
        for quad in gray_brick_quads(image):
            brick = fit_brick(quad, self.camera_info.k, distortion, camera_to_table)
            if brick is not None:
                candidates.append(brick)
        stamp = message.header.stamp.sec + message.header.stamp.nanosec / 1e9
        detections = self.associate(candidates, stamp)
        table_to_base = base_world.Inverse() * table_top_world
        self.publish_markers(detections, table_to_base, message.header.stamp)

    def publish_markers(self, detections, table_to_base, stamp):
        output = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        output.markers.append(clear)
        for track_id, x, y, yaw, corners in detections:
            color = Marker()
            color.header.frame_id = "base_link"
            color.header.stamp = stamp
            color.ns = "brick_footprints"
            color.id = track_id
            color.type = Marker.LINE_STRIP
            color.action = Marker.ADD
            color.pose.orientation.w = 1.0
            color.scale.x = 0.008
            color.color.r, color.color.g, color.color.b, color.color.a = 0.1, 0.9, 0.2, 1.0
            for px, py in (*corners, corners[0]):
                point = table_to_base * PyKDL.Vector(px, py, 0.005)
                color.points.append(self.point(point))
            output.markers.append(color)

            label = Marker()
            label.header = color.header
            label.ns = "brick_labels"
            label.id = track_id
            label.type = Marker.TEXT_VIEW_FACING
            label.action = Marker.ADD
            label.pose.position = self.position(
                table_to_base * PyKDL.Vector(x, y, scene.BRICK_HEIGHT + 0.025)
            )
            label.pose.orientation.w = 1.0
            label.scale.z = 0.045
            label.color.r, label.color.g, label.color.b, label.color.a = 1.0, 1.0, 1.0, 1.0
            label.text = f"brick_{track_id}"
            output.markers.append(label)
        self.publisher.publish(output)

    @staticmethod
    def point(vector):
        return Point(x=vector[0], y=vector[1], z=vector[2])

    @staticmethod
    def position(vector):
        return WristCameraDetector.point(vector)


def main():
    rclpy.init()
    node = WristCameraDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
