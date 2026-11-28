#!/usr/bin/env python3
"""Spawn the scene in Gazebo and mirror its world poses into MoveIt."""

import math
import sys
import threading
import time

import PyKDL
import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject, ObjectColor, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from ros_gz_interfaces.msg import Entity, WorldStatistics
from ros_gz_interfaces.srv import DeleteEntity, SpawnEntity
from shape_msgs.msg import SolidPrimitive
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage

import scene


WORLD = "warehouse"
NS = "/a200_0000"
ROBOT_MODEL = "a200_0000/robot"
MODEL_NAMES = (scene.TABLE_NAME, *scene.BRICK_NAMES)
POSE_TIMEOUT = 15.0
SERVICE_TIMEOUT = 20.0


def frame(transform):
    p = transform.translation
    q = transform.rotation
    return PyKDL.Frame(PyKDL.Rotation.Quaternion(q.x, q.y, q.z, q.w),
                       PyKDL.Vector(p.x, p.y, p.z))


def pose_in_base(robot, model):
    relative = frame(robot).Inverse() * frame(model)
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = relative.p[0], relative.p[1], relative.p[2]
    q = relative.M.GetQuaternion()
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = q
    return pose


def collision_object(name, pose, boxes):
    obj = CollisionObject()
    obj.header.frame_id = "base_link"
    obj.id = name
    obj.pose = pose
    obj.operation = CollisionObject.ADD
    for box in boxes:
        primitive = SolidPrimitive()
        primitive.type = SolidPrimitive.BOX
        primitive.dimensions = list(box.size)
        local = Pose()
        local.position.x, local.position.y, local.position.z = box.center
        local.orientation.w = 1.0
        obj.primitives.append(primitive)
        obj.primitive_poses.append(local)
    return obj


class SceneManager(Node):
    def __init__(self):
        super().__init__("pick_place_scene_manager")
        group = ReentrantCallbackGroup()
        self.create_subscription(TFMessage, f"/world/{WORLD}/pose/info", self.on_poses, 10,
                                 callback_group=group)
        self.create_subscription(WorldStatistics, f"/world/{WORLD}/stats", self.on_stats, 10,
                                 callback_group=group)
        self.spawn = self.create_client(SpawnEntity, f"/world/{WORLD}/create", callback_group=group)
        self.delete = self.create_client(DeleteEntity, f"/world/{WORLD}/remove", callback_group=group)
        self.apply = self.create_client(ApplyPlanningScene, f"{NS}/apply_planning_scene",
                                        callback_group=group)
        self.create_service(Trigger, f"{NS}/reset_pick_place_scene", self.on_reset,
                            callback_group=group)
        self.condition = threading.Condition()
        self.poses = {}
        self.pose_time = 0.0
        self.stats_time = 0.0
        self.paused = False
        self.scene_lock = threading.Lock()
        self.ready = False
        self.failure = None
        self.stop_event = threading.Event()

    def on_poses(self, message):
        names = {ROBOT_MODEL, *MODEL_NAMES}
        poses = {item.child_frame_id: item.transform for item in message.transforms
                 if item.child_frame_id in names}
        with self.condition:
            self.poses = poses
            self.pose_time = time.monotonic()
            self.condition.notify_all()

    def on_stats(self, message):
        with self.condition:
            self.paused = message.paused
            self.stats_time = time.monotonic()
            self.condition.notify_all()

    def call(self, client, request, label):
        done = threading.Event()
        future = client.call_async(request)
        future.add_done_callback(lambda _: done.set())
        if not done.wait(SERVICE_TIMEOUT):
            future.cancel()
            raise RuntimeError(f"{label} timed out")
        result = future.result()
        if result is None or not result.success:
            raise RuntimeError(f"{label} failed")
        return result

    def wait_for_poses(self, required, timeout=POSE_TIMEOUT, after=0.0):
        deadline = time.monotonic() + timeout
        with self.condition:
            while True:
                now = time.monotonic()
                paused = self.paused and now - self.stats_time < POSE_TIMEOUT
                if (self.pose_time > after and (paused or now - self.pose_time < POSE_TIMEOUT)
                        and all(name in self.poses for name in required)):
                    return dict(self.poses)
                remaining = deadline - now
                if remaining <= 0:
                    raise RuntimeError(f"timed out waiting for Gazebo poses: {', '.join(required)}")
                self.condition.wait(remaining)

    def reset(self):
        with self.scene_lock:
            poses = self.wait_for_poses((ROBOT_MODEL,))
            for name in MODEL_NAMES:
                if name in poses:
                    request = DeleteEntity.Request()
                    request.entity.name = name
                    request.entity.type = Entity.MODEL
                    self.call(self.delete, request, f"deleting {name}")
            models = [(scene.TABLE_NAME, scene.table_sdf(), scene.TABLE_ORIGIN, 0.0)]
            models.extend(
                (name, scene.brick_sdf(name, origin, yaw, color), origin, yaw)
                for name, origin, yaw, color in zip(
                    scene.BRICK_NAMES, scene.BRICK_ORIGINS, scene.BRICK_YAWS,
                    scene.BRICK_COLORS,
                )
            )
            for name, sdf, origin, yaw in models:
                request = SpawnEntity.Request()
                request.entity_factory.name = name
                request.entity_factory.sdf = sdf
                request.entity_factory.pose.position.x = origin[0]
                request.entity_factory.pose.position.y = origin[1]
                request.entity_factory.pose.position.z = origin[2]
                request.entity_factory.pose.orientation.z = math.sin(yaw / 2)
                request.entity_factory.pose.orientation.w = math.cos(yaw / 2)
                self.call(self.spawn, request, f"spawning {name}")
            self.synchronize(after=time.monotonic())

    def synchronize(self, after=0.0):
        poses = self.wait_for_poses((ROBOT_MODEL, *MODEL_NAMES), after=after)
        planning_scene = PlanningScene()
        planning_scene.is_diff = True
        planning_scene.robot_state.is_diff = True
        objects = [(scene.TABLE_NAME, scene.TABLE_BOXES, (0.55, 0.38, 0.22))]
        objects.extend(
            (name, (scene.BRICK_BOX,), tuple(float(c) for c in color.split()[:3]))
            for name, color in zip(scene.BRICK_NAMES, scene.BRICK_COLORS)
        )
        for name, boxes, rgb in objects:
            planning_scene.world.collision_objects.append(
                collision_object(name, pose_in_base(poses[ROBOT_MODEL], poses[name]), boxes))
            color = ObjectColor()
            color.id = name
            color.color.r, color.color.g, color.color.b = rgb
            color.color.a = 1.0
            planning_scene.object_colors.append(color)
        request = ApplyPlanningScene.Request()
        request.scene = planning_scene
        self.call(self.apply, request, "updating the MoveIt planning scene")

    def on_reset(self, _request, response):
        if not self.ready:
            response.success = False
            response.message = "scene is still starting"
            return response
        with self.condition:
            if self.paused and time.monotonic() - self.stats_time < POSE_TIMEOUT:
                response.success = False
                response.message = "unpause Gazebo before resetting the scene"
                return response
        try:
            self.reset()
        except RuntimeError as error:
            self.failure = str(error)
            self.get_logger().error(f"scene reset failed: {error}")
            response.success = False
            response.message = str(error)
        else:
            response.success = True
            response.message = "table and three bricks reset"
        return response

    def run(self):
        for client, label in ((self.spawn, "Gazebo create"), (self.delete, "Gazebo remove"),
                              (self.apply, "MoveIt apply_planning_scene")):
            if not client.wait_for_service(timeout_sec=120.0):
                raise RuntimeError(f"{label} service is unavailable")
        self.reset()
        self.ready = True
        self.get_logger().info("pick-and-place scene synchronized")
        while rclpy.ok() and self.failure is None and not self.stop_event.wait(0.25):
            with self.scene_lock:
                self.synchronize()
        if self.failure:
            raise RuntimeError(self.failure)


def main():
    rclpy.init()
    node = SceneManager()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin)
    thread.start()
    try:
        node.run()
    except RuntimeError as error:
        node.get_logger().error(str(error))
        return 1
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        thread.join()
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
