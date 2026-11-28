#!/usr/bin/env python3
"""Spawn the scene in Gazebo and mirror its world poses into MoveIt."""

import math
import os
import sys
import threading
import time

import PyKDL
import rclpy
from geometry_msgs.msg import Pose, TransformStamped
from moveit_msgs.msg import CollisionObject, ObjectColor, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from ros_gz_interfaces.msg import Entity, WorldStatistics
from ros_gz_interfaces.srv import DeleteEntity, SpawnEntity
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Bool
from std_srvs.srv import SetBool, Trigger
from tf2_msgs.msg import TFMessage
from tf2_ros import TransformBroadcaster

import scene
from layout import BED_NAME, Layout
from paving_scene import PLAN_PREVIEW, Model, models_for_layout, plan_preview_sdf


WORLD = os.environ.get("GAZEBO_WORLD", "warehouse")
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
    def __init__(self, layout=None, scenario=None):
        super().__init__("pick_place_scene_manager")
        self.layout = layout
        operator_group = MutuallyExclusiveCallbackGroup()
        if layout is None:
            self.models = [Model(scene.TABLE_NAME, scene.TABLE_ORIGIN, scene.TABLE_BOXES,
                                 "0.55 0.38 0.22 1")]
            self.models.extend(Model(name, origin, (scene.BRICK_BOX,), color, yaw, dynamic=True)
                               for name, origin, yaw, color in zip(
                                   scene.BRICK_NAMES, scene.BRICK_ORIGINS,
                                   scene.BRICK_YAWS, scene.BRICK_COLORS))
        else:
            self.models = models_for_layout(layout, scenario)
            self.layout_tf = TransformBroadcaster(self)
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.survey_ready = self.create_publisher(Bool, f"{NS}/paving_scene_ready", latched)
            self.brick_view = self.create_publisher(Bool, f"{NS}/brick_view_planned", latched)
            self.brick_view.publish(Bool(data=False))
            self.create_service(SetBool, f"{NS}/set_brick_view_planned", self.on_view,
                                callback_group=operator_group)
        self.model_names = tuple(model.name for model in self.models)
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
                            callback_group=operator_group)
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
        names = {ROBOT_MODEL, *self.model_names}
        if self.layout is not None:
            names.add(PLAN_PREVIEW)
        stamped = {item.child_frame_id: item for item in message.transforms
                   if item.child_frame_id in names}
        poses = {name: item.transform for name, item in stamped.items()}
        with self.condition:
            self.poses = poses
            self.pose_time = time.monotonic()
            self.condition.notify_all()
        if self.layout is not None and {BED_NAME, ROBOT_MODEL}.issubset(poses):
            pose = pose_in_base(poses[ROBOT_MODEL], poses[BED_NAME])
            transform = TransformStamped()
            transform.header.stamp = stamped[ROBOT_MODEL].header.stamp
            if not (transform.header.stamp.sec or transform.header.stamp.nanosec):
                transform.header.stamp = self.get_clock().now().to_msg()
            transform.header.frame_id = "base_link"
            transform.child_frame_id = self.layout.frame_id
            transform.transform.translation.x = pose.position.x
            transform.transform.translation.y = pose.position.y
            transform.transform.translation.z = pose.position.z
            transform.transform.rotation = pose.orientation
            self.layout_tf.sendTransform(transform)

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

    def wait_for_poses(self, required, timeout=POSE_TIMEOUT, after=0.0, absent=()):
        deadline = time.monotonic() + timeout
        with self.condition:
            while True:
                now = time.monotonic()
                paused = self.paused and now - self.stats_time < POSE_TIMEOUT
                if (self.pose_time > after and (paused or now - self.pose_time < POSE_TIMEOUT)
                        and all(name in self.poses for name in required)
                        and all(name not in self.poses for name in absent)):
                    return dict(self.poses)
                remaining = deadline - now
                if remaining <= 0:
                    raise RuntimeError(f"timed out waiting for Gazebo scene: present {required}, absent {absent}")
                self.condition.wait(remaining)

    def reset(self):
        with self.scene_lock:
            if self.layout is not None:
                self.survey_ready.publish(Bool(data=False))
            poses = self.wait_for_poses((ROBOT_MODEL,))
            previous = tuple(name for name in reversed(self.model_names) if name in poses)
            if previous:
                before = time.monotonic()
                for name in previous:
                    request = DeleteEntity.Request()
                    request.entity.name = name
                    request.entity.type = Entity.MODEL
                    self.call(self.delete, request, f"deleting {name}")
                self.wait_for_poses((ROBOT_MODEL,), after=before, absent=previous)
            for model in self.models:
                request = SpawnEntity.Request()
                request.entity_factory.name = model.name
                request.entity_factory.sdf = model.sdf()
                position = request.entity_factory.pose.position
                position.x, position.y, position.z = model.origin
                request.entity_factory.pose.orientation.z = math.sin(model.yaw / 2)
                request.entity_factory.pose.orientation.w = math.cos(model.yaw / 2)
                self.call(self.spawn, request, f"spawning {model.name}")
            self.synchronize(after=time.monotonic())
            if self.layout is not None:
                self.survey_ready.publish(Bool(data=True))

    def synchronize(self, after=0.0):
        poses = self.wait_for_poses((ROBOT_MODEL, *self.model_names), after=after)
        planning_scene = PlanningScene()
        planning_scene.is_diff = True
        planning_scene.robot_state.is_diff = True
        for model in self.models:
            planning_scene.world.collision_objects.append(
                collision_object(model.name, pose_in_base(poses[ROBOT_MODEL], poses[model.name]),
                                 model.boxes))
            color = ObjectColor()
            color.id = model.name
            color.color.r, color.color.g, color.color.b = map(float, model.color.split()[:3])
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
            response.message = "pick-and-place scene reset"
        return response

    def on_view(self, request, response):
        if not self.ready:
            response.message = "scene is still starting"
            return response
        try:
            with self.scene_lock:
                poses = self.wait_for_poses((ROBOT_MODEL,))
                if request.data != (PLAN_PREVIEW in poses):
                    with self.condition:
                        if self.paused and time.monotonic() - self.stats_time < POSE_TIMEOUT:
                            response.message = "unpause Gazebo before switching the brick view"
                            return response
                    before = time.monotonic()
                    if request.data:
                        spawn = SpawnEntity.Request()
                        spawn.entity_factory.name = PLAN_PREVIEW
                        spawn.entity_factory.sdf = plan_preview_sdf(self.layout)
                        position = spawn.entity_factory.pose.position
                        position.x, position.y, position.z = self.layout.origin
                        spawn.entity_factory.pose.orientation.w = 1.0
                        self.call(self.spawn, spawn, "showing the paving plan")
                        self.wait_for_poses((ROBOT_MODEL, PLAN_PREVIEW), after=before)
                    else:
                        remove = DeleteEntity.Request()
                        remove.entity.name = PLAN_PREVIEW
                        remove.entity.type = Entity.MODEL
                        self.call(self.delete, remove, "hiding the paving plan")
                        self.wait_for_poses((ROBOT_MODEL,), after=before, absent=(PLAN_PREVIEW,))
                self.brick_view.publish(Bool(data=request.data))
        except RuntimeError as error:
            response.message = str(error)
            return response
        response.success = True
        response.message = "as-planned" if request.data else "as-performed"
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
    layout_path = os.environ.get("BRICK_LAYOUT")
    layout = Layout(layout_path) if layout_path else None
    node = SceneManager(layout, os.environ.get("BRICK_SCENARIO") or None)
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
