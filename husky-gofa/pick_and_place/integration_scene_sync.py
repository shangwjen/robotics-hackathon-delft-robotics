"""Integration test: run against an isolated Gazebo world and ROS domain."""

import math
import os
import subprocess
import threading
import time
import unittest

import rclpy
from moveit_msgs.srv import ApplyPlanningScene
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage

import scene
import scene_manager
from scene_manager import MODEL_NAMES, SceneManager


class SceneSyncTest(unittest.TestCase):
    def setUp(self):
        rclpy.init()
        self.manager = SceneManager()
        self.probe = Node("pick_place_test")
        self.last_scene = None
        self.last_poses = None
        self.error = None
        self.probe.create_service(ApplyPlanningScene, "/a200_0000/apply_planning_scene",
                                  self.apply_scene)
        self.vacuum_result = self.probe.create_publisher(String, "/a200_0000/vacuum/sim_result", 10)
        self.probe.create_subscription(String, "/a200_0000/vacuum/sim_command",
                                       self.vacuum_command, 10)
        self.probe.create_subscription(TFMessage, "/world/warehouse/pose/info", self.poses, 10)
        self.reset = self.probe.create_client(Trigger, "/a200_0000/reset_pick_place_scene")
        self.executor = MultiThreadedExecutor(num_threads=6)
        self.executor.add_node(self.manager)
        self.executor.add_node(self.probe)
        self.executor_thread = threading.Thread(target=self.executor.spin)
        self.executor_thread.start()
        self.manager_thread = threading.Thread(target=self.run_manager)
        self.manager_thread.start()

    def tearDown(self):
        self.manager.stop_event.set()
        self.manager_thread.join(timeout=25)
        self.executor.shutdown()
        self.executor_thread.join()
        self.manager.destroy_node()
        self.probe.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        self.assertFalse(self.manager_thread.is_alive())
        if self.error:
            raise self.error

    def run_manager(self):
        try:
            self.manager.run()
        except RuntimeError as error:
            self.error = error

    def apply_scene(self, request, response):
        self.last_scene = request.scene
        response.success = True
        return response

    def vacuum_command(self, message):
        request_id, action = message.data.split()
        if action == "query":
            response = String()
            response.data = f"{request_id} query off -"
            self.vacuum_result.publish(response)

    def poses(self, message):
        self.last_poses = message.transforms

    def wait_for(self, predicate, timeout=30):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if self.error:
                raise self.error
            if predicate():
                return
            time.sleep(0.1)
        self.fail("timed out waiting for scene synchronization")

    def object_pose(self, name):
        if self.last_scene is None:
            return None
        for obj in self.last_scene.world.collision_objects:
            if obj.id == name:
                return obj.pose
        return None

    def object_ids(self):
        if self.last_scene is None:
            return set()
        return {obj.id for obj in self.last_scene.world.collision_objects}

    def set_pose(self, name, x, y, z, yaw=0.0):
        request = (f'name: "{name}" position: {{x: {x} y: {y} z: {z}}} '
                   f'orientation: {{z: {math.sin(yaw / 2)} w: {math.cos(yaw / 2)}}}')
        result = subprocess.run([
            "ign", "service", "-s", "/world/warehouse/set_pose",
            "--reqtype", "ignition.msgs.Pose", "--reptype", "ignition.msgs.Boolean",
            "--timeout", "5000", "--req", request,
        ], check=True, capture_output=True, text=True, timeout=10)
        self.assertIn("data: true", result.stdout)

    def set_paused(self, paused):
        result = subprocess.run([
            "ign", "service", "-s", "/world/warehouse/control",
            "--reqtype", "ignition.msgs.WorldControl", "--reptype", "ignition.msgs.Boolean",
            "--timeout", "5000", "--req", f"pause: {str(paused).lower()}",
        ], check=True, capture_output=True, text=True, timeout=10)
        self.assertIn("data: true", result.stdout)

    def test_spawn_move_and_reset(self):
        self.wait_for(lambda: self.manager.ready)
        self.wait_for(lambda: self.object_pose(scene.TABLE_NAME) is not None)
        self.wait_for(lambda: set(scene.BRICK_NAMES).issubset(self.object_ids()))
        table = self.object_pose(scene.TABLE_NAME)
        self.assertAlmostEqual(table.position.x, scene.TABLE_ORIGIN[0] - 0.25, places=2)
        self.assertAlmostEqual(table.position.z, scene.TABLE_ORIGIN[2] - 0.13, places=2)

        self.set_pose("a200_0000/robot", 0.5, 0.0, 0.13, math.pi / 2)
        self.wait_for(lambda: self.object_pose(scene.TABLE_NAME) is not None
                      and abs(self.object_pose(scene.TABLE_NAME).position.x - 1.30) < 0.02)
        table = self.object_pose(scene.TABLE_NAME)
        self.assertAlmostEqual(table.position.y, 0.5, places=2)

        scene_manager.POSE_TIMEOUT = 2.0
        self.set_paused(True)
        self.wait_for(lambda: self.manager.paused)
        time.sleep(3)
        self.assertIsNone(self.error)
        future = self.reset.call_async(Trigger.Request())
        self.wait_for(future.done)
        self.assertFalse(future.result().success)
        self.assertIn("unpause", future.result().message)
        self.set_paused(False)
        self.wait_for(lambda: not self.manager.paused)
        scene_manager.POSE_TIMEOUT = 15.0

        self.set_pose(scene.BRICK_NAME, 0.0, 1.30, 1.05)
        self.wait_for(lambda: abs(self.object_pose(scene.BRICK_NAME).position.x - 1.30) < 0.02)
        self.assertTrue(self.reset.wait_for_service(timeout_sec=5))
        future = self.reset.call_async(Trigger.Request())
        self.wait_for(future.done)
        self.assertTrue(future.result().success, future.result().message)
        self.wait_for(lambda: self.last_poses is not None and all(
            sum(p.child_frame_id == name for p in self.last_poses) == 1 for name in MODEL_NAMES))
        self.wait_for(lambda: abs(
            self.object_pose(scene.BRICK_NAME).position.x - scene.BRICK_ORIGINS[0][1]
        ) < 0.02)


if __name__ == "__main__":
    if os.environ.get("IGN_PARTITION") != "scene_sync_test" or os.environ.get("ROS_DOMAIN_ID") != "97":
        raise SystemExit("Run only in the isolated scene_sync_test Gazebo partition and ROS domain 97")
    unittest.main()
