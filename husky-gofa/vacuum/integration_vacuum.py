"""Exercise the vacuum service in an isolated Gazebo world and ROS domain."""

import json
import os
import subprocess
import threading
import time
import unittest
from pathlib import Path

import rclpy
from moveit_msgs.msg import CollisionObject
from moveit_msgs.srv import ApplyPlanningScene
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from tf2_msgs.msg import TFMessage

import scene
from layout import DEFAULT_LAYOUT, Layout
from scene_manager import SceneManager


class VacuumFixture(unittest.TestCase):
    def create_manager(self):
        return SceneManager()

    def setUp(self):
        rclpy.init()
        self.manager = self.create_manager()
        self.probe = Node("vacuum_integration_test")
        self.scenes = []
        self.world_objects = set()
        self.attached_objects = set()
        self.poses = {}
        self.error = None
        self.status = None
        self.reject_attachment = False
        self.probe.create_service(ApplyPlanningScene, "/a200_0000/apply_planning_scene",
                                  self.apply_scene)
        self.probe.create_subscription(TFMessage, "/world/warehouse/pose/info",
                                       self.on_poses, 10)
        self.probe.create_subscription(
            String, "/a200_0000/vacuum/status", self.on_status,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.vacuum = self.probe.create_client(SetBool, "/a200_0000/vacuum/set")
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
        self.scenes.append(request.scene)
        if self.reject_attachment and any(
                item.object.operation == CollisionObject.ADD
                for item in request.scene.robot_state.attached_collision_objects):
            response.success = False
            return response
        for item in request.scene.robot_state.attached_collision_objects:
            if item.object.operation == CollisionObject.ADD:
                self.world_objects.discard(item.object.id)
                self.attached_objects.add(item.object.id)
            elif item.object.operation == CollisionObject.REMOVE:
                self.attached_objects.discard(item.object.id)
                self.world_objects.add(item.object.id)
        for item in request.scene.world.collision_objects:
            if item.operation == CollisionObject.ADD:
                self.world_objects.add(item.id)
            elif item.operation == CollisionObject.REMOVE:
                if item.id not in self.world_objects:
                    response.success = False
                    return response
                self.world_objects.remove(item.id)
        response.success = True
        return response

    def on_poses(self, message):
        self.poses = {item.child_frame_id: item.transform for item in message.transforms}

    def on_status(self, message):
        self.status = json.loads(message.data)

    def wait_for(self, condition, message, timeout=40):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.error:
                raise self.error
            if condition():
                return
            time.sleep(0.1)
        self.fail(message)

    def call(self, client, request):
        self.assertTrue(client.wait_for_service(timeout_sec=10))
        future = client.call_async(request)
        self.wait_for(future.done, "service response timed out")
        return future.result()

    def switch(self, enabled):
        request = SetBool.Request()
        request.data = enabled
        return self.call(self.vacuum, request)

    def set_pose(self, name, x, y, z):
        request = (f'name: "{name}" position: {{x: {x} y: {y} z: {z}}} '
                   'orientation: {w: 1}')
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
        self.wait_for(lambda: self.manager.paused == paused, "pause state did not update")


class VacuumIntegrationTest(VacuumFixture):
    def test_contact_gated_attachment_and_release(self):
        self.wait_for(lambda: self.manager.ready, "scene did not start")
        self.set_paused(True)
        response = self.switch(True)
        self.assertFalse(response.success)
        self.assertIn("paused", response.message)
        self.assertFalse(self.manager.vacuum_on)
        self.set_paused(False)
        response = self.switch(True)
        self.assertFalse(response.success, response.message)
        self.assertIn("not contacting", response.message)
        self.assertTrue(self.manager.vacuum_on)
        self.wait_for(lambda: self.status is not None and
                      self.status["state"] == "no_contact", "missing no-contact status")
        self.assertIsNone(self.status["attached_brick"])
        self.assertFalse(self.call(self.reset, Trigger.Request()).success)
        self.assertTrue(self.switch(False).success)

        self.set_pose(scene.BRICK_NAMES[0], 0.10, 0.0, 0.04)
        time.sleep(2)
        self.assertFalse(self.switch(True).success, "one cup must not attach a brick")
        self.assertTrue(self.switch(False).success)

        self.set_pose(scene.BRICK_NAMES[0], -0.14, 0.0, 0.04)
        self.set_pose(scene.BRICK_NAMES[1], 0.14, 0.0, 0.04)
        time.sleep(2)
        self.assertFalse(self.switch(True).success, "different bricks must not attach")
        self.assertTrue(self.switch(False).success)

        self.set_pose(scene.BRICK_NAMES[1], 0.5, 0.5, 0.04)
        self.set_pose(scene.BRICK_NAMES[0], 0.0, 0.0, 0.04)
        time.sleep(2)
        before = len(self.scenes)
        response = self.switch(True)
        self.assertTrue(response.success, response.message)
        self.assertEqual(self.manager.held, scene.BRICK_NAMES[0])
        self.wait_for(lambda: self.status is not None and
                      self.status["state"] == "attached", "missing attachment status")
        self.assertEqual(self.status["attached_brick"], scene.BRICK_NAMES[0])
        self.assertIn(scene.BRICK_NAMES[0], self.attached_objects)
        self.assertNotIn(scene.BRICK_NAMES[0], self.world_objects)
        attachments = [
            item for snapshot in self.scenes[before:]
            for item in snapshot.robot_state.attached_collision_objects
            if item.object.operation == CollisionObject.ADD
        ]
        self.assertEqual(len(attachments), 1)
        self.assertEqual(attachments[0].object.id, scene.BRICK_NAMES[0])
        self.assertEqual(set(attachments[0].touch_links),
                         {"arm_0_vacuum_left", "arm_0_vacuum_right"})
        self.assertTrue(self.switch(True).success)
        self.assertFalse(self.call(self.reset, Trigger.Request()).success)
        time.sleep(1)
        self.assertNotIn(scene.BRICK_NAMES[0],
                         {item.id for item in self.scenes[-1].world.collision_objects})

        self.set_pose("a200_0000/robot", 0.0, 0.0, 0.3)
        self.wait_for(lambda: scene.BRICK_NAMES[0] in self.poses and
                      self.poses[scene.BRICK_NAMES[0]].translation.z > 0.25,
                      "attached brick did not follow the tool")
        before = len(self.scenes)
        response = self.switch(False)
        self.assertTrue(response.success, response.message)
        self.assertIsNone(self.manager.held)
        self.wait_for(lambda: self.status is not None and
                      self.status["state"] == "released", "missing release status")
        self.assertNotIn(scene.BRICK_NAMES[0], self.attached_objects)
        self.assertIn(scene.BRICK_NAMES[0], self.world_objects)
        self.assertTrue(any(
            item.object.id == scene.BRICK_NAMES[0] and item.object.operation == CollisionObject.REMOVE
            for snapshot in self.scenes[before:]
            for item in snapshot.robot_state.attached_collision_objects))
        self.wait_for(lambda: scene.BRICK_NAMES[0] in self.poses and
                      self.poses[scene.BRICK_NAMES[0]].translation.z < 0.1,
                      "released brick did not fall")
        self.assertTrue(self.call(self.reset, Trigger.Request()).success)

    def test_concurrent_commands_do_not_block_executor(self):
        self.wait_for(lambda: self.manager.ready, "scene did not start")
        with self.manager.scene_lock:
            request = SetBool.Request()
            request.data = True
            vacuum = self.vacuum.call_async(request)
            reset = self.reset.call_async(Trigger.Request())
            time.sleep(0.5)
        self.wait_for(lambda: vacuum.done() and reset.done(), "concurrent services blocked")
        self.assertFalse(vacuum.result().success)
        self.assertIn("not contacting", vacuum.result().message)
        self.assertTrue(self.switch(False).success)

    def test_failed_scene_attachment_stops_manager(self):
        self.wait_for(lambda: self.manager.ready, "scene did not start")
        self.set_pose("a200_0000/robot", 0.0, 0.0, 0.0)
        self.set_pose(scene.BRICK_NAMES[0], 0.0, 0.0, 0.04)
        time.sleep(2)
        self.reject_attachment = True
        request = SetBool.Request()
        request.data = True
        future = self.vacuum.call_async(request)
        deadline = time.monotonic() + 20
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.1)
        self.assertTrue(future.done(), "failed attachment did not return")
        self.assertFalse(future.result().success)
        self.assertIn("could not be synchronized", future.result().message)
        self.manager_thread.join(timeout=10)
        self.assertFalse(self.manager_thread.is_alive())
        self.assertIsNotNone(self.error)
        self.assertIsNone(self.manager.vacuum_on)
        self.assertEqual(self.manager.held, scene.BRICK_NAMES[0])
        self.error = None


class PavingVacuumIntegrationTest(VacuumFixture):
    def create_manager(self):
        return SceneManager(Layout(), str(Path(DEFAULT_LAYOUT).with_name("brick_demo.yaml")))

    def test_pallet_brick_attachment_release_and_reset(self):
        self.wait_for(lambda: self.manager.ready, "paving scene did not start")
        self.assertIn("paving_bed", self.world_objects)
        self.assertIn("pallet_brick_0", self.world_objects)
        self.set_pose("pick_place_brick_1", -0.5, -0.5, 0.04)
        self.set_pose("a200_0000/robot", 0.0, 0.0, 0.0)
        self.set_pose("pallet_brick_0", 0.0, 0.0, 0.04)
        time.sleep(2)
        response = self.switch(True)
        self.assertTrue(response.success, response.message)
        self.assertEqual(self.manager.held, "pallet_brick_0")
        attachment = next(
            item for snapshot in reversed(self.scenes)
            for item in snapshot.robot_state.attached_collision_objects
            if item.object.id == "pallet_brick_0" and item.object.operation == CollisionObject.ADD
        )
        self.assertEqual(list(attachment.object.primitives[0].dimensions), [0.2, 0.1, 0.08])
        self.assertNotIn("pallet_brick_0", self.world_objects)
        self.assertFalse(self.call(self.reset, Trigger.Request()).success)
        self.assertTrue(self.switch(False).success)
        self.assertIn("pallet_brick_0", self.world_objects)
        self.assertTrue(self.call(self.reset, Trigger.Request()).success)
        self.assertIn("paving_bed", self.world_objects)
        self.assertIn("pallet_brick_0", self.world_objects)


if __name__ == "__main__":
    if os.environ.get("IGN_PARTITION") != "vacuum_integration_test" or os.environ.get("ROS_DOMAIN_ID") != "96":
        raise SystemExit("Run only in the isolated vacuum_integration_test partition and ROS domain 96")
    unittest.main()
