#!/usr/bin/env python3
"""Keep the latest camera-derived brick status and publish the paving plan in RViz."""

import json
import math
import os

import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String
from visualization_msgs.msg import Marker, MarkerArray

from layout import DEFAULT_LAYOUT, Layout


FRESH_NS = 3_000_000_000


class BrickState(Node):
    def __init__(self):
        super().__init__("brick_state")
        self.layout = Layout(os.environ.get("BRICK_LAYOUT", DEFAULT_LAYOUT))
        self.ready = not self.declare_parameter("wait_for_sim_scene", False).value
        self.last_tick = 0
        self.reset_at = 0
        self.next_track_id = 1
        self.clear()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state = self.create_publisher(String, "brick_state", latched)
        self.overlay = self.create_publisher(MarkerArray, "brick_plan_markers", latched)
        self.view = self.create_publisher(MarkerArray, "brick_view_markers", latched)
        self.show_plan = False
        self.plan = self.make_overlay()
        self.create_subscription(String, "brick_observations", self.on_observation, 1)
        self.create_subscription(Bool, "brick_view_planned", self.on_view, latched)
        if not self.ready:
            self.create_subscription(Bool, "paving_scene_ready", self.on_ready, latched)
        self.create_timer(.5, self.publish)
        self.publish()

    def clear(self):
        self.slots = {}
        self.pallet = {}
        self.visible = []
        self.stamp = 0
        self.pallet_in_view = False
        self.pallet_bounds_in_view = False
        self.visible_slots = []

    def on_ready(self, message):
        self.ready = message.data
        self.reset_at = self.get_clock().now().nanoseconds
        self.clear()
        self.publish()

    def on_view(self, message):
        self.show_plan = message.data
        self.publish_view()

    def on_observation(self, message):
        if not self.ready:
            return
        try:
            data = json.loads(message.data)
            if not isinstance(data, dict):
                raise ValueError("expected an observation object")
            stamp = data["stamp_ns"]
            now = self.get_clock().now().nanoseconds
            if (data["layout_revision"] != self.layout.revision
                    or data["frame_id"] != self.layout.frame_id
                    or stamp <= max(self.stamp, self.reset_at)
                    or not 0 <= now - stamp <= FRESH_NS):
                return
            if not isinstance(data["slots"], dict) or not isinstance(data["pallet"], list):
                raise ValueError("expected a slot map and a pallet list")
            slots = {key: dict(value, observed_ns=stamp) for key, value in data["slots"].items()
                     if key in self.layout.slots}
            pallet = data["pallet"]
            visible_slots = data["visible_slot_ids"]
            bounds = data["pallet_bounds_in_view"]
            pallet_in_view = data["pallet_in_view"]
        except (ValueError, TypeError, KeyError) as error:
            self.get_logger().warning(f"invalid brick observation: {error}")
            return
        self.stamp = stamp
        self.slots.update(slots)
        self.visible_slots = visible_slots
        self.pallet_bounds_in_view = bounds
        self.pallet_in_view = pallet_in_view
        self.pallet = {key: brick for key, brick in self.pallet.items()
                       if stamp - brick["observed_ns"] <= FRESH_NS}
        unused = set(self.pallet)
        self.visible = []
        for brick in pallet:
            distances = [(math.dist(brick["center_m"], self.pallet[key]["center_m"]), key)
                         for key in unused if brick["brick_type"] == self.pallet[key]["brick_type"]]
            distance, key = min(distances, default=(math.inf, None))
            if distance <= .045:
                unused.remove(key)
            else:
                key = self.next_track_id
                self.next_track_id += 1
            self.pallet[key] = dict(brick, track_id=key, observed_ns=stamp)
            self.visible.append(key)

    def publish(self):
        now = self.get_clock().now().nanoseconds
        if now < self.last_tick:
            self.clear()
            self.reset_at = now
        self.last_tick = now
        recent = 0 < self.stamp <= now and now - self.stamp <= FRESH_NS
        self.slots = {key: value for key, value in self.slots.items()
                      if 0 <= now - value["observed_ns"] <= FRESH_NS}
        self.pallet = {key: value for key, value in self.pallet.items()
                       if 0 <= now - value["observed_ns"] <= FRESH_NS}
        data = {"layout_revision": self.layout.revision, "frame_id": self.layout.frame_id,
                "published_ns": now, "survey_ns": self.stamp if recent else None,
                "slots": {key: self.slots.get(key, {"status": "unknown", "pose": None,
                                                   "observed_ns": None})
                          for key in self.layout.slots},
                "visible_slot_ids": self.visible_slots if recent else [],
                "pallet": {"in_view": recent and self.pallet_in_view,
                           "bounds_in_view": recent and self.pallet_bounds_in_view,
                           "visible_count": len(self.visible) if recent and self.pallet_in_view else None,
                           "visible_track_ids": self.visible if recent else [],
                           "tracks": list(self.pallet.values())}}
        self.state.publish(String(data=json.dumps(data, allow_nan=False)))
        self.overlay.publish(self.plan)
        self.publish_view()

    def publish_view(self):
        clear = Marker(action=Marker.DELETEALL)
        clear.header.frame_id = self.layout.frame_id
        if self.show_plan:
            self.view.publish(MarkerArray(markers=[clear, *self.plan.markers]))
            return

        markers = [clear]
        for index, (slot_id, entry) in enumerate(self.slots.items()):
            if entry["status"] not in ("occupied", "misaligned"):
                continue
            shape = self.layout.slots[slot_id]
            rgb = ((0.2, 0.85, 0.45) if entry["status"] == "occupied" else (1.0, 0.6, 0.15))
            self.add_observed_outline(markers, index, "surveyed_paving", rgb, entry["pose"], shape)
        for track in self.pallet.values():
            self.add_observed_outline(markers, track["track_id"], "surveyed_pallet",
                                      (0.2, 0.85, 0.45), track)
        self.view.publish(MarkerArray(markers=markers))

    def add_observed_outline(self, markers, marker_id, namespace, rgb, measurement, slot=None):
        marker = self.outline(namespace, marker_id, rgb)
        if measurement is None:
            footprint = slot.footprint(.96)
            height = slot.center[2] + self.layout.height / 2
        else:
            x, y, z = measurement["center_m"]
            dx, dy = (side / 2 for side in measurement["size_xy_m"])
            yaw = measurement["yaw_rad"]
            c, s = math.cos(yaw), math.sin(yaw)
            footprint = [(x + px*c - py*s, y + px*s + py*c) for px, py in
                         [(-dx, -dy), (dx, -dy), (dx, dy), (-dx, dy)]]
            height = z + self.layout.height / 2
        self.add_edges(marker, footprint, height + .005)
        markers.append(marker)

    def make_overlay(self):
        marker = self.outline("paving_plan", 0, (.3, .75, 1.0))
        for slot in self.layout.slots.values():
            self.add_edges(marker, slot.footprint(.98), self.layout.height + .004)
        return MarkerArray(markers=[marker])

    def outline(self, namespace, marker_id, rgb):
        marker = Marker()
        marker.header.frame_id = self.layout.frame_id
        marker.ns = namespace
        marker.id = marker_id
        marker.type = Marker.LINE_LIST
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.scale.x = .002
        marker.color.r, marker.color.g, marker.color.b = rgb
        marker.color.a = .8
        marker.frame_locked = True
        return marker

    @staticmethod
    def add_edges(marker, footprint, height):
        for start, end in zip(footprint, footprint[1:] + footprint[:1]):
            marker.points.extend(Point(x=x, y=y, z=height) for x, y in (start, end))


def main():
    rclpy.init()
    node = BrickState()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
