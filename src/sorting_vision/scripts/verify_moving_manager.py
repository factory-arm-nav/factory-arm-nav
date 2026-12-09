#!/usr/bin/env python3
"""Run one managed RGB moving-pick request in the isolated Gazebo bench."""

import json
import math
from pathlib import Path
import subprocess
from time import monotonic

import rclpy
from factory_interfaces.action import PickPlace
from factory_interfaces.msg import BoxDetection, Inventory
from factory_interfaces.srv import StartSorting
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from ros_gz_interfaces.msg import LogicalCameraImage

from vacuum_pick import INVENTORY_COLORS, carton_pose, pallet_slot_pose
from verify_moving_pick import seconds


class MovingManager(Node):
    def __init__(self):
        super().__init__("sort_manager")
        self.color = self.declare_parameter("trial_color", "blue").value
        self.sequence = self.color == "all"
        if self.sequence:
            self.color = INVENTORY_COLORS[0]
        if self.color not in INVENTORY_COLORS:
            raise ValueError(f"Unsupported trial color: {self.color}")
        self.color_index = INVENTORY_COLORS.index(self.color)
        self.shadow = self.declare_parameter("shadow", True).value
        self.report = Path(self.declare_parameter("report", "/tmp/moving_manager.jsonl").value)
        self.events = self.report.open("x")
        self.detection = None
        self.track_hits = 0
        self.scene = None
        self.state = "IDLE"
        self.target = self.count = self.requests = self.stops = 0
        self.counts = [0] * len(INVENTORY_COLORS)
        self.deadline = 0.0
        self.pick = ActionClient(self, PickPlace, "/arm/pick_place")
        self.output = self.create_publisher(
            Inventory, "/inventory", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(BoxDetection, "/vision/detections", self.read_detection, 10)
        self.create_subscription(LogicalCameraImage, "/sorting_bench/carton_scene",
                                 self.read_scene, qos_profile_sensor_data)
        self.create_service(StartSorting, "~/start", self.start)
        self.create_timer(0.10, self.tick)

    def log(self, event, **details):
        self.events.write(json.dumps({"event": event, **details}) + "\n")
        self.events.flush()
        self.get_logger().info(f"{event}: {details}")

    def read_detection(self, msg):
        p = msg.position
        if msg.color == self.color.upper() and msg.header.frame_id == "world" and 0.55 <= p.x <= 0.95:
            self.track_hits = (self.track_hits + 1 if self.detection is not None
                               and msg.track_id == self.detection.track_id else 1)
            self.detection = msg

    def read_scene(self, msg):
        for model in msg.model:
            if model.name == f"box_{self.color}":
                self.scene = monotonic(), carton_pose(model, msg.pose.position)

    def start(self, request, response):
        expected = len(INVENTORY_COLORS) if self.sequence else 1
        if request.target_count != expected or self.state != "IDLE":
            response.message = f"The isolated trial accepts one start for {expected} carton(s)."
            self.log("START_REJECTED", state=self.state)
            return response
        self.target = expected
        self.state = "WAIT_RGB"
        self.deadline = monotonic() + 30
        response.accepted = True
        response.message = "Waiting for fresh RGB observation."
        self.log("START", shadow=self.shadow)
        return response

    def publish_inventory(self):
        msg = Inventory()
        msg.header.frame_id = "world"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.counts = self.counts
        msg.pallet_present = [True] * 4
        msg.processed, msg.target = self.count, self.target
        msg.conveyor_stops = self.stops
        msg.sort_state = {
            "IDLE": "IDLE", "SHADOW_DONE": "IDLE", "DONE": "DONE", "FAULT": "PAUSED",
            "WAIT_RGB": "RUNNING", "DISPATCHED": "RUNNING", "VERIFY": "RUNNING",
            "FALLBACK": "STOPPED_FALLBACK",
        }[self.state]
        self.output.publish(msg)

    def fail(self, reason):
        self.state = "FAULT"
        self.log("FAULT", error=reason, requests=self.requests, color=self.color, inventory=self.count)

    def tick(self):
        self.publish_inventory()
        if self.state not in ("WAIT_RGB", "DISPATCHED", "FALLBACK", "VERIFY"):
            return
        if monotonic() > self.deadline:
            self.fail("The managed pick did not finish within its deadline.")
            return
        if self.state == "VERIFY":
            x, y, _ = pallet_slot_pose(self.color, 0)
            if self.scene:
                age, (px, py, pz, _) = self.scene
                if monotonic() - age < 0.25 and math.hypot(px - x, py - y) <= 0.04 and abs(pz - 0.21) <= 0.02:
                    self.confirm_placement((px, py, pz))
            return
        if self.state != "WAIT_RGB":
            return
        msg = self.detection
        if (msg is None or self.track_hits < 3
                or not 0 <= self.get_clock().now().nanoseconds / 1e9 - seconds(msg.header.stamp) <= 0.35):
            return
        if self.sequence and not 0.53 <= msg.position.y <= 1.23:
            return
        if not self.shadow and not self.pick.server_is_ready():
            return
        goal = PickPlace.Goal(color=msg.color, track_id=msg.track_id, pick_position=msg.position,
                             pick_yaw=msg.yaw, stamp=msg.header.stamp, belt_velocity=msg.velocity,
                             stop_and_pick=False, slot_index=0)
        fields = {"color": goal.color, "track_id": goal.track_id, "slot": goal.slot_index,
                  "stop_and_pick": goal.stop_and_pick, "rgb_stamp": seconds(goal.stamp),
                  "rgb_eta": seconds(msg.eta) or None}
        if self.shadow:
            self.state = "SHADOW_DONE"
            self.log("SHADOW_DONE", requests=0, color=self.color, inventory=0, candidate=fields)
            return
        self.state = "DISPATCHED"
        self.requests += 1
        self.deadline = monotonic() + 100
        self.log("DISPATCH", **fields)
        self.pick.send_goal_async(goal, feedback_callback=self.feedback).add_done_callback(self.accepted)

    def confirm_placement(self, center):
        # Freeze the order while an action or placement check is in flight.
        self.count += 1
        self.counts[self.color_index] += 1
        self.log("PLACED", requests=self.requests, color=self.color, inventory=self.counts[self.color_index],
                 placed_center=center)
        if self.count == self.target:
            self.state = "DONE"
            self.publish_inventory()
            self.log("DONE", requests=self.requests, color=self.color, inventory=self.count,
                     fallback_stops=self.stops, placed_center=center)
            return
        self.color_index += 1
        self.color = INVENTORY_COLORS[self.color_index]
        self.detection = self.scene = None
        self.track_hits = 0
        # This isolated bench stages the next parked carton upstream.
        # The arm owns the conveyor command, which remains at 0.10 m/s.
        yaw = {"red": 1.65, "green": 1.42, "yellow": 1.71}[self.color]
        pose = (f'name: "box_{self.color}" position: {{x: 0.75 y: 1.52 z: 0.611}} '
                f'orientation: {{z: {math.sin(yaw / 2)} w: {math.cos(yaw / 2)}}}')
        try:
            result = subprocess.run(
                ["gz", "service", "-s", "/world/sorting_bench/set_pose",
                 "--reqtype", "gz.msgs.Pose", "--reptype", "gz.msgs.Boolean",
                 "--timeout", "3000", "--req", pose],
                capture_output=True, text=True, timeout=5, check=True,
            )
        except (OSError, subprocess.SubprocessError) as error:
            self.fail(f"Could not stage {self.color}: {error}")
            return
        if "data: true" not in result.stdout:
            self.fail(f"Gazebo rejected {self.color} staging.")
            return
        self.state = "WAIT_RGB"
        self.deadline = monotonic() + 30
        self.log("STAGED", color=self.color)

    def feedback(self, msg):
        if msg.feedback.stage == "STOPPED_FALLBACK" and self.state == "DISPATCHED":
            self.stops += 1
            self.state = "FALLBACK"
            self.log("STOPPED_FALLBACK")

    def accepted(self, future):
        try:
            handle = future.result()
            if not handle.accepted:
                self.fail("Arm rejected the moving goal.")
                return
            handle.get_result_async().add_done_callback(self.finished)
        except RuntimeError as error:
            self.fail(str(error))

    def finished(self, future):
        if self.state not in ("DISPATCHED", "FALLBACK"):
            return
        try:
            result = future.result().result
            if not result.success:
                self.fail(result.error)
                return
            self.state = "VERIFY"
            self.deadline = monotonic() + 5
        except RuntimeError as error:
            self.fail(str(error))


def main():
    rclpy.init()
    node = MovingManager()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.events.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
