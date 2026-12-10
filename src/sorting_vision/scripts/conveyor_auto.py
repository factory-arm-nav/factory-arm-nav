#!/usr/bin/env python3
"""Stop the sorting bench belt while a carton occupies the arm's pick station."""

from time import monotonic

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool, Float64
from ros_gz_interfaces.msg import LogicalCameraImage


class ConveyorAuto(Node):
    def __init__(self):
        super().__init__("sorting_conveyor_auto")
        self.speed = self.declare_parameter("belt_speed", 0.22).value
        if not 0.03 <= self.speed <= 0.22:
            raise ValueError("belt_speed must be between 0.03 and 0.22 m/s.")
        self.wait_for_arm = self.declare_parameter("wait_for_arm", False).value
        self.wait_for_manager = self.declare_parameter("wait_for_manager", False).value
        self.managed_moving = self.declare_parameter("managed_moving", False).value
        self.quality_bypass = self.declare_parameter("quality_bypass", False).value
        self.bypass_ready = None
        self.manager_ready = None
        self.moving_ready = None
        self.arm_ready = None
        self.last_pose = None
        self.clear_since = None
        self.occupied = False
        self.command = None
        self.output = self.create_publisher(Float64, "/conveyor/cmd_vel", 10)
        self.create_subscription(
            LogicalCameraImage, "/sorting_bench/pick_presence", self.update_occupancy,
            qos_profile_sensor_data,
        )
        self.create_subscription(Bool, "/sorting_bench/arm_clear", self.update_arm, 10)
        self.create_subscription(Bool, "/sort_manager/belt_enabled", self.update_manager, 10)
        if self.managed_moving:
            self.create_subscription(Bool, "/sorting_bench/moving_belt", self.update_moving, 10)
        if self.quality_bypass:
            self.create_subscription(Bool, "/sort_manager/reject_bypass", self.update_bypass, 10)
        self.create_timer(0.10, self.publish_speed, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def update_manager(self, message):
        self.manager_ready = monotonic() if message.data else None

    def update_arm(self, message):
        self.arm_ready = monotonic() if message.data else None

    def update_moving(self, message):
        self.moving_ready = monotonic() if message.data else None

    def update_bypass(self, message):
        self.bypass_ready = monotonic() if message.data else None

    def update_occupancy(self, message):
        now = monotonic()
        self.last_pose = now
        # Sensor +X points down, so depth and lateral offsets are measured
        # in its local frame. A larger exit window avoids chatter at the edge.
        half_y = 0.18 if self.occupied else 0.12
        boxes = (model.pose.position for model in message.model
                 if model.name.startswith("box_"))
        self.occupied = any(
            abs(point.z) <= 0.20 and abs(point.y) <= half_y
            and abs(point.x - 0.41) <= 0.09
            for point in boxes
        )
        if self.occupied:
            self.clear_since = None
        elif self.clear_since is None:
            self.clear_since = now

    def publish_speed(self):
        now = monotonic()
        # A missing pose stream commands a stop. After removal, wait briefly
        # to avoid restarting on a single fluctuating sample.
        ready = (self.last_pose is not None and now - self.last_pose < 1.5
                 and self.clear_since is not None and now - self.clear_since >= 0.3)
        arm_clear = not self.wait_for_arm or (self.arm_ready is not None
                                               and now - self.arm_ready < 1.5)
        enabled = not self.wait_for_manager or (self.manager_ready is not None
                                                and now - self.manager_ready < 1.5)
        pose_ready = self.last_pose is not None and now - self.last_pose < 1.5
        bypass = self.bypass_ready is not None and now - self.bypass_ready < 0.35
        if self.managed_moving:
            ready = pose_ready
            arm_clear = self.moving_ready is not None and now - self.moving_ready < 0.35
        elif bypass:
            # Ignore station occupancy only for the rejected carton. The idle
            # arm heartbeat, manager permission and fresh poses still apply.
            ready = pose_ready
        speed = self.speed if ready and arm_clear and enabled else 0.0
        if speed != self.command:
            self.get_logger().info(f"Belt command: {speed:.2f} m/s")
            self.command = speed
        self.output.publish(Float64(data=speed))


def main():
    rclpy.init()
    node = ConveyorAuto()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
