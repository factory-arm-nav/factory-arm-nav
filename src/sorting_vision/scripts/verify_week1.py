#!/usr/bin/env python3
"""Run four bench picks and verify each released carton on its matching pallet."""

import argparse
import math
import sys
from time import monotonic

import rclpy
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from rclpy.qos import qos_profile_sensor_data
from ros_gz_interfaces.msg import LogicalCameraImage
from std_msgs.msg import Float64
from std_srvs.srv import Trigger

from vacuum_pick import PALLETS, carton_pose


class WeekOneCheck(Node):
    def __init__(self):
        super().__init__("sorting_week1_check")
        self.cartons = {}
        self.belt_stopped_since = None
        self.pick = self.create_client(Trigger, "/sorting_vacuum_pick/pick")
        self.create_subscription(
            LogicalCameraImage, "/sorting_bench/carton_scene", self.read_cartons,
            qos_profile_sensor_data,
        )
        self.create_subscription(Float64, "/conveyor/cmd_vel", self.read_belt, 10)

    def read_cartons(self, message):
        self.cartons = {
            model.name: carton_pose(model, 0.5, 2.5) for model in message.model
            if model.name.startswith("box_")
        }

    def read_belt(self, message):
        if message.data != 0.0:
            self.belt_stopped_since = None
        elif self.belt_stopped_since is None:
            self.belt_stopped_since = monotonic()

    def wait_until(self, predicate, timeout):
        deadline = monotonic() + timeout
        while rclpy.ok() and monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if predicate():
                return True
        return False

    def stationary_at_pick(self, name):
        pos = self.cartons.get(name)
        return (pos is not None and abs(pos[0] - 0.75) < 0.15
                and abs(pos[1]) < 0.13 and abs(pos[2] - 0.61) < 0.03
                and self.belt_stopped_since is not None
                and monotonic() - self.belt_stopped_since >= 0.5)

    def on_pallet(self, name, color):
        pos = self.cartons.get(name)
        px, py, yaw = PALLETS[color]
        if pos is None:
            return False
        dx, dy = pos[0] - px, pos[1] - py
        along = dx * math.cos(yaw) + dy * math.sin(yaw)
        across = -dx * math.sin(yaw) + dy * math.cos(yaw)
        return abs(along) <= 0.18 and abs(across) <= 0.11 and abs(pos[2] - 0.21) <= 0.02

    def run(self, count):
        if not self.pick.wait_for_service(timeout_sec=20):
            raise RuntimeError("Pick service unavailable.")
        for color in ("blue", "red", "green", "yellow")[:count]:
            name = f"box_{color}"
            if not self.wait_until(lambda: self.stationary_at_pick(name), 30):
                raise RuntimeError(f"{color}: carton did not stop at the pick station.")
            future = self.pick.call_async(Trigger.Request())
            if not self.wait_until(future.done, 100):
                raise RuntimeError(f"{color}: pick service timed out.")
            result = future.result()
            if not result.success:
                raise RuntimeError(f"{color}: {result.message}")
            # A successful release command alone does not show the carton
            # landed. Check its measured center after the arm has retreated.
            if not self.wait_until(lambda: self.on_pallet(name, color), 5):
                raise RuntimeError(f"{color}: released carton is not on its pallet: {self.cartons.get(name)}")
            self.get_logger().info(f"{color}: verified on pallet")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--count", type=int, choices=(1, 2, 3, 4), default=4)
    options = parser.parse_args(remove_ros_args(sys.argv)[1:])
    rclpy.init()
    node = WeekOneCheck()
    try:
        node.run(options.count)
    except RuntimeError as error:
        node.get_logger().error(str(error))
        return 1
    except KeyboardInterrupt:
        return 130
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
