#!/usr/bin/env python3
"""Run isolated reach and 0.50 m carry verification on the Gazebo sorting bench."""

import json
import math
from pathlib import Path
import subprocess
from threading import Thread
from time import monotonic, sleep

import rclpy
from geometry_msgs.msg import Pose
from rclpy.executors import MultiThreadedExecutor
from tf2_ros import TransformException

from reach_check import TARGETS
from vacuum_pick import CARTON_SIZE, SUCTION_GAP, VacuumPick, carton_pose, pallet_slot_pose

CARRY_START_Y = 0.25
CARRY_DISTANCE = 0.50


class ArmTrial(VacuumPick):
    def __init__(self):
        super().__init__()
        self.report = Path(self.declare_parameter("report", "").value)
        self.mode = self.declare_parameter("trial_mode", "carry").value
        self.count = self.declare_parameter("trial_count", 20).value
        self.samples = None
        self.create_timer(0.04, self.record_grasp)

    def wait_for(self, predicate, message, timeout=8):
        deadline = monotonic() + timeout
        while rclpy.ok() and monotonic() < deadline:
            if predicate():
                return
            sleep(0.05)
        raise RuntimeError(message)

    def carton(self, name="box_blue"):
        if self.cartons is None or monotonic() - self.cartons[0] > 1.5:
            raise RuntimeError("No fresh carton scene.")
        _, sensor = self.cartons
        for item in sensor.model:
            if item.name == name:
                return carton_pose(item, sensor.pose.position)
        raise RuntimeError(f"{name} is outside the trial scene.")

    def tcp(self, stamp=None):
        return self.tf.lookup_transform("world", "gripper_tcp", stamp or rclpy.time.Time()).transform

    def record_grasp(self):
        samples = self.samples
        if samples is None:
            return
        try:
            sensor = self.cartons[1]
            stamp = rclpy.time.Time.from_msg(sensor.header.stamp)
            p = self.tcp(stamp).translation
            x, y, z, _ = self.carton()
        except (RuntimeError, TransformException):
            return
        # Orientation is fixed during the straight carry. Changes in the
        # carton-to-TCP vector show relative movement, including a drop.
        samples.append((x - p.x, y - p.y, z - p.z))

    def write_result(self, stream, result):
        stream.write(json.dumps(result) + "\n")
        stream.flush()
        self.get_logger().info(json.dumps(result))

    def reach(self, stream):
        goals = {name: TARGETS[name] for name in ("inlet", "outlet")}
        for color in ("red", "green"):
            # Column zero is the far end of each rear pallet in this bench.
            x, y, yaw = pallet_slot_pose(color, 0)
            goals[f"rear_{color}_outer"] = (x, y, 0.275, yaw)
        for name, (x, y, z, yaw) in goals.items():
            result = {"target": name, "goal": [x, y, z, yaw], "success": False}
            try:
                self.update_collision_scene(None)
                self.move(f"reach {name}", x, y, z, yaw, front_pick=name in ("inlet", "outlet"))
                sleep(0.30)
                pose = self.tcp()
                p, q = pose.translation, pose.rotation
                error = math.dist((p.x, p.y, p.z), (x, y, z))
                alignment = abs(q.x * math.cos(yaw / 2) + q.y * math.sin(yaw / 2))
                opposite = abs(-q.x * math.sin(yaw / 2) + q.y * math.cos(yaw / 2))
                angle_error = 2 * math.acos(min(1.0, max(alignment, opposite)))
                result.update(actual=[p.x, p.y, p.z], position_error_mm=1000 * error,
                              orientation_error_deg=math.degrees(angle_error), success=True)
            except (RuntimeError, TransformException) as error:
                result["error"] = str(error)
            self.write_result(stream, result)

    def reset_carton(self):
        # Reset only after the cups have released and the arm has retreated.
        result = subprocess.run(
            ["gz", "service", "-s", "/world/sorting_bench/set_pose",
             "--reqtype", "gz.msgs.Pose", "--reptype", "gz.msgs.Boolean", "--timeout", "3000",
             "--req", f'name: "box_blue" position: {{x: 0.75 y: {CARRY_START_Y} z: 0.611}} '
             'orientation: {z: 0.6631354433 w: 0.7484994219}'],
            capture_output=True, text=True, timeout=5, check=True,
        )
        if "data: true" not in result.stdout:
            raise RuntimeError("Gazebo did not reset the trial carton.")
        sleep(0.35)

    def carry(self, stream):
        for index in range(self.count):
            record = {"trial": index + 1, "success": False}
            try:
                x, y, z, yaw = self.carton()
                if math.hypot(x - 0.75, y - CARRY_START_Y) > 0.015 or abs(z - 0.61) > 0.01:
                    raise RuntimeError("Carton did not settle at the fixed start pose.")
                top = z + CARTON_SIZE[2] / 2
                self.update_collision_scene("blue")
                self.move("carry approach", x, y, top + 0.12, yaw, front_pick=True)
                self.vertical("carry descend", top + SUCTION_GAP, (x, y))
                self.verify_contact(x, y, top)
                self.set_vacuum("blue", True)
                self.update_collision_scene("blue", attached=True)
                self.vertical("carry lift", 0.91)
                sleep(0.15)
                start = self.tcp().translation
                initial = self.carton()
                base = (initial[0] - start.x, initial[1] - start.y, initial[2] - start.z)
                transform = self.tf.lookup_transform("world", "tool0", rclpy.time.Time()).transform
                # The isolated test translates the existing suction pose
                # exactly 0.50 m along the belt with fixed orientation.
                goal = Pose()
                goal.position.x = transform.translation.x
                goal.position.y = transform.translation.y - CARRY_DISTANCE
                goal.position.z = transform.translation.z
                goal.orientation = transform.rotation
                trajectory = self.cartesian_plan("carry horizontal", goal)
                self.samples = []
                try:
                    self.run_trajectory("carry horizontal", trajectory)
                    sleep(0.15)
                    samples = self.samples
                finally:
                    self.samples = None
                end = self.tcp().translation
                held = self.carton()
                drift = max((math.dist(base, delta) for delta in samples), default=None)
                horizontal = math.hypot(end.x - start.x, end.y - start.y)
                record.update(horizontal_m=horizontal, relative_samples=len(samples),
                              relative_max_mm=None if drift is None else 1000 * drift,
                              attached_after_carry=self.states.get("blue") == "attached",
                              held_height_m=held[2])
                if (abs(horizontal - CARRY_DISTANCE) > 0.015 or not record["attached_after_carry"]
                        or held[2] < 0.75 or drift is None):
                    raise RuntimeError("Carry distance, grasp retention or measurement check failed.")
                self.vertical("carry place", top + SUCTION_GAP, (x, y - CARRY_DISTANCE))
                self.set_vacuum("blue", False)
                self.vertical("carry retreat", 0.91)
                self.update_collision_scene(None)
                sleep(0.35)
                px, py, pz, _ = self.carton()
                error = math.hypot(px - x, py - (y - CARRY_DISTANCE))
                record.update(placement_error_mm=1000 * error, placed_height_m=pz)
                if error > 0.025 or abs(pz - z) > 0.015:
                    raise RuntimeError("Released carton did not settle at the destination.")
                record["success"] = True
            except (RuntimeError, TransformException) as error:
                record["error"] = str(error)
                self.write_result(stream, record)
                raise
            self.write_result(stream, record)
            if index + 1 < self.count:
                self.reset_carton()

    def run(self):
        with self.report.open("x") as stream:
            self.wait_for(lambda: self.cartons is not None and self.joint_sample is not None
                          and self.execute.server_is_ready() and self.plan.service_is_ready()
                          and self.states.get("blue") == "detached",
                          "Gazebo and MoveIt are not ready.", timeout=60)
            self.busy = True
            if self.mode == "reach":
                self.reach(stream)
            else:
                self.carry(stream)


def main(node_type=ArmTrial):
    rclpy.init()
    node = node_type()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    worker = Thread(target=executor.spin)
    worker.start()
    try:
        node.run()
    except (RuntimeError, OSError, subprocess.SubprocessError) as error:
        node.get_logger().error(str(error))
        return 1
    finally:
        executor.shutdown()
        worker.join()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
