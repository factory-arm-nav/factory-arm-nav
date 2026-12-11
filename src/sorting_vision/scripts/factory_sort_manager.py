#!/usr/bin/env python3
"""Coordinate the sorting arm and factory forklift."""
import json
from math import atan2, cos, hypot, pi, sin, sqrt
from pathlib import Path
from random import shuffle
from time import monotonic
import xml.etree.ElementTree as ET

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from control_msgs.action import FollowJointTrajectory
from factory_interfaces.action import FetchZone, PickPlace
from factory_interfaces.msg import BoxDetection, Inventory
from factory_interfaces.srv import StartSorting
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GazeboNode
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from ros_gz_interfaces.msg import LogicalCameraImage, LogicalCameraImageModel
from ros_gz_interfaces.srv import SpawnEntity
from std_msgs.msg import Bool, Float64, String
from std_srvs.srv import Trigger

from vacuum_pick import (CARTON_SIZE, CARTON_SLOTS, INVENTORY_COLORS, MOVING_MISS_PREFIX,
                         STACK_SLOT_INDICES, pallet_slot_pose)


def carton_sdf_with_mass(sdf, mass_kg):
    root = ET.fromstring(sdf)
    inertial = root.find("model/link/inertial")
    mass = inertial.find("mass")
    ratio = mass_kg / float(mass.text)
    mass.text = str(mass_kg)
    # For unchanged dimensions, all components of the inertia tensor scale with mass.
    for component in inertial.find("inertia"):
        component.text = str(float(component.text) * ratio)
    return ET.tostring(root, encoding="unicode"), float(mass.text)


class FactorySortManager(Node):
    def __init__(self):
        super().__init__("sort_manager")
        self.moving_mode = self.declare_parameter("moving_mode", "off").value
        if self.moving_mode not in ("off", "shadow", "moving"):
            raise ValueError("moving_mode must be off, shadow, or moving.")
        self.quality_gate = self.declare_parameter("quality_gate", False).value
        if self.quality_gate and self.moving_mode == "shadow":
            raise ValueError("quality_gate requires an active sorting mode.")
        self.quality_ready_at = float("-inf")
        self.overhead_frame_at = float("-inf")
        self.quality_results = {}
        self.quality_streaks = {}
        self.quality_started = None
        self.approved_track = None
        self.station_track_deadline = None
        self.station_candidate = None
        if self.quality_gate:
            self.create_subscription(String, "/vision/carton_quality", self.receive_quality, 10)
            if self.moving_mode == "moving":
                self.create_subscription(Bool, "/vision/carton_quality_ready", self.quality_ready, 10)
                self.create_subscription(String, "/sorting_bench/detections", self.overhead_frame, 1)
        sequence = self.declare_parameter("carton_mass_sequence", "1").value
        self.random_carton_masses = sequence.strip().lower() == "random"
        self.carton_masses = (2, 5, 8, 10) if self.random_carton_masses else tuple(
            float(value) for value in sequence.split(","))
        self.remaining_masses = []
        if any(mass not in (1, 2, 5, 8, 10) for mass in self.carton_masses):
            raise ValueError("carton_mass_sequence must contain 1, 2, 5, 8 or 10 kg entries.")
        self.first_layer_dispatch = self.declare_parameter("first_layer_dispatch", False).value
        self.pallet_limit = 4 if self.first_layer_dispatch else 8
        self.pending_first_layer_fetch = None
        self.current_carton = None
        self.last_carton_display = None
        self.next_carton_display = 0.0
        share = Path(get_package_share_directory("factory_gazebo"))
        config = yaml.safe_load((share / "config/zone_poses.yaml").read_text())
        self.zones = {
            color.lower(): tuple(zone["center"][axis] for axis in ("x", "y", "yaw"))
            for color, zone in config["pallets"].items()
        }
        self.outbound = [(slot["x"], slot["y"]) for slot in config["outbound"]["slots"]]
        self.pallet_generations = int(config["max_generations"])
        sorting = Path(get_package_share_directory("sorting_vision"))
        self.carton_models = {
            model.attrib["name"]: '<sdf version="1.9">' + ET.tostring(model, encoding="unicode") + '</sdf>'
            for model in ET.parse(sorting / "worlds/sorting_bench.sdf").findall("world/model")
            if model.attrib["name"].startswith("box_")
        }
        self.spawn = self.create_client(SpawnEntity, "/world/factory/create")
        self.feeding = None
        self.counts = dict.fromkeys(INVENTORY_COLORS, 0)
        self.done = set()
        self.collected_rejects = set()
        self.loaded = {color: set() for color in INVENTORY_COLORS}
        self.carton_mass_by_name = {}
        self.detections = {}
        self.snapshot = (0.0, {})
        self.target = 0
        self.running = False
        self.belt_stopped = None
        self.operation = None
        self.reserved = None
        self.fault = ""
        self.next_inventory = 0.0
        self.started_stops = 0
        self.pick = ActionClient(self, PickPlace, "/arm/pick_place")
        self.controller = ActionClient(self, FollowJointTrajectory,
                                       "/joint_trajectory_controller/follow_joint_trajectory")
        self.fetch = ActionClient(self, FetchZone, "/forklift/fetch_zone")
        self.fetch_goal = None
        self.fetch_job = 0
        self.fetch_state = {}
        self.dispatched_cartons = None
        self.forklift_stop = {"/e_stop": False}
        stop_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for topic in ("/safety/stop", "/e_stop"):
            self.create_subscription(
                Bool, topic, lambda msg, key=topic: self.forklift_stop.__setitem__(key, msg.data),
                stop_qos,
            )
        self.fetch_status = self.create_publisher(
            String, "~/fetch_status", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.create_service(CancelGoal, "~/cancel_fetch", self.cancel_fetch)
        self.park = self.create_client(Trigger, "/sorting_vacuum_pick/park")
        self.scene = self.create_publisher(LogicalCameraImage, "/sorting_bench/carton_scene", qos_profile_sensor_data)
        self.station = self.create_publisher(LogicalCameraImage, "/sorting_bench/pick_presence", qos_profile_sensor_data)
        self.enable_belt = self.create_publisher(Bool, "~/belt_enabled", 10)
        if self.quality_gate:
            self.reject_bypass = self.create_publisher(Bool, "~/reject_bypass", 10)
            self.reject_event = self.create_publisher(String, "~/reject_event", 10)
        self.inventory = self.create_publisher(
            Inventory, "/inventory", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.carton_display = self.create_publisher(
            String, "~/current_carton", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.pallet_weights = self.create_publisher(
            String, "~/pallet_weights", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.create_subscription(Float64, "/conveyor/cmd_vel", self.on_belt, 10)
        self.create_subscription(BoxDetection, "/vision/detections", self.on_detection, 10)
        self.create_service(StartSorting, "~/start", self.start)
        self.create_service(Trigger, "~/pause", self.pause)
        self.create_service(Trigger, "~/resume", self.resume)
        self.create_service(Trigger, "~/stop", self.pause)
        for color in INVENTORY_COLORS:
            self.create_service(Trigger, f"~/fetch_{color}", self.fetch_service(color))

        self.gz = GazeboNode()
        if not self.gz.subscribe(Pose_V, "/world/factory/dynamic_pose/info", self.receive_poses):
            raise RuntimeError("Cannot subscribe to factory model poses.")
        self.create_timer(0.1, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def receive_poses(self, message):
        # Replace the snapshot atomically so removed models disappear too.
        poses = {pose.name: pose for pose in message.pose
                 if pose.name.startswith(("box_", "pallet_")) or pose.name == "forklift"}
        self.snapshot = monotonic(), poses

    def on_belt(self, msg):
        if abs(msg.data) > 1e-6:
            self.belt_stopped = None
        elif self.belt_stopped is None:
            self.belt_stopped = monotonic()

    def on_detection(self, msg):
        self.detections[msg.track_id] = (monotonic(), msg)

    def quality_ready(self, message):
        self.quality_ready_at = monotonic() if message.data else float("-inf")

    def overhead_frame(self, _message):
        self.overhead_frame_at = monotonic()

    def inspection_ready(self):
        return (not self.quality_gate or self.moving_mode != "moving"
                or monotonic() - min(self.quality_ready_at, self.overhead_frame_at) < 2.0)

    def start(self, request, response):
        if not self.inspection_ready():
            response.message = "Waiting for overhead RGB and warmed YOLO inspection."
            return response
        if (self.operation or self.fault or self.running
                or not 0 < request.target_count <= len(CARTON_SLOTS) - len(self.done)):
            response.message = "Busy, faulted, or target is outside the remaining carton supply."
            return response
        if self.moving_mode == "shadow" and (request.target_count != 1 or self.done):
            response.message = "The shadow trial accepts one initial blue carton."
            return response
        self.target = len(self.done) + request.target_count
        self.running = True
        response.accepted = True
        response.message = "Sorting started."
        return response

    def pause(self, _, response):
        self.running = False
        if self.operation and self.operation[0] == "reject":
            self.operation = (*self.operation[:-1], None)
        response.success = True
        response.message = "Belt paused. An active arm or forklift operation may finish."
        return response

    def resume(self, _, response):
        response.success = not self.fault and len(self.done) < self.target
        if response.success:
            self.running = True
            if self.operation and self.operation[0] == "reject":
                self.operation = (*self.operation[:-1],
                                  self.get_clock().now().nanoseconds + 35_000_000_000)
        else:
            response.message = self.fault or "No unfinished sorting request."
        return response

    def pallet(self, color, poses):
        x, y, _ = self.zones[color]
        return next((name for name, pose in poses.items()
                     if name.startswith(f"pallet_{color}_")
                     and hypot(pose.position.x - x, pose.position.y - y) < 0.09
                     and abs(pose.position.z) < 0.035), None)

    def free_slots(self, poses):
        return sum(not any(name.startswith("pallet_")
                           and hypot(pose.position.x - x, pose.position.y - y) < 0.36
                           for name, pose in poses.items()) for x, y in self.outbound)

    def publish_inventory(self, poses):
        msg = Inventory()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "world"
        msg.counts = [self.counts[color] for color in INVENTORY_COLORS]
        msg.reserved = [self.reserved == color for color in INVENTORY_COLORS]
        msg.pallet_present = [bool(self.pallet(color, poses)) for color in INVENTORY_COLORS]
        msg.outbound_free = self.free_slots(poses) if poses else 0
        msg.processed, msg.target = len(self.done), self.target
        msg.conveyor_stops = self.started_stops
        msg.sort_state = ("PAUSED" if self.fault or self.reserved else "RUNNING" if self.running
                          else "DONE" if self.target and len(self.done) >= self.target else "IDLE")
        self.inventory.publish(msg)
        pallets = {}
        for index, color in enumerate(INVENTORY_COLORS):
            # Use the same physically verified set that owns the carton count.
            # An unrecorded carton mass must not be counted as zero.
            model = self.pallet(color, poses)
            masses = sorted(self.carton_mass_by_name[name] for name in self.loaded[color]
                            if name in self.carton_mass_by_name)
            pallets[color.upper()] = {
                "count": self.counts[color], "model": model, "reserved": bool(msg.reserved[index]),
                "total_kg": sum(masses) if len(masses) == self.counts[color] else None,
                "masses_kg": masses,
                "first_layer_ready": self.first_layer_dispatch and bool(model) and self.counts[color] == 4,
            }
        self.pallet_weights.publish(String(data=json.dumps({
            "pallets": pallets, "outbound_free": msg.outbound_free,
        })))

    def publish_camera(self, poses):
        # Convert world poses to the downward camera convention expected by the
        # existing arm and conveyor. Native Gazebo poses also expose pallet generations.
        camera = LogicalCameraImage()
        camera.pose.position.x, camera.pose.position.z = 0.75, 1.02
        c = sqrt(0.5)
        camera.pose.orientation.y = camera.pose.orientation.w = c
        for name, pose in poses.items():
            if not name.startswith("box_") or name in self.collected_rejects:
                continue
            item = LogicalCameraImageModel(name=name)
            p, q = item.pose.position, item.pose.orientation
            p.x, p.y, p.z = 1.02 - pose.position.z, pose.position.y, pose.position.x - 0.75
            r = pose.orientation
            q.x, q.y, q.z, q.w = c*(r.x-r.z), c*(r.y-r.w), c*(r.z+r.x), c*(r.w+r.y)
            camera.model.append(item)
        self.scene.publish(camera)
        self.station.publish(camera)

    def stop_fault(self, reason):
        self.fault = reason
        self.operation = None
        self.running = False
        self.get_logger().error(reason)

    def publish_carton_display(self, poses, now):
        display = {}
        if self.current_carton is not None:
            name, mass_kg = self.current_carton
            if name in poses and name not in self.done:
                pose = poses[name].position
                color = CARTON_SLOTS[name.removeprefix("box_")][0].upper()
                # Pair the simulated model with a fresh RGB track by color and position.
                # A stale or unrelated detection leaves the track ID unresolved.
                matches = [detection.track_id for stamp, detection in self.detections.values()
                           if now - stamp < 0.30 and detection.color == color
                           and detection.header.frame_id == "world"
                           and hypot(detection.position.x - pose.x, detection.position.y - pose.y) < 0.04
                           and abs(detection.position.z - pose.z - CARTON_SIZE[2] / 2) < 0.04]
                display = {"model": name, "color": color, "mass_kg": mass_kg,
                           "track_id": matches[0] if len(matches) == 1 else None}
        if display != self.last_carton_display or now >= self.next_carton_display:
            self.carton_display.publish(String(data=json.dumps(display)))
            self.last_carton_display = display
            self.next_carton_display = now + 1.0

    def tick(self):
        now = monotonic()
        stamp, poses = self.snapshot
        if now - stamp > 1.5:
            poses = {}
        if self.dispatched_cartons is not None and self.reserved and not self.fault:
            self.release_sorting_zone(poses)
        if self.dispatched_cartons is not None and not self.reserved:
            forklift = poses.get("forklift")
            if not forklift or forklift.position.x >= -4.0:
                self.stop_fault("Forklift clearance lost during concurrent sorting.")
            elif any(self.forklift_stop.values()):
                self.running = False
        if self.running and not self.operation and not self.reserved and not self.fault:
            # An unregistered carton on the belt must not trigger another
            # spawn or be picked using a nearby registered carton's color.
            unknown = next((name for name, pose in poses.items()
                            if name.startswith("box_") and name not in self.carton_models
                            and abs(pose.position.x - 0.75) <= 0.20
                            and -1.50 <= pose.position.y <= 2.50
                            and abs(pose.position.z - 0.61) <= 0.04), None)
            if unknown is not None:
                self.stop_fault(f"{unknown}: unregistered carton on the belt. Inspection required.")
                self.next_inventory = 0.0
        if poses:
            self.publish_camera(poses)
        self.publish_carton_display(poses, now)
        # In moving mode, one permission covers feed, inspection, pickup and
        # placement. Only the stopped picker uses the station occupancy brake.
        belt_phase = self.moving_mode == "moving" or (
            self.moving_mode == "off" and not self.operation
            and (not self.quality_gate or self.approved_track is not None)
        )
        bypass = self.quality_gate and self.operation and self.operation[0] == "reject"
        enabled = bool(poses) and self.running and not self.reserved and not self.fault
        self.enable_belt.publish(Bool(data=bool(enabled and (belt_phase or bypass))))
        if self.quality_gate:
            self.reject_bypass.publish(Bool(data=bool(enabled and bypass)))
        if now >= self.next_inventory:
            self.publish_inventory(poses)
            self.next_inventory = now + 1.0
        if not poses:
            return
        if self.feeding:
            name, deadline = self.feeding
            if name in poses:
                self.feeding = None
            elif now > deadline:
                self.stop_fault(f"{name}: spawned carton not detected.")
                self.feeding = None
            return
        if self.pending_first_layer_fetch and not self.operation and not self.reserved:
            color, expected_pallet = self.pending_first_layer_fetch
            self.pending_first_layer_fetch = None
            error = self.fetch_blocker(color, poses)
            if error or self.pallet(color, poses) != expected_pallet:
                self.report_fetch("FAILED", detail=error or "Approved pallet changed.")
            else:
                self.begin_fetch(color, expected_pallet, poses)
                return
        if self.running and not self.operation and not self.reserved and not self.fault:
            active = any(name in self.carton_models and name not in self.done for name in poses)
            if (not active and self.pick.server_is_ready() and self.controller.server_is_ready()
                    and self.spawn.service_is_ready() and self.inspection_ready()):
                self.feed()
                return
        if bypass:
            _, name, track_id, label, deadline = self.operation
            pose = poses.get(name)
            # Verify the model inside the collection tray, below belt height.
            if (pose and abs(pose.position.x - 0.75) <= 0.22
                    and -2.10 <= pose.position.y <= -1.46
                    and 0.12 <= pose.position.z <= 0.32):
                self.done.add(name)
                self.collected_rejects.add(name)
                self.operation = None
                self.running = self.running and len(self.done) < self.target
                self.next_inventory = 0.0
                self.publish_reject(name, track_id, label, "collected")
            elif self.running and self.get_clock().now().nanoseconds > deadline:
                self.stop_fault(f"{name}: reject tray arrival not confirmed: {pose}.")
            return
        if self.operation and self.operation[0] == "placed":
            _, name, color, layer, column, deadline = self.operation
            pose = poses.get(name)
            x, y, _ = pallet_slot_pose(color, column, self.zones, 0.14)
            z = 0.15 + (layer + 0.5) * CARTON_SIZE[2]
            if (pose and hypot(pose.position.x - x, pose.position.y - y) < 0.018
                    and abs(pose.position.z - z) < 0.02):
                self.done.add(name)
                self.loaded[color].add(name)
                self.counts[color] += 1
                self.operation = None
                self.running = self.running and len(self.done) < self.target
                self.next_inventory = 0.0
                self.get_logger().info(f"{name}: confirmed on {color} pallet")
            elif now > deadline:
                self.stop_fault(f"{name}: placement not confirmed on the common pallet.")
        if self.moving_mode != "off":
            if not self.operation and self.running and not self.reserved and not self.fault:
                self.request_moving_trial(poses)
            return
        if (self.quality_gate and self.approved_track is None and not self.operation
                and self.running and not self.reserved and not self.fault):
            self.inspect_stopped_feed(poses)
            return
        if (self.operation or not self.running or self.reserved or self.fault
                or self.belt_stopped is None or now - self.belt_stopped < 0.6
                or not self.pick.server_is_ready()):
            return
        for name, pose in poses.items():
            if (name in self.done or name.removeprefix("box_") not in CARTON_SLOTS
                    or abs(pose.position.x - 0.75) > 0.20 or abs(pose.position.y) > 0.13
                    or abs(pose.position.z - 0.61) > 0.04):
                continue
            track_id = None
            if self.quality_gate:
                track_id = self.confirm_station_track(name, pose, poses, now)
                if track_id is None:
                    return
            self.request_pick(name, pose, poses, track_id)
            return

    def confirm_station_track(self, name, pose, poses, now):
        approved_name, approved_id = self.approved_track
        if self.station_track_deadline is None:
            self.station_track_deadline = now + 15.0
        if now > self.station_track_deadline:
            self.stop_fault(f"{name}: cannot confirm approved RGB track {approved_id} at station.")
            return None
        if name != approved_name or self.current_carton is None or self.current_carton[0] != name:
            return None
        active = [key for key, value in poses.items()
                  if key.startswith("box_") and key not in self.done
                  and abs(value.position.x - 0.75) <= 0.20
                  and -1.50 <= value.position.y <= 2.50
                  and abs(value.position.z - 0.61) <= 0.04]
        if active != [name]:
            self.station_candidate = None
            return None

        # Identity is checked against a settled model and frames received after
        # the stop. A slow renderer may publish less frequently than the timer.
        color = CARTON_SLOTS[name.removeprefix("box_")][0].upper()
        sim_ns = self.get_clock().now().nanoseconds
        matches = [
            (msg.track_id, msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec)
            for received, msg in self.detections.values()
            if self.belt_stopped <= received and now - received <= 1.5
            and msg.color == color and msg.header.frame_id == "world"
            and 0 <= sim_ns - (msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec) <= 350_000_000
            and hypot(msg.position.x - pose.position.x, msg.position.y - pose.position.y) <= 0.06
        ]
        if len(matches) != 1:
            if matches:
                self.station_candidate = None
            return None
        track_id, stamp = matches[0]
        if track_id == approved_id:
            return track_id
        previous = self.station_candidate
        if previous is not None and previous[0] == track_id and 0 < stamp - previous[1] <= 750_000_000:
            self.approved_track = (name, track_id)
            self.get_logger().info(f"STATION REASSOCIATED {name}: {approved_id} -> {track_id} (two RGB frames)")
            return track_id
        self.station_candidate = track_id, stamp
        return None

    def receive_quality(self, message):
        try:
            result = json.loads(message.data)
            stamp = int(result["stamp_ns"])
            key = (int(result["track_id"]), result["color"])
            if result["verdict"] not in ("pass", "reject", "hold"):
                return
            if self.moving_mode == "moving":
                # Give validated normal cartons more standby time for every
                # color. Keep defect confirmation inside the inspection area.
                upper_y = 0.97 if result["verdict"] == "pass" else 0.90
                if result.get("position_y", float("inf")) > upper_y:
                    return
            old = self.quality_results.get(key)
            if old is None or stamp > old[0]:
                # Count distinct frames for this carton. A hold or different
                # label breaks the sequence instead of inheriting a prior vote.
                agrees = (old is not None and stamp - old[0] <= 500_000_000
                          and result["verdict"] == old[1]["verdict"]
                          and result.get("label") == old[1].get("label"))
                self.quality_streaks[key] = self.quality_streaks.get(key, 0) + 1 if agrees else 1
                self.quality_results[key] = (stamp, result, monotonic())
        except (KeyError, TypeError, ValueError):
            return

    def quality_allows_pick(self, name, track):
        now = monotonic()
        if self.quality_started is None:
            self.quality_started = now
        stamp = track.header.stamp.sec * 10**9 + track.header.stamp.nanosec
        key = (track.track_id, track.color)
        cached = self.quality_results.get(key)
        if cached is not None:
            quality_stamp, result, received = cached
            # Weak dent predictions need more supporting frames before bypass.
            # A strong normal result resets the streak through receive_quality.
            score = result.get("confidence")
            weak_dent = (result["verdict"] == "reject" and result.get("label") == "dent"
                         and isinstance(score, (int, float)) and score < 0.35)
            required_streak = 5 if weak_dent else 3
            streak = self.quality_streaks.get(key, 0)
            if (streak >= required_streak and now - received <= 1.0
                    and abs(stamp - quality_stamp) <= 500_000_000):
                if result["verdict"] == "pass" and result.get("label") == "normal":
                    self.get_logger().info(f"QUALITY PASS: {name} track={track.track_id}")
                    return True
                if result["verdict"] == "reject" and result.get("label") in ("dent", "tear", "size_out_of_spec"):
                    self.get_logger().info(
                        f"QUALITY REJECT: {name} track={track.track_id} "
                        f"label={result['label']} confidence={score} frames={streak}"
                    )
                    self.route_reject(name, track.track_id, result["label"])
                    return False
        # Moving cartons use the upstream position limit, independent of
        # how fast Gazebo advances relative to wall time.
        if self.moving_mode == "off" and now - self.quality_started > 5.0:
            self.route_reject(name, track.track_id, "review_required")
        return False

    def publish_reject(self, name, track_id, label, stage):
        self.reject_event.publish(String(data=json.dumps({
            "model": name, "track_id": track_id, "label": label, "stage": stage,
        })))
        self.get_logger().info(f"QUALITY {stage.upper()}: {name} track={track_id} {label}")

    def route_reject(self, name, track_id, label):
        # The carton consumes one requested inspection slot only after collection.
        self.operation = ("reject", name, track_id, label,
                          self.get_clock().now().nanoseconds + 35_000_000_000)
        self.publish_reject(name, track_id, label, "bypass")

    def inspect_stopped_feed(self, poses):
        if self.current_carton is None:
            return
        name, _ = self.current_carton
        pose = poses.get(name)
        if pose is None or name in self.done:
            return
        color = CARTON_SLOTS[name.removeprefix("box_")][0].upper()
        now = monotonic()
        tracks = [msg for seen, msg in self.detections.values()
                  if now - seen < 0.30 and msg.color == color and msg.header.frame_id == "world"
                  and hypot(msg.position.x - pose.position.x, msg.position.y - pose.position.y) <= 0.04]
        if len(tracks) == 1:
            track = tracks[0]
            if self.quality_allows_pick(name, track):
                self.approved_track = (name, track.track_id)
        elif self.quality_started is not None and now - self.quality_started > 5.0:
            self.route_reject(name, None, "review_required")

    def request_moving_trial(self, poses):
        active = [name for name in poses if name in self.carton_models and name not in self.done]
        if len(active) != 1:
            return
        name = active[0]
        color = CARTON_SLOTS[name.removeprefix("box_")][0]
        pose = poses[name]
        if not self.pallet(color, poses) or self.counts[color] >= self.pallet_limit:
            return
        layer, column = divmod(self.counts[color], 4)
        slot_index = STACK_SLOT_INDICES[layer][column]
        now = monotonic()
        sim_now = self.get_clock().now().nanoseconds / 1e9
        fresh = []
        observations = []
        for received, msg in self.detections.values():
            if msg.color != color.upper() or msg.header.frame_id != "world":
                continue
            age = sim_now - msg.header.stamp.sec - msg.header.stamp.nanosec / 1e9
            if not 0 <= age <= 0.45 or now - received > 1.0:
                continue
            # Compare the model's current position with the capture-time
            # detection advanced by elapsed simulation time at belt speed.
            y_now = msg.position.y - 0.10 * age if self.moving_mode == "moving" else msg.position.y
            error = hypot(msg.position.x - pose.position.x, y_now - pose.position.y)
            observations.append((msg.track_id, round(age, 3), round(error, 3)))
            if 0.53 <= msg.position.y <= (1.15 if self.moving_mode == "moving" else 0.85):
                fresh.append((error, msg))
        if self.moving_mode == "moving" and pose.position.y < 0.55:
            # The arm needs the remaining belt travel to prepare the same
            # intercept. An unverified carton must never get a late pick goal.
            if self.quality_gate:
                nearest = min(fresh, key=lambda candidate: candidate[0], default=None)
                track_id = nearest[1].track_id if nearest and nearest[0] <= 0.04 else None
                streak = self.quality_streaks.get((track_id, color.upper()), 0)
                self.get_logger().warning(
                    f"{name}: moving inspection expired at y={pose.position.y:.3f}; "
                    f"RGB samples (id, age_s, error_m)={observations}; quality streak={streak}"
                )
                self.route_reject(name, track_id, "review_required")
            else:
                self.stop_fault(f"{name}: no RGB pick goal before the moving feed limit.")
            return
        if not fresh:
            return
        error, msg = min(fresh, key=lambda candidate: candidate[0])
        if error > 0.04:
            return
        # Model poses identify the carton and check placement; the action
        # carries the timestamp, coordinates and yaw from the RGB detector.
        if self.moving_mode == "shadow":
            target = pallet_slot_pose(color, 0, self.zones, 0.14)
            self.get_logger().info(f"SHADOW: {color} track={msg.track_id} slot=0 target={target} "
                                   f"rgb_y={msg.position.y:.3f}; no action sent")
            self.running = False
            return
        if not self.pick.server_is_ready():
            return
        if self.quality_gate and not self.quality_allows_pick(name, msg):
            return
        goal = PickPlace.Goal(color=color.upper(), track_id=msg.track_id, stop_and_pick=False,
                              slot_index=slot_index, pick_position=msg.position, pick_yaw=msg.yaw,
                              stamp=msg.header.stamp, belt_velocity=msg.velocity)
        self.operation = ("moving",)
        self.get_logger().info(f"MOVING: requested {name} track={msg.track_id} slot={slot_index}")
        self.send(self.pick, goal, lambda result: self.finish_pick(
            result, name, color, layer, column, moving_track=msg.track_id,
        ))

    def feed(self):
        available = [item for item in self.carton_models if item not in self.done]
        if self.moving_mode == "moving" or self.quality_gate or self.first_layer_dispatch:
            # Supply one carton at a time, cycling through colors while a pallet has space.
            preferred = ["blue", "red", "green", "yellow"]
            if self.target == 12:
                preferred = preferred * 2 + ["blue", "red", "yellow", "blue"]
            offset = len(self.done) % len(preferred)
            colors = preferred[offset:] + preferred[:offset]
            _, poses = self.snapshot
            available = [item for color in dict.fromkeys(colors)
                         if self.pallet(color, poses) and self.counts[color] < self.pallet_limit
                         for item in available if CARTON_SLOTS[item.removeprefix("box_")][0] == color]
        name = next(iter(available), None)
        if name is None:
            # Keep the requested batch active while awaiting a pallet exchange.
            if not self.first_layer_dispatch or all(name in self.done for name in self.carton_models):
                self.running = False
            return
        request = SpawnEntity.Request()
        entity = request.entity_factory
        if self.random_carton_masses:
            # Shuffle each group so all four masses appear without tying mass to color.
            if not self.remaining_masses:
                self.remaining_masses = list(self.carton_masses)
                shuffle(self.remaining_masses)
            mass_kg = self.remaining_masses.pop()
        else:
            mass_kg = self.carton_masses[len(self.done) % len(self.carton_masses)]
        sdf, applied_mass = carton_sdf_with_mass(self.carton_models[name], mass_kg)
        entity.name, entity.sdf, entity.relative_to = name, sdf, "world"
        entity.pose.position.x = 0.75
        if self.moving_mode == "moving":
            # Give RGB inspection and arm preparation more belt travel.
            entity.pose.position.y = 1.10 if self.quality_gate else 0.80
        else:
            entity.pose.position.y = 0.68 if self.quality_gate or self.moving_mode == "shadow" else 0.42
        entity.pose.position.z = 0.611
        entity.pose.orientation.z, entity.pose.orientation.w = sin(0.725), cos(0.725)
        self.feeding = (name, monotonic() + 12)
        self.quality_results.clear()
        self.quality_streaks.clear()
        self.quality_started = monotonic()
        self.approved_track = None
        self.station_track_deadline = None
        self.station_candidate = None
        self.current_carton = (name, applied_mass)
        self.carton_mass_by_name[name] = applied_mass
        self.spawn.call_async(request).add_done_callback(lambda future: self.feed_result(future, name))

    def feed_result(self, future, name):
        try:
            if future.result().success:
                return
        except Exception as error:
            self.get_logger().error(str(error))
        self.stop_fault("Gazebo rejected the next carton.")
        self.carton_mass_by_name.pop(name, None)
        self.feeding = None
        self.current_carton = None

    def request_pick(self, name, pose, poses, track_id=None):
        color = CARTON_SLOTS[name.removeprefix("box_")][0]
        if not self.pallet(color, poses) or self.counts[color] >= self.pallet_limit:
            self.get_logger().warn(f"{color}: fetch its loaded pallet before continuing.", throttle_duration_sec=5.0)
            return
        layer, column = divmod(self.counts[color], 4)
        point, q = pose.position, pose.orientation
        goal = PickPlace.Goal(color=color.upper(), stop_and_pick=True,
                              slot_index=STACK_SLOT_INDICES[layer][column])
        goal.pick_position.x, goal.pick_position.y = point.x, point.y
        goal.pick_position.z = point.z + CARTON_SIZE[2] / 2
        goal.pick_yaw = atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)) % pi
        goal.stamp = self.get_clock().now().to_msg()
        # Use a matching vision track when visible. The bench's validated
        # stopped pickup still locks onto the measured carton pose.
        fresh = [(hypot(msg.position.x-point.x, msg.position.y-point.y), msg.track_id)
                 for stamp, msg in self.detections.values()
                 if monotonic() - stamp < 1 and msg.color.upper() == color.upper()]
        if track_id is not None:
            goal.track_id = track_id
            self.get_logger().info(f"REFERENCE STOPPED PICK: {name} track={track_id}")
        elif fresh and min(fresh)[0] < 0.12:
            goal.track_id = min(fresh)[1]
        else:
            goal.track_id = -1
        self.started_stops += 1
        self.operation = ("pick",)
        self.send(self.pick, goal, lambda result: self.finish_pick(result, name, color, layer, column))

    def send(self, client, goal, callback, feedback=None):
        def accepted(future):
            try:
                handle = future.result()
                if not handle.accepted:
                    self.stop_fault("Action goal rejected.")
                    return
                handle.get_result_async().add_done_callback(finished)
            except Exception as error:
                self.stop_fault(str(error))

        def finished(future):
            try:
                callback(future.result().result)
            except Exception as error:
                self.stop_fault(str(error))

        client.send_goal_async(goal, feedback_callback=feedback).add_done_callback(accepted)

    def finish_pick(self, result, name, color, layer, column, moving_track=None):
        if result.success:
            self.operation = ("placed", name, color, layer, column, monotonic() + 5)
        elif moving_track is not None and self.quality_gate and result.error.startswith(MOVING_MISS_PREFIX):
            self.get_logger().warning(f"{name}: {result.error}")
            self.route_reject(name, moving_track, "moving_intercept_missed")
        else:
            self.stop_fault(f"{name}: {result.error}")

    def fetch_blocker(self, color, poses):
        pallet = self.pallet(color, poses)
        if (self.reserved or self.fetch_goal is not None or self.fault or not pallet or not self.counts[color]
                or not self.free_slots(poses) or not self.fetch.server_is_ready()
                or not self.park.service_is_ready()):
            return "No loaded pallet or free outbound slot, server unavailable, or cell busy."
        if self.first_layer_dispatch and self.counts[color] != 4:
            return "Wait until the first layer has four confirmed cartons."
        if int(pallet.rsplit("_", 1)[-1]) + 1 >= self.pallet_generations:
            return "The forklift has no replacement pallet generation for this zone."
        return None

    def begin_fetch(self, color, pallet, poses):
        self.reserved = color
        self.operation = ("fetch",)
        self.report_fetch("PARKING")
        self.publish_inventory(poses)
        self.park.call_async(Trigger.Request()).add_done_callback(
            lambda future: self.parked(future, color, pallet),
        )

    def fetch_service(self, color):
        def request(_, response):
            stamp, poses = self.snapshot
            if monotonic() - stamp > 1.5 or self.pending_first_layer_fetch:
                response.message = "World state is stale or a fetch is already queued."
                return response
            error = self.fetch_blocker(color, poses)
            if error or ((self.operation or self.feeding) and not self.first_layer_dispatch):
                response.message = error or "The sorting cell is busy."
                return response
            pallet = self.pallet(color, poses)
            self.fetch_job += 1
            self.fetch_state = {"job": self.fetch_job, "color": color.upper(), "pallet": pallet}
            # A confirmed pallet can wait for the in-flight pick to finish.
            # Recheck the pallet identity and outbound capacity at dispatch.
            if self.operation or self.feeding:
                self.pending_first_layer_fetch = (color, pallet)
                self.report_fetch("QUEUED")
                response.message = "Approved. Forklift will start once the current sorting operation finishes."
            else:
                self.begin_fetch(color, pallet, poses)
                response.message = "Reserved. Forklift will start after the arm parks."
            response.success = True
            return response
        return request

    def report_fetch(self, stage, **details):
        self.fetch_state.update(stage=stage, **details)
        self.fetch_status.publish(String(data=json.dumps(self.fetch_state)))

    def cancel_fetch(self, request, response):
        handle = self.fetch_goal
        if handle is None or bytes(handle.goal_id.uuid) != bytes(request.goal_info.goal_id.uuid):
            response.return_code = CancelGoal.Response.ERROR_UNKNOWN_GOAL_ID
            return response
        if self.fetch_state.get("stage") == "CANCEL_REQUESTED":
            response.return_code = CancelGoal.Response.ERROR_REJECTED
            return response
        handle.cancel_goal_async().add_done_callback(
            lambda future: self.fetch_cancel_reply(future, handle),
        )
        self.report_fetch("CANCEL_REQUESTED")
        response.return_code = CancelGoal.Response.ERROR_NONE
        response.goals_canceling = [request.goal_info]
        return response

    def fetch_cancel_reply(self, future, handle):
        if self.fetch_goal is not handle:
            return
        try:
            accepted = any(bytes(goal.goal_id.uuid) == bytes(handle.goal_id.uuid)
                           for goal in future.result().goals_canceling)
        except Exception:
            accepted = False
        if not accepted:
            self.report_fetch("CANCEL_REJECTED")

    def fetch_feedback(self, message):
        if (self.fetch_goal is None
                or bytes(message.goal_id.uuid) != bytes(self.fetch_goal.goal_id.uuid)
                or self.fetch_state.get("stage") == "CANCEL_REQUESTED"):
            return
        feedback = message.feedback
        self.report_fetch(feedback.stage, progress=feedback.progress)

    def release_sorting_zone(self, poses):
        if not self.first_layer_dispatch or self.fetch_state.get("stage") != "RETURN":
            return
        color = self.reserved
        forklift = poses.get("forklift")
        # The outbound and return corridor is west of the sorting cell.
        # Require grounded cargo at outbound before handing the zone back.
        if (not color or not forklift or forklift.position.x >= -4.0
                or len(self.forklift_stop) != 2 or any(self.forklift_stop.values())):
            return
        previous = self.fetch_state["pallet"]
        replacement = self.pallet(color, poses)
        if (not replacement or replacement == previous
                or not self.cargo_at_outbound(previous, self.dispatched_cartons, poses)):
            return
        self.clear_dispatched_inventory(color, poses)
        self.get_logger().info(f"{color}: sorting zone released during forklift return, new {replacement}")

    def parked(self, future, color, pallet):
        try:
            response = future.result()
            if not response.success:
                self.reserved = None
                raise RuntimeError(f"Arm park failed: {response.message}")
            self.report_fetch("STARTING")
            self.fetch.send_goal_async(
                FetchZone.Goal(color=color.upper()), feedback_callback=self.fetch_feedback,
            ).add_done_callback(lambda reply: self.fetch_accepted(reply, color, pallet))
        except Exception as error:
            self.report_fetch("FAILED", detail=str(error))
            self.stop_fault(str(error))

    def fetch_accepted(self, future, color, pallet):
        try:
            handle = future.result()
            if not handle.accepted:
                self.reserved = None
                raise RuntimeError("Forklift action goal rejected.")
            self.fetch_goal = handle
            self.dispatched_cartons = frozenset(self.loaded[color])
            self.report_fetch("ACCEPTED", goal_id=list(bytes(handle.goal_id.uuid)))
            handle.get_result_async().add_done_callback(
                lambda reply: self.fetch_finished(reply, color, pallet),
            )
        except Exception as error:
            self.report_fetch("FAILED", detail=str(error))
            self.stop_fault(str(error))

    def fetch_finished(self, future, color, pallet):
        self.fetch_goal = None
        try:
            outcome = future.result()
            if outcome.status == GoalStatus.STATUS_CANCELED:
                # Cancellation alone does not confirm where the pallet ended up.
                self.report_fetch("CANCELED", detail="팔레트 위치 확인 필요")
                self.stop_fault(f"{color}: canceled fetch requires physical handoff inspection.")
                return
            self.finish_fetch(outcome.result, color, pallet)
        except Exception as error:
            self.report_fetch("FAILED", detail=str(error))
            self.stop_fault(str(error))

    def finish_fetch(self, result, color, previous):
        stamp, poses = self.snapshot
        replacement = self.pallet(color, poses)
        cargo = self.dispatched_cartons
        if (not result.success or monotonic() - stamp > 1.5
                or not replacement or replacement == previous
                or cargo is None or not self.cargo_at_outbound(previous, cargo, poses)):
            self.report_fetch("FAILED", detail=result.error)
            self.stop_fault(f"{color}: forklift handoff requires inspection: {result.error}")
            return
        if self.reserved == color:
            self.clear_dispatched_inventory(color, poses)
        self.dispatched_cartons = None
        self.report_fetch("DONE", progress=1.0)
        self.get_logger().info(f"{color}: delivered {result.delivered_count}/{len(cargo)}, new {replacement}")

    def cargo_at_outbound(self, previous, cargo, poses):
        delivered = poses.get(previous)
        return delivered and abs(delivered.position.z) < 0.035 and any(
            hypot(delivered.position.x - x, delivered.position.y - y) < 0.28
            for x, y in self.outbound
        ) and all(
            name in poses
            and hypot(poses[name].position.x - delivered.position.x,
                      poses[name].position.y - delivered.position.y) < 0.32
            and poses[name].position.z - delivered.position.z > 0.17
            for name in cargo
        )

    def clear_dispatched_inventory(self, color, poses):
        self.counts[color] = 0
        for name in self.loaded[color]:
            self.carton_mass_by_name.pop(name, None)
        self.loaded[color].clear()
        self.reserved = None
        self.operation = None
        self.publish_inventory(poses)


def main():
    rclpy.init()
    node = FactorySortManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
