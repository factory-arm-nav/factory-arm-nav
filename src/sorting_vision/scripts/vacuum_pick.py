#!/usr/bin/env python3
"""Execute one stationary carton pick-and-place in the Gazebo sorting bench."""

from copy import deepcopy
import json
import math
import os
from pathlib import Path
from tempfile import mkdtemp
from threading import Event, Lock
from time import monotonic, sleep

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import AttachedCollisionObject, CollisionObject, Constraints, JointConstraint, MotionPlanRequest, PlanningSceneComponents, PositionConstraint, RobotTrajectory
from moveit_msgs.srv import ApplyPlanningScene, GetCartesianPath, GetMotionPlan, GetPlanningScene, GetPositionFK, GetPositionIK, GetStateValidity
from rclpy.action import ActionClient, ActionServer, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.serialization import deserialize_message, serialize_message
from ros_gz_interfaces.msg import LogicalCameraImage
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Bool, Empty, Float64, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from reach_check import PALLETS, bench_collision_scene, collision_box, goal_constraints


try:
    from factory_interfaces.action import PickPlace
    from factory_interfaces.msg import Inventory
except ModuleNotFoundError as exc:
    if exc.name != "factory_interfaces":
        raise
    PickPlace = Inventory = None

INVENTORY_COLORS = ("blue", "red", "green", "yellow")
CARTON_SLOTS = {
    color + (f"_{index + 1}" if index else ""): (color, *divmod(index, 4))
    for color in INVENTORY_COLORS
    for index in range(8)
}
STACK_SLOT_INDICES = ((0, 1, 2, 3), (6, 7, 8, 9))
GREEN_FIRST_TRANSFER_LIMIT = 2.10
# The short reference transfer samples are below 0.7 rad of wrist_3 travel.
MAX_TRANSFER_WRIST_TRAVEL = 1.0
MOVING_MISS_PREFIX = "MOVING_MISS_BEFORE_DESCENT: "


def pallet_slot_pose(color, column, pallets=PALLETS, spacing=0.155):
    x, y, yaw = pallets[color]
    # Pack four 130 mm carton widths along the deck, with 25 mm gaps.
    # Rotating the carton across the row keeps its outer slots in reach.
    along = (column - 1.5) * spacing
    return x + math.cos(yaw) * along, y + math.sin(yaw) * along, yaw + math.pi / 2


CARTON_SIZE = (0.20, 0.13, 0.12)
TRANSFER_TCP_Z = 0.96
SIDE_TRANSFER_TCP_Z = 0.90
SUCTION_GAP = 0.012
# The simulated fixed joint preserves the gap at attachment, so reserve it
# again at release to keep the carton bottom above the pallet deck.
PLACE_TCP_Z = 0.15 + CARTON_SIZE[2] + SUCTION_GAP + 0.014
PALLET_APPROACH_Z = 0.48
UR_JOINTS = (
    "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
    "wrist_1_joint", "wrist_2_joint", "wrist_3_joint",
)
# Reference bend for the front pick: elevated elbow, forearm reaching
# across the belt, and wrist turned down. IK still uses each measured carton.
FRONT_PICK_SEED = (-0.09, -1.49, 1.35, -1.44, -1.57, 0.03)
STARTUP_STAGE = "initialize above conveyor"
STARTUP_IK_REQUEST = "first startup /compute_ik request"
STARTUP_IK_TIMEOUT = f"Timed out waiting for {STARTUP_IK_REQUEST}."


def carton_pose(model, sensor_position):
    # The sensor looks straight down: its +X is world -Z and +Z is world +X.
    point, q = model.pose.position, model.pose.orientation
    c = math.sqrt(0.5)
    x, y, z, w = c * (q.x + q.z), c * (q.w + q.y), c * (q.z - q.x), c * (q.w - q.y)
    yaw = math.atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))
    return sensor_position.x + point.z, sensor_position.y + point.y, sensor_position.z - point.x, yaw


def await_result(future, timeout, operation="ROS response"):
    finished = Event()
    future.add_done_callback(lambda _: finished.set())
    if not finished.wait(timeout):
        raise RuntimeError(f"Timed out waiting for {operation}.")
    return future.result()


class TrajectoryTrackingError(RuntimeError):
    """The simulated joint controller stopped tracking the trajectory."""


class MotionPlanningError(RuntimeError):
    """MoveIt could not find a collision-free joint trajectory."""


class CartesianPlanningError(RuntimeError):
    """The requested straight Cartesian path could not be followed completely."""


class VacuumPick(Node):
    def __init__(self):
        super().__init__("sorting_vacuum_pick")
        self.arm_speed = self.declare_parameter("arm_speed", 0.42).value
        if not 0.05 <= self.arm_speed <= 0.42:
            raise ValueError("arm_speed must be between 0.05 and 0.42.")
        self.stopped_pick_speedup = self.declare_parameter("stopped_pick_speedup", 1.0).value
        if not 1.0 <= self.stopped_pick_speedup <= 2.0:
            raise ValueError("stopped_pick_speedup must be between 1.0 and 2.0.")
        self.retime_stopped_pick = False
        self.factory_mode = self.declare_parameter("factory_mode", False).value
        transfer_dir = self.declare_parameter("fixed_transfer_dir", "").value
        self.fixed_transfer_dir = Path(transfer_dir) if transfer_dir else None
        capture_dir = os.environ.get("SORTING_TRANSFER_CAPTURE_DIR")
        self.transfer_capture_dir = Path(capture_dir) if capture_dir else None
        self.transfer_capture = None
        if self.fixed_transfer_dir is not None and not self.factory_mode:
            raise ValueError("Fixed transfer recordings require their factory world.")
        self.suction_capacity_n = self.declare_parameter("suction_capacity_n", 0.0).value
        pressure_kpa = self.declare_parameter("suction_pressure_kpa", 0.0).value
        area_cm2 = self.declare_parameter("suction_effective_area_cm2", 0.0).value
        if not all(math.isfinite(value) and value >= 0 for value in (pressure_kpa, area_cm2)):
            raise ValueError("Suction pressure and effective area must be finite and nonnegative.")
        if bool(pressure_kpa) != bool(area_cm2) or (pressure_kpa and self.suction_capacity_n):
            raise ValueError("Set suction capacity or both pressure and effective area.")
        if pressure_kpa:
            # kPa × cm² converts to newtons with a factor of 0.1.
            self.suction_capacity_n = pressure_kpa * area_cm2 * 0.1
        self.suction_safety_factor = self.declare_parameter("suction_safety_factor", 2.0).value
        if not math.isfinite(self.suction_capacity_n) or self.suction_capacity_n < 0:
            raise ValueError("suction_capacity_n must be nonnegative and finite.")
        if not math.isfinite(self.suction_safety_factor) or self.suction_safety_factor < 1:
            raise ValueError("suction_safety_factor must be finite and at least 1.")
        if self.suction_capacity_n and not self.factory_mode:
            raise ValueError("Suction capacity checks require the factory carton's mass report.")
        self.suction_carton = (None, None)
        if self.factory_mode:
            weight_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.suction_display = self.create_publisher(String, "~/suction_check", weight_qos)
            self.create_subscription(String, "/sort_manager/current_carton", self.read_carton_mass, weight_qos)
        self.pallets = PALLETS
        self.slot_spacing = 0.155
        if self.factory_mode:
            config = Path(get_package_share_directory("factory_gazebo")) / "config/zone_poses.yaml"
            zones = yaml.safe_load(config.read_text())["pallets"]
            self.pallets = {
                color.lower(): tuple(zone["center"][axis] for axis in ("x", "y", "yaw"))
                for color, zone in zones.items()
            }
            self.slot_spacing = 0.14
        self.operation_lock = Lock()
        self.busy = False
        self.fault = False
        self.states = {}
        self.station = None
        self.cartons = None
        self.belt = None
        self.attach = {}
        self.detach = {}
        self.completed = set()
        self.planning_carton_attached = False
        self.planning_carton_names = set()
        self.arm_clear = self.create_publisher(Bool, "/sorting_bench/arm_clear", 10)
        for slot in CARTON_SLOTS:
            prefix = f"/sorting_vacuum/{slot}"
            self.attach[slot] = self.create_publisher(Empty, f"{prefix}/attach", 10)
            self.detach[slot] = self.create_publisher(Empty, f"{prefix}/detach", 10)
            self.create_subscription(
                String, f"{prefix}/state",
                lambda message, name=slot: self.states.update({name: message.data}), 10,
            )
        self.create_subscription(
            LogicalCameraImage, "/sorting_bench/pick_presence",
            self.receive_station, qos_profile_sensor_data,
        )
        self.create_subscription(
            LogicalCameraImage, "/sorting_bench/carton_scene",
            self.receive_cartons, qos_profile_sensor_data,
        )
        self.create_subscription(Float64, "/conveyor/cmd_vel", self.receive_speed, 10)
        self.joint_sample = None
        self.create_subscription(JointState, "/joint_states", self.receive_joints,
                                 qos_profile_sensor_data)
        self.scene = self.create_client(ApplyPlanningScene, "/apply_planning_scene")
        self.plan = self.create_client(GetMotionPlan, "/plan_kinematic_path")
        audit_dir = os.environ.get("SORTING_TRANSFER_AUDIT_DIR")
        self.audit_dir = Path(audit_dir) if audit_dir else None
        self.audit_scene = (
            self.create_client(GetPlanningScene, "/get_planning_scene") if self.audit_dir else None
        )
        self.ik = self.create_client(GetPositionIK, "/compute_ik")
        self.fk = self.create_client(GetPositionFK, "/compute_fk")
        self.cartesian = self.create_client(GetCartesianPath, "/compute_cartesian_path")
        if self.fixed_transfer_dir is not None:
            self.state_validity = self.create_client(GetStateValidity, "/check_state_validity")
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.execute = ActionClient(self, ExecuteTrajectory, "/execute_trajectory")
        # Keep transport callbacks responsive while a pick service waits for MoveIt.
        self.pick_group = MutuallyExclusiveCallbackGroup()
        if self.factory_mode:
            self.create_service(Trigger, "~/park", self.park, callback_group=self.pick_group)
            self.create_service(Trigger, "~/initialize", self.initialize_factory_arm,
                                callback_group=self.pick_group)
        else:
            self.create_service(Trigger, "~/pick", self.pick, callback_group=self.pick_group)
        self.create_service(Trigger, "~/preview_approach", self.preview_approach,
                            callback_group=self.pick_group)
        self.create_service(Trigger, "~/check_belt_sync", self.check_belt_sync,
                            callback_group=self.pick_group)
        self.create_timer(0.1, self.publish_clear,
                          clock=Clock(clock_type=ClockType.STEADY_TIME) if self.factory_mode else None)
        self.inventory_output = None
        if PickPlace is not None:
            if not self.factory_mode:
                self.inventory_output = self.create_publisher(
                    Inventory, "/inventory", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
                )
            self.shared_pick = ActionServer(
                self, PickPlace, "/arm/pick_place", execute_callback=self.execute_shared_pick,
                goal_callback=self.accept_shared_pick, callback_group=self.pick_group,
            )
            self.create_timer(1.0, self.publish_inventory)
            self.publish_inventory()
        else:
            self.get_logger().info("factory_interfaces unavailable; using standalone bench services.")

    def publish_inventory(self):
        if self.inventory_output is None:
            return
        completed = self.completed.copy()
        message = Inventory()
        message.header.frame_id = "world"
        message.header.stamp = self.get_clock().now().to_msg()
        message.counts = [
            sum(slot in completed for slot, (base, _, _) in CARTON_SLOTS.items() if base == color)
            for color in INVENTORY_COLORS
        ]
        message.pallet_present = [True] * 4
        message.outbound_free = 4
        message.processed = len(completed)
        message.target = len(CARTON_SLOTS)
        message.sort_state = (
            "PAUSED" if self.fault else "DONE" if message.processed == message.target
            else "RUNNING" if self.busy else "IDLE"
        )
        self.inventory_output.publish(message)

    def accept_shared_pick(self, request):
        # The bench uses four bench positions on each of the two levels.
        if (not request.stop_and_pick or not any(request.slot_index in layer for layer in STACK_SLOT_INDICES)
                or request.color not in {color.upper() for color in INVENTORY_COLORS}
                or self.fault or self.operation_lock.locked()):
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def execute_shared_pick(self, goal):
        response = self.pick(None, Trigger.Response(), goal=goal)
        result = PickPlace.Result(success=response.success)
        if response.success:
            goal.succeed()
        else:
            result.error = response.message
            goal.abort()
        return result

    @staticmethod
    def feedback(goal, stage):
        if goal is not None:
            goal.publish_feedback(PickPlace.Feedback(stage=stage))

    def receive_station(self, message):
        self.station = (monotonic(), message)

    def receive_cartons(self, message):
        self.cartons = (monotonic(), message)

    def receive_speed(self, message):
        if self.belt is None or self.belt[1] != message.data:
            self.belt = (monotonic(), message.data)

    def publish_clear(self):
        # DetachableJoint attaches existing models at startup. Release each
        # initial carton before the conveyor receives permission to move.
        if self.factory_mode:
            active = ({item.name.removeprefix("box_") for item in self.cartons[1].model}
                      if self.cartons is not None else set())
            slots = (active & CARTON_SLOTS.keys()) - self.completed
        else:
            slots = CARTON_SLOTS
        if not self.busy and not self.fault and (self.factory_mode or not self.completed):
            for slot in slots:
                if self.states.get(slot) != "detached":
                    self.detach[slot].publish(Empty())
        ready = bool(slots) and all(self.states.get(slot) == "detached" for slot in slots)
        self.arm_clear.publish(Bool(data=ready and not self.busy and not self.fault))

    def target(self):
        if self.station is None or monotonic() - self.station[0] > 1.5:
            raise RuntimeError("Waiting for the station sensor.")
        if self.belt is None or self.belt[1] != 0.0 or monotonic() - self.belt[0] < 0.4:
            raise RuntimeError("Wait for the conveyor to stop at the pick position.")
        _, message = self.station
        for model in message.model:
            slot = model.name.removeprefix("box_")
            if model.name != f"box_{slot}" or slot not in CARTON_SLOTS or slot in self.completed:
                continue
            point = model.pose.position
            if abs(point.y) > 0.13 or abs(point.z) > 0.20 or abs(point.x - 0.41) > 0.04:
                continue
            x, y, center_z, yaw = carton_pose(model, message.pose.position)
            return slot, (x, y, center_z + CARTON_SIZE[2] / 2, yaw % math.pi)
        raise RuntimeError("No unprocessed carton is in the pick zone.")

    def receive_joints(self, message):
        joints = dict(zip(message.name, message.position))
        if all(name in joints for name in UR_JOINTS):
            self.joint_sample = monotonic(), tuple(joints[name] for name in UR_JOINTS)

    def pose_ik_request(self, x, y, z, yaw, seed):
        request = GetPositionIK.Request()
        ik = request.ik_request
        ik.group_name = "ur_manipulator"
        ik.ik_link_name = "tool0"
        ik.pose_stamped.header.frame_id = "world"
        ik.pose_stamped.pose = goal_constraints(
            x, y, z, yaw,
        ).position_constraints[0].constraint_region.primitive_poses[0]
        ik.robot_state.joint_state.name = list(UR_JOINTS)
        ik.robot_state.joint_state.position = list(seed)
        # Retain the attached carton in collision checks.
        ik.robot_state.is_diff = True
        ik.avoid_collisions = True
        ik.timeout.nanosec = 250_000_000
        return request

    def front_pick_goal(self, x, y, z, yaw, startup=False):
        # Keep the existing front-pick bend and try the symmetric wrist angle.
        request = self.pose_ik_request(x, y, z, yaw + math.pi, FRONT_PICK_SEED)
        ik = request.ik_request
        if startup:
            self.get_logger().info("UR10e startup: requesting /compute_ik.")
        result = await_result(self.ik.call_async(request), 5.0, STARTUP_IK_REQUEST if startup else "ROS response")
        if startup:
            self.get_logger().info(f"UR10e startup: /compute_ik returned {result.error_code.val}.")
        if result.error_code.val != 1:
            # The cups have 180-degree symmetry. Keep the contact plane
            # facing down while searching the other wrist orientation.
            ik.pose_stamped.pose = goal_constraints(
                x, y, z, yaw,
            ).position_constraints[0].constraint_region.primitive_poses[0]
            ik.robot_state.joint_state.position[-1] = math.pi
            result = await_result(self.ik.call_async(request), 5.0,
                                  "startup alternate /compute_ik response" if startup else "ROS response")
            if result.error_code.val != 1:
                return None
        joints = dict(zip(result.solution.joint_state.name, result.solution.joint_state.position))
        return self.joint_goal(joints)

    @staticmethod
    def joint_goal(joints):
        return Constraints(joint_constraints=[
            JointConstraint(joint_name=name, position=joints[name],
                            tolerance_above=0.004, tolerance_below=0.004, weight=1.0)
            for name in UR_JOINTS
        ])

    def nearby_joint_goals(self, x, y, z, yaw, wrist_limit=None):
        sample = self.joint_sample
        if sample is None or monotonic() - sample[0] > 1.5:
            return []
        seed = sample[1]
        candidates = []
        for angle in (yaw, yaw + math.pi):
            request = self.pose_ik_request(x, y, z, angle, seed)
            result = await_result(self.ik.call_async(request), 5.0)
            if result.error_code.val == 1:
                state = result.solution.joint_state
                joints = dict(zip(state.name, state.position))
                if all(name in joints for name in UR_JOINTS):
                    if (wrist_limit is not None
                            and abs(joints["wrist_3_joint"] - seed[UR_JOINTS.index("wrist_3_joint")]) > wrist_limit):
                        continue
                    # Compare actual controller angles. Wrapping the difference
                    # would hide a full wrist revolution in a joint goal.
                    distance = math.dist(seed, tuple(joints[name] for name in UR_JOINTS))
                    candidates.append((distance, self.joint_goal(joints)))
        candidates.sort(key=lambda candidate: candidate[0])
        return [goal for _, goal in candidates]

    def rear_waypoint_yaw(self, side_y, fallback):
        try:
            current = self.tf.lookup_transform("world", "tool0", rclpy.time.Time()).transform
        except TransformException:
            return fallback
        # Turn the cup frame by the base-relative sweep to the side waypoint.
        # This keeps the wrist's heading relative to the shoulder on the detour.
        q = current.rotation
        tool_yaw = 2 * math.atan2(q.y, q.x)
        start_angle = math.atan2(current.translation.y, current.translation.x)
        return tool_yaw + math.remainder(math.copysign(math.pi / 2, side_y) - start_angle, math.tau)

    def move(self, stage, x, y, z, yaw, keep_above=False, front_pick=False, descent_z=None,
             prefer_nearby_ik=False, stop_on_tracking_error=False, short_wrist_target=None,
             constrain_wrist_search=True):
        self.get_logger().info(stage)
        preferred = self.front_pick_goal(x, y, z, yaw, startup=stage == STARTUP_STAGE) if front_pick else None
        goals = [preferred] if preferred is not None else [
            goal_constraints(x, y, z, yaw), goal_constraints(x, y, z, yaw + math.pi),
        ]
        if prefer_nearby_ik:
            wrist_limit = short_wrist_target
            if wrist_limit is None and "transfer" in stage:
                wrist_limit = MAX_TRANSFER_WRIST_TRAVEL
            for joint_goal in self.nearby_joint_goals(x, y, z, yaw, wrist_limit):
                try:
                    self.plan_and_move(stage, [joint_goal], self.arm_speed, keep_above,
                                       descent_z, single_attempt=True,
                                       short_wrist_target=short_wrist_target,
                                       constrain_wrist_search=constrain_wrist_search)
                except MotionPlanningError:
                    continue
                except TrajectoryTrackingError:
                    if stop_on_tracking_error:
                        raise
                    # The controller stopped. Replan from current feedback.
                    break
                self.get_logger().info(f"{stage}: used nearby joint goal")
                return
        try:
            self.plan_and_move(stage, goals, self.arm_speed, keep_above, descent_z,
                               short_wrist_target=short_wrist_target,
                               constrain_wrist_search=constrain_wrist_search)
        except TrajectoryTrackingError:
            if stop_on_tracking_error:
                raise
            # Replan from the measured pose at a lower speed after a controller abort.
            self.get_logger().warning(f"{stage}: replanning at lower speed.")
            self.plan_and_move(stage, goals, min(0.13, self.arm_speed), keep_above, descent_z,
                               short_wrist_target=short_wrist_target,
                               constrain_wrist_search=constrain_wrist_search)

    def plan_and_move(self, stage, goals, speed, keep_above, descent_z, single_attempt=False,
                      short_wrist_target=None, constrain_wrist_search=True):
        request = GetMotionPlan.Request()
        request.motion_plan_request = MotionPlanRequest(
            group_name="ur_manipulator", allowed_planning_time=5.0, num_planning_attempts=3,
            max_velocity_scaling_factor=speed,
            max_acceleration_scaling_factor=0.30 if speed >= 0.24 else 0.15,
            goal_constraints=goals,
        )
        request.motion_plan_request.start_state.is_diff = True
        if keep_above:
            # Constrain the entire transfer, so OMPL cannot dip the held carton
            # back through the row even though both endpoints are high.
            height = PositionConstraint(link_name="tool0", weight=1.0)
            height.header.frame_id = "world"
            height.constraint_region.primitives = [
                SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[4.0, 4.0, 1.10]),
            ]
            ceiling = Pose()
            ceiling.position.z = 1.45
            ceiling.orientation.w = 1.0
            height.constraint_region.primitive_poses = [ceiling]
            request.motion_plan_request.path_constraints = Constraints(position_constraints=[height])

        wrist_limit = MAX_TRANSFER_WRIST_TRAVEL if short_wrist_target is None else short_wrist_target
        if "transfer" in stage and constrain_wrist_search:
            sample = self.joint_sample
            if sample is None or monotonic() - sample[0] > 1.5:
                raise MotionPlanningError(f"{stage}: current wrist angle unavailable.")
            # Bound the planner's search around the measured wrist angle.
            # The cumulative check below still rejects repeated backtracking.
            wrist = JointConstraint(
                joint_name="wrist_3_joint",
                position=sample[1][UR_JOINTS.index("wrist_3_joint")],
                tolerance_above=wrist_limit, tolerance_below=wrist_limit, weight=1.0,
            )
            request.motion_plan_request.path_constraints.joint_constraints.append(wrist)

        # OMPL can resolve equivalent tool orientations using very different
        # joint paths. Prefer less actual joint travel, including full wrist
        # turns, while keeping the same collision and height constraints.
        candidates = []
        rejected_wrist = 0
        rejected_descent = 0
        startup = stage == STARTUP_STAGE
        for _ in range(1 if single_attempt else (4 if descent_z is not None else 3)):
            if startup:
                self.get_logger().info("UR10e startup: requesting /plan_kinematic_path.")
            plan = await_result(self.plan.call_async(request), 9.0,
                                "startup motion plan response" if startup else "ROS response").motion_plan_response
            if startup:
                self.get_logger().info(f"UR10e startup: motion planner returned {plan.error_code.val}.")
            if plan.error_code.val == 1 and plan.trajectory.joint_trajectory.points:
                # Retry a plan to the same waypoint if it would exceed the
                # existing cumulative wrist limit. The execution guard remains.
                if "transfer" in stage and not self.transfer_wrist_allowed(plan.trajectory, wrist_limit):
                    rejected_wrist += 1
                    self.get_logger().info(
                        f"{stage}: skipping wrist travel {self.wrist_travel(plan.trajectory):.3f} rad "
                        f"(limit {wrist_limit:.2f} rad)")
                    continue
                if descent_z is not None and not self.can_descend(plan.trajectory, descent_z):
                    rejected_descent += 1
                    self.get_logger().info(f"{stage}: skipping endpoint without a straight descent")
                    continue
                if short_wrist_target is not None:
                    # The fallback has a checked short-wrist plan to the
                    # same waypoint. Avoid waiting for a second OMPL sample.
                    candidates = [plan]
                    self.get_logger().info(f"{stage}: short wrist plan ready")
                    break
                candidates.append(plan)
                if len(candidates) == 2:
                    break
        if not candidates:
            filters = f"wrist rejections={rejected_wrist}, descent rejections={rejected_descent}"
            raise MotionPlanningError(
                f"{stage}: no acceptable plan (last MoveIt code {plan.error_code.val}; {filters})."
            )
        selected = min(candidates, key=lambda candidate: self.joint_travel(candidate.trajectory))
        if len(candidates) == 2:
            scores = ", ".join(f"{self.joint_travel(item.trajectory):.2f}" for item in candidates)
            self.get_logger().info(f"{stage}: candidate joint travel [{scores}] rad")
        snapshot = self.capture_transfer_plan(stage, request, selected)
        self.run_trajectory(stage, selected.trajectory)
        if snapshot is not None:
            try:
                # An accepted plan is a reference only after execution finishes successfully.
                (snapshot / "executed").touch()
            except OSError as error:
                self.get_logger().warning(f"Could not mark transfer audit as executed: {error}")

    def capture_transfer_plan(self, stage, request, selected):
        if self.audit_scene is None or "transfer" not in stage:
            return None
        try:
            # Record the selected start state and collision scene so an offline replay
            # never relies on the arm's current pose or the next box on the belt.
            query = GetPlanningScene.Request()
            components = PlanningSceneComponents
            query.components.components = (
                components.SCENE_SETTINGS | components.ROBOT_STATE | components.ROBOT_STATE_ATTACHED_OBJECTS
                | components.WORLD_OBJECT_GEOMETRY | components.TRANSFORMS
                | components.ALLOWED_COLLISION_MATRIX | components.LINK_PADDING_AND_SCALING
            )
            scene = await_result(self.audit_scene.call_async(query), 2.0).scene
            # Copy the request before replacing its relative start state with the planner's measured start.
            replay = deepcopy(request)
            replay.motion_plan_request.start_state = selected.trajectory_start
            replay.motion_plan_request.start_state.is_diff = False
            self.audit_dir.mkdir(parents=True, exist_ok=True)
            snapshot = Path(mkdtemp(prefix="transfer-", dir=self.audit_dir))
            (snapshot / "stage.txt").write_text(stage + "\n")
            (snapshot / "request.cdr").write_bytes(serialize_message(replay))
            (snapshot / "scene.cdr").write_bytes(serialize_message(scene))
            (snapshot / "trajectory.cdr").write_bytes(serialize_message(selected.trajectory))
            self.get_logger().info(f"Recorded transfer for plan-only audit: {snapshot}")
            return snapshot
        except (OSError, RuntimeError) as error:
            self.get_logger().warning(f"Could not record transfer audit: {error}")
            return None

    def can_descend(self, trajectory, tcp_z):
        joints = trajectory.joint_trajectory
        fk = GetPositionFK.Request()
        fk.header.frame_id = "world"
        fk.fk_link_names = ["tool0"]
        # Keep the attached carton from the planning scene while checking
        # straight descent from the transfer's predicted final joint pose.
        fk.robot_state.is_diff = True
        fk.robot_state.joint_state.name = list(joints.joint_names)
        fk.robot_state.joint_state.position = list(joints.points[-1].positions)
        result = await_result(self.fk.call_async(fk), 5.0)
        if result.error_code.val != 1 or not result.pose_stamped:
            return False
        waypoint = result.pose_stamped[0].pose
        q = waypoint.orientation
        waypoint.position.z = tcp_z - 0.070 * (1 - 2 * (q.x*q.x + q.y*q.y))
        try:
            self.cartesian_plan("transfer descent check", waypoint, fk.robot_state)
        except CartesianPlanningError as error:
            self.get_logger().info(str(error))
            return False
        return True

    @staticmethod
    def joint_travel(trajectory):
        points = trajectory.joint_trajectory.points
        return sum(
            math.dist(previous.positions, current.positions)
            for previous, current in zip(points, points[1:])
        )

    def vertical(self, stage, tcp_z, tcp_xy=None):
        self.get_logger().info(stage)
        try:
            transform = self.tf.lookup_transform("world", "tool0", rclpy.time.Time())
        except TransformException as error:
            raise RuntimeError(f"{stage}: {error}") from error
        # Preserve the current wrist orientation during the straight approach
        # or retreat. The tool must not flip between equivalent yaw angles.
        position = transform.transform.translation
        waypoint = Pose()
        waypoint.position.x, waypoint.position.y = position.x, position.y
        waypoint.orientation = q = transform.transform.rotation
        # Plan in tool0, but center the actual cup plane. A slightly tilted
        # wrist shifts the TCP sideways as well as vertically.
        axis = (2 * (q.x*q.z + q.w*q.y), 2 * (q.y*q.z - q.w*q.x),
                1 - 2 * (q.x*q.x + q.y*q.y))
        waypoint.position.z = tcp_z - 0.070 * axis[2]
        if tcp_xy is not None:
            waypoint.position.x = tcp_xy[0] - 0.070 * axis[0]
            waypoint.position.y = tcp_xy[1] - 0.070 * axis[1]
        self.run_trajectory(stage, self.cartesian_plan(stage, waypoint))

    def straight_transfer(self, stage, x, y, z, yaw, allow_half_turn=True,
                          descent_z=None, max_travel=None, wrist_limit=MAX_TRANSFER_WRIST_TRAVEL):
        # Keep the clearance height and evaluate both equivalent cup
        # directions by joint travel, even if one turns the tool farther.
        try:
            current = self.tf.lookup_transform("world", "tool0", rclpy.time.Time()).transform
        except TransformException:
            return False
        if current.translation.z < z + 0.070 - 0.005:
            return False
        paths = []
        for direction in ((yaw, yaw + math.pi) if allow_half_turn else (yaw,)):
            goal = goal_constraints(x, y, z, direction)
            waypoint = goal.position_constraints[0].constraint_region.primitive_poses[0]
            try:
                path = self.cartesian_plan(stage, waypoint)
            except CartesianPlanningError as error:
                self.get_logger().info(str(error))
                continue
            if not self.transfer_wrist_allowed(path, wrist_limit):
                continue
            if max_travel is not None and self.joint_travel(path) > max_travel:
                continue
            if descent_z is not None and not self.can_descend(path, descent_z):
                continue
            paths.append(path)
        if not paths:
            return False
        trajectory = min(paths, key=self.joint_travel if max_travel is not None else self.wrist_travel)
        if max_travel is not None:
            self.get_logger().info(f"{stage}: selected path travel {self.joint_travel(trajectory):.2f} rad")
        self.get_logger().info(f"{stage}: executing straight path at clearance height")
        try:
            self.run_trajectory(stage, trajectory)
        except TrajectoryTrackingError as error:
            # Replan from the measured pose if the controller aborted the
            # straight move while the carton is still attached.
            self.get_logger().warning(str(error))
            return False
        return True

    def cartesian_plan(self, stage, waypoint, start_state=None):
        request = GetCartesianPath.Request(
            group_name="ur_manipulator", link_name="tool0", waypoints=[waypoint],
            max_step=0.006, avoid_collisions=True, revolute_jump_threshold=0.30,
            max_velocity_scaling_factor=min(0.35, self.arm_speed),
            max_acceleration_scaling_factor=0.30,
        )
        request.header.frame_id = "world"
        if start_state is not None:
            request.start_state = start_state
        request.start_state.is_diff = True
        plan = await_result(self.cartesian.call_async(request), 9.0)
        if plan.error_code.val != 1 or plan.fraction < 0.999:
            if self.audit_scene is not None and stage in ("transfer descent check", "lower above pallet", "place"):
                self.audit_descent_failure(stage, request, plan)
            raise CartesianPlanningError(f"{stage}: Cartesian path fraction {plan.fraction:.2f}, code {plan.error_code.val}.")
        return plan.solution

    def audit_descent_failure(self, stage, request, plan):
        # Save the exact planning inputs for inspection without moving the arm.
        try:
            query = GetPlanningScene.Request()
            flags = PlanningSceneComponents
            query.components.components = (
                flags.ROBOT_STATE | flags.ROBOT_STATE_ATTACHED_OBJECTS | flags.WORLD_OBJECT_GEOMETRY
                | flags.TRANSFORMS | flags.ALLOWED_COLLISION_MATRIX | flags.LINK_PADDING_AND_SCALING
            )
            scene = await_result(self.audit_scene.call_async(query), 2.0).scene
            self.audit_dir.mkdir(parents=True, exist_ok=True)
            snapshot = Path(mkdtemp(prefix="descent-", dir=self.audit_dir))
            (snapshot / "stage.txt").write_text(f"{stage}\nfraction={plan.fraction:.6f}\n")
            (snapshot / "request.cdr").write_bytes(serialize_message(request))
            (snapshot / "response.cdr").write_bytes(serialize_message(plan))
            (snapshot / "scene.cdr").write_bytes(serialize_message(scene))
            self.get_logger().info(f"{stage}: recorded incomplete descent at {snapshot}")
        except (OSError, RuntimeError) as error:
            self.get_logger().warning(f"{stage}: could not record descent audit: {error}")

    @staticmethod
    def wrist_travel(trajectory):
        joints = trajectory.joint_trajectory
        wrist = joints.joint_names.index("wrist_3_joint")
        return sum(abs(a.positions[wrist] - b.positions[wrist])
                   for a, b in zip(joints.points, joints.points[1:]))

    def fixed_transfer_file(self, color, layer, column):
        if self.fixed_transfer_dir is None:
            return None
        path = self.fixed_transfer_dir / f"{color}_l{layer}_c{column}.cdr"
        if path.is_file():
            return path
        segments = path.with_suffix(".segments.json")
        if segments.is_file():
            return segments
        if self.transfer_capture_dir is None:
            raise RuntimeError(f"No saved transfer for {color} layer={layer} column={column}.")

    def save_transfer_capture(self, color, layer, column, segments):
        stem = f"{color}_l{layer}_c{column}"
        directory = self.transfer_capture_dir
        directory.mkdir(parents=True, exist_ok=True)
        files = []
        for index, data in enumerate(segments):
            path = directory / f"{stem}.segment{index}.cdr"
            path.write_bytes(data)
            files.append(path.name)
        manifest = directory / f"{stem}.segments.json"
        temporary = manifest.with_suffix(".tmp")
        temporary.write_text(json.dumps({"segments": files}, indent=2) + "\n")
        temporary.replace(manifest)

    def replay_transfer_path(self, path, x, y, z, color=None, final_wrist_limit=0.12):
        if path.suffix == ".cdr":
            if color == "red":
                self.check_recorded_wrist_limit(path, final_wrist_limit)
            self.replay_fixed_transfer(path, x, y, z)
            return
        names = json.loads(path.read_text())["segments"]
        if not names or any(Path(name).name != name for name in names):
            raise RuntimeError(f"{path.name}: invalid transfer manifest.")
        if color == "red":
            # Reject the whole saved routine before starting its side move.
            for index, name in enumerate(names):
                limit = final_wrist_limit if index == len(names) - 1 else 0.11
                self.check_recorded_wrist_limit(path.parent / name, limit)
        for index, name in enumerate(names):
            endpoint = (x, y, z) if index == len(names) - 1 else (None, None, None)
            self.replay_fixed_transfer(path.parent / name, *endpoint)

    def check_recorded_wrist_limit(self, path, limit):
        trajectory = deserialize_message(path.read_bytes(), RobotTrajectory)
        if not self.transfer_wrist_allowed(trajectory, limit):
            raise RuntimeError(
                f"{path.name}: wrist travel {self.wrist_travel(trajectory):.3f} rad "
                f"exceeds the {limit:.2f} rad limit.")

    def replay_fixed_transfer(self, path, x, y, z):
        trajectory = deserialize_message(path.read_bytes(), RobotTrajectory)
        joints = trajectory.joint_trajectory
        if set(joints.joint_names) != set(UR_JOINTS) or len(joints.joint_names) != len(UR_JOINTS):
            raise RuntimeError(f"{path.name}: unexpected joint names.")
        if not joints.points or not self.transfer_wrist_allowed(trajectory):
            raise RuntimeError(f"{path.name}: invalid or excessive wrist travel.")
        sample = self.joint_sample
        if sample is None or monotonic() - sample[0] > 1.5:
            raise RuntimeError("Current joints are unavailable for fixed transfer.")
        actual = dict(zip(UR_JOINTS, sample[1]))
        start = [actual[name] for name in joints.joint_names]
        start_error = max(abs(a - b) for a, b in zip(start, joints.points[0].positions))
        if start_error > 0.04:
            raise RuntimeError(f"{path.name}: saved start differs by {start_error:.3f} rad.")

        # Check the existing recording in the live scene without asking
        # MoveIt to solve a replacement trajectory.
        fk = GetPositionFK.Request()
        fk.header.frame_id = "world"
        fk.fk_link_names = ["gripper_tcp"]
        fk.robot_state.is_diff = True
        fk.robot_state.joint_state.name = list(joints.joint_names)
        fk.robot_state.joint_state.position = list(joints.points[-1].positions)
        end = await_result(self.fk.call_async(fk), 5.0)
        if end.error_code.val != 1 or not end.pose_stamped:
            raise RuntimeError("Fixed transfer endpoint could not be checked.")
        target = end.pose_stamped[0].pose.position
        if x is not None and math.dist((x, y, z), (target.x, target.y, target.z)) > 0.018:
            raise RuntimeError(f"{path.name}: saved endpoint differs from this pallet slot.")

        request = GetStateValidity.Request(group_name="ur_manipulator")
        request.robot_state.is_diff = True
        request.robot_state.joint_state.name = list(joints.joint_names)
        for point in joints.points:
            request.robot_state.joint_state.position = list(point.positions)
            result = await_result(self.state_validity.call_async(request), 2.0)
            if not result.valid:
                raise RuntimeError(f"{path.name}: a saved waypoint is invalid in the current scene.")
        self.get_logger().info(f"fixed transfer: replaying {path.name}, start error {start_error:.3f} rad")
        self.run_trajectory("fixed transfer", trajectory)

    def transfer_wrist_allowed(self, trajectory, limit=MAX_TRANSFER_WRIST_TRAVEL):
        travel = self.wrist_travel(trajectory)
        return math.isfinite(travel) and travel <= limit

    @staticmethod
    def shorten_trajectory(trajectory, factor):
        # A uniform change to time preserves the joint positions and interpolated path.
        timed = deepcopy(trajectory)
        for point in timed.joint_trajectory.points:
            stamp = point.time_from_start
            ns = round((stamp.sec * 10**9 + stamp.nanosec) / factor)
            stamp.sec, stamp.nanosec = divmod(ns, 10**9)
            point.velocities = [value * factor for value in point.velocities]
            point.accelerations = [value * factor**2 for value in point.accelerations]
        return timed

    def run_trajectory(self, stage, trajectory, samples=None):
        startup = stage == STARTUP_STAGE
        if "transfer" in stage:
            # Check the full path before submitting it. Endpoint angles alone
            # can hide an outward turn followed by a return to the same angle.
            travel = self.wrist_travel(trajectory)
            self.get_logger().info(f"{stage}: planned wrist_3 travel {travel:.2f} rad")
            if not math.isfinite(travel) or travel > MAX_TRANSFER_WRIST_TRAVEL:
                raise RuntimeError(
                    f"{stage}: blocked before execution: wrist_3 travels {travel:.2f} rad "
                    f"(limit {MAX_TRANSFER_WRIST_TRAVEL:.2f} rad)."
                )
        if self.retime_stopped_pick and self.stopped_pick_speedup > 1.0:
            # These plans use at most 0.42 velocity and 0.30 acceleration scaling.
            # Acceleration scales with the square of the execution speed.
            factor = min(self.stopped_pick_speedup, 1.0 / 0.42, math.sqrt(1.0 / 0.30))
            trajectory = self.shorten_trajectory(trajectory, factor)
            self.get_logger().info(f"{stage}: retimed stopped-pick trajectory ×{factor:.2f}")
        goal = await_result(self.execute.send_goal_async(
            ExecuteTrajectory.Goal(trajectory=trajectory),
        ), 5.0, "startup trajectory acceptance" if startup else "ROS response")
        if not goal.accepted:
            raise RuntimeError(f"{stage}: trajectory rejected.")
        if startup:
            self.get_logger().info("UR10e startup: trajectory accepted.")
        try:
            future = goal.get_result_async()
            if samples is not None:
                deadline = monotonic() + 30.0
                while not future.done() and monotonic() < deadline:
                    self.record_tcp_sample(samples)
                    sleep(0.03)
                if not future.done():
                    raise RuntimeError(f"{stage}: timed out monitoring the trajectory.")
            result = await_result(future, 60.0, "startup trajectory result" if startup else "ROS response")
        except RuntimeError:
            goal.cancel_goal_async()
            raise
        if result.result.error_code.val == -4:
            raise TrajectoryTrackingError(f"{stage}: simulated controller aborted execution.")
        if result.result.error_code.val != 1:
            raise RuntimeError(f"{stage}: execution code {result.result.error_code.val}")
        if self.transfer_capture is not None and "transfer" in stage:
            self.transfer_capture.append(serialize_message(trajectory))

    def record_tcp_sample(self, samples):
        try:
            pose = self.tf.lookup_transform("world", "gripper_tcp", rclpy.time.Time())
        except TransformException:
            return
        stamp = pose.header.stamp
        sample = (stamp.sec + stamp.nanosec / 1e9, pose.transform.translation.y)
        if not samples or sample[0] > samples[-1][0]:
            samples.append(sample)

    def check_belt_sync(self, request, response):
        if not self.operation_lock.acquire(blocking=False):
            response.message = "The arm is already working."
            return response
        try:
            return self.run_belt_sync(request, response)
        finally:
            self.operation_lock.release()

    def run_belt_sync(self, _, response):
        if self.fault or not all(self.states.get(slot) == "detached" for slot in CARTON_SLOTS):
            response.message = "The arm must be ready and all cups detached."
            return response
        if not (self.scene.service_is_ready() and self.plan.service_is_ready()
                and self.ik.service_is_ready() and self.cartesian.service_is_ready()
                and self.execute.server_is_ready()):
            response.message = "Waiting for MoveIt."
            return response
        self.busy = True
        self.arm_clear.publish(Bool(data=False))
        try:
            # Use the proven front-pick posture and stay well above all cartons.
            self.update_collision_scene(None)
            self.move("sync start", 0.75, 0.35, 0.91, math.pi / 2, front_pick=True)
            transform = self.tf.lookup_transform("world", "tool0", rclpy.time.Time()).transform
            waypoint = Pose()
            waypoint.position.x = transform.translation.x
            waypoint.position.y = transform.translation.y - 0.30
            waypoint.position.z = transform.translation.z
            waypoint.orientation = transform.rotation
            trajectory = self.cartesian_plan("belt sync", waypoint)
            points = trajectory.joint_trajectory.points
            # Estimate the cruise timing from the central 80% of the plan,
            # then measure true TCP displacement using Gazebo TF samples.
            lower = round(0.10 * (len(points) - 1))
            upper = round(0.90 * (len(points) - 1))
            first = points[lower].time_from_start
            last = points[upper].time_from_start
            duration = last.sec - first.sec + (last.nanosec - first.nanosec) / 1e9
            if duration <= 0.0:
                raise RuntimeError("The Cartesian trajectory has no measurable timing.")
            distance = 0.30 * (upper - lower) / (len(points) - 1)
            # Never speed up MoveIt's time-parameterized plan.
            # Time parameterization resamples by time, so the measured
            # middle segment ran about 1.5× faster than the nominal target.
            # Apply the bench calibration and report the actual TF speed.
            scale = max(1.0, 1.5 * distance / 0.10 / duration)
            for point in points:
                stamp = point.time_from_start
                ns = round((stamp.sec * 1_000_000_000 + stamp.nanosec) * scale)
                stamp.sec, stamp.nanosec = divmod(ns, 1_000_000_000)
                point.velocities = [value / scale for value in point.velocities]
                point.accelerations = [value / scale**2 for value in point.accelerations]
            samples = []
            self.run_trajectory("belt sync", trajectory, samples=samples)
            # Use the central 80% of travel so the stationary endpoints do
            # not inflate the measured speed error.
            if len(samples) < 2:
                raise RuntimeError("Not enough TCP samples to measure speed.")
            start_y = samples[0][1]
            moving = [sample for sample in samples if 0.03 <= start_y - sample[1] <= 0.27]
            if len(moving) < 2:
                raise RuntimeError("The TCP did not cross the measurement window.")
            start, end = moving[0], moving[-1]
            speed = (start[1] - end[1]) / (end[0] - start[0])
            response.success = True
            response.message = f"Measured -y speed: {speed:.3f} m/s; error: {speed - 0.10:+.3f} m/s."
        except (RuntimeError, TransformException) as error:
            self.fault = True
            response.message = str(error)
        finally:
            self.busy = False
        return response

    def update_collision_scene(self, slot, attached=False):
        if self.cartons is None or monotonic() - self.cartons[0] > 1.5:
            raise RuntimeError("Waiting for current carton positions.")
        request = (bench_collision_scene(self.pallets, factory=True)
                   if self.factory_mode else bench_collision_scene())
        request.scene.robot_state.is_diff = True
        objects = request.scene.world.collision_objects
        # Refresh carton geometry from Gazebo. Only the target contact is
        # excluded from world collisions, because the cups must touch its top.
        target_name = f"box_{slot}" if slot is not None else None
        _, camera = self.cartons
        positions = {
            item.name: carton_pose(item, camera.pose.position) for item in camera.model
        }
        names = {f"box_{slot}" for slot in CARTON_SLOTS} & positions.keys()
        names.discard(target_name)
        for name in self.planning_carton_names - names:
            objects.append(CollisionObject(id=name, operation=CollisionObject.REMOVE))
        for name in sorted(names):
            x, y, z, yaw = positions[name]
            objects.append(collision_box(name, (x, y, z), CARTON_SIZE, yaw))
        carried = AttachedCollisionObject(
            link_name="gripper_tcp",
            touch_links=["vacuum_gripper", "gripper_tcp", "tool0"],
        )
        if attached:
            # Tool +Z points into the carton. Shrink the planning envelope by
            # 2 mm at each face so a carton resting on its support can lift.
            carried.object = collision_box(
                "carried_carton", (0.0, 0.0, CARTON_SIZE[2] / 2 + SUCTION_GAP), (0.196, 0.126, 0.116),
            )
            carried.object.header.frame_id = "gripper_tcp"
        elif self.planning_carton_attached:
            carried.object = CollisionObject(id="carried_carton", operation=CollisionObject.REMOVE)
        if attached or self.planning_carton_attached:
            request.scene.robot_state.attached_collision_objects = [carried]
        if not await_result(self.scene.call_async(request), 5.0).success:
            raise RuntimeError("MoveIt rejected the carton collision scene.")
        self.planning_carton_attached = attached
        self.planning_carton_names = names

    def check_stack_support(self, support_slot, color, layer, column):
        if self.cartons is None or monotonic() - self.cartons[0] > 1.5:
            raise RuntimeError("Waiting for current carton positions.")
        _, camera = self.cartons
        if self.factory_mode:
            px, py, _ = pallet_slot_pose(color, column, self.pallets, self.slot_spacing)
            support_z = 0.15 + (layer - 0.5) * CARTON_SIZE[2]
            for item in camera.model:
                if item.name.startswith(f"box_{color}"):
                    x, y, z, _ = carton_pose(item, camera.pose.position)
                    if math.hypot(x - px, y - py) <= 0.018 and abs(z - support_z) <= 0.018:
                        return
            raise RuntimeError("SLOT_FULL: lower carton is not in place.")
        model = next((item for item in camera.model if item.name == f"box_{support_slot}"), None)
        if model is None:
            raise RuntimeError("SLOT_FULL: lower carton is not visible.")
        x, y, z, _ = carton_pose(model, camera.pose.position)
        px, py, _ = pallet_slot_pose(color, column)
        support_z = 0.15 + (layer - 0.5) * CARTON_SIZE[2]
        if math.hypot(x - px, y - py) > 0.04 or abs(z - support_z) > 0.02:
            raise RuntimeError("SLOT_FULL: lower carton is not in place.")

    def verify_contact(self, x, y, z):
        # The controller's result can arrive before the final joint-state TF.
        # Wait for the measured pose, without relaxing the suction tolerances.
        deadline = monotonic() + 1.0
        reason = "No current gripper transform."
        while monotonic() < deadline:
            try:
                tcp = self.tf.lookup_transform("world", "gripper_tcp", rclpy.time.Time()).transform
            except TransformException as error:
                reason = str(error)
                sleep(0.04)
                continue
            xy_error = math.dist((tcp.translation.x, tcp.translation.y), (x, y))
            height_error = tcp.translation.z - z
            q = tcp.rotation
            if xy_error > 0.012:
                reason = f"Cup center error: {xy_error * 1000:.1f} mm."
            elif abs(height_error) > 0.016:
                reason = f"Cup height error: {height_error * 1000:.1f} mm."
            elif 1 - 2 * (q.x*q.x + q.y*q.y) > -0.995:
                reason = "Suction cups are not pointing down at the carton."
            else:
                return
            sleep(0.04)
        raise RuntimeError(f"Suction contact not confirmed: {reason}")

    def read_carton_mass(self, message):
        try:
            data = json.loads(message.data)
            name, mass = data.get("model"), data.get("mass_kg")
            carton = (name, float(mass)) if name and math.isfinite(mass) and mass > 0 else (None, None)
        except (AttributeError, TypeError, ValueError):
            carton = (None, None)
        if carton != self.suction_carton:
            self.suction_carton = carton
            self.publish_suction_check(*carton)

    def publish_suction_check(self, name, mass_kg):
        # Estimate a static load margin for the simulation.
        required = mass_kg * 9.80665 * self.suction_safety_factor if mass_kg is not None else None
        capacity = self.suction_capacity_n or None
        permitted = capacity is None or (required is not None and required <= capacity)
        self.suction_display.publish(String(data=json.dumps({
            "model": name, "mass_kg": mass_kg, "required_n": required,
            "capacity_n": capacity, "permitted": permitted,
        })))
        return permitted, required

    def check_suction(self, slot):
        if not self.factory_mode:
            return
        name, mass = self.suction_carton
        expected = f"box_{slot}"
        permitted, required = self.publish_suction_check(expected, mass if name == expected else None)
        if not permitted:
            reason = ("current carton mass is unavailable" if required is None
                      else f"{required:.1f} N required, {self.suction_capacity_n:.1f} N available")
            raise RuntimeError(f"Suction capacity check blocked {expected}: {reason}.")

    def set_vacuum(self, slot, on):
        expected = "attached" if on else "detached"
        if on and self.states.get(slot) != expected:
            self.check_suction(slot)
        publisher = (self.attach if on else self.detach)[slot]
        for _ in range(25):
            if self.states.get(slot) == expected:
                return
            publisher.publish(Empty())
            sleep(0.1)
        raise RuntimeError(f"{slot}: Gazebo did not confirm {expected}.")

    def preview_approach(self, request, response):
        return self.pick(request, response, preview=True)

    def initialize_factory_arm(self, _, response):
        # Startup precedes the normal collision scene. Keep this one-time
        # entry point unavailable after any carton pose stream is present.
        if self.cartons is not None or not self.operation_lock.acquire(blocking=False):
            response.message = "Startup parking is available only before sorting starts."
            return response
        try:
            self.move(STARTUP_STAGE, 0.75, 0.0, 0.92, math.pi / 2, front_pick=True)
            response.success = True
        except RuntimeError as error:
            response.message = str(error)
        finally:
            self.operation_lock.release()
        return response

    def park(self, _, response):
        if self.fault or not self.operation_lock.acquire(blocking=False):
            response.message = "Arm is busy or faulted."
            return response
        try:
            self.update_collision_scene(None)
            # Clear the forklift's pallet approaches before handing off the zone.
            self.move("park above conveyor", 0.75, 0.0, 0.92, math.pi / 2, front_pick=True)
            response.success = True
        except RuntimeError as error:
            response.message = str(error)
        finally:
            self.operation_lock.release()
        return response

    def pick(self, _, response, preview=False, goal=None):
        if not self.operation_lock.acquire(blocking=False):
            response.message = "The arm is already working."
            return response
        try:
            return self.run_pick(response, preview, goal)
        finally:
            self.operation_lock.release()

    def run_pick(self, response, preview, goal, *, placement=None):
        if self.fault:
            response.message = "Pick paused after a fault. Restart the bench to reset."
            return response
        if not self.factory_mode and not all(self.states.get(slot) == "detached" for slot in CARTON_SLOTS):
            response.message = "Waiting for the initial Gazebo vacuum release."
            return response
        if not (self.scene.service_is_ready() and self.plan.service_is_ready()
                and self.ik.service_is_ready() and self.cartesian.service_is_ready()
                and self.execute.server_is_ready()):
            response.message = "Waiting for MoveIt."
            return response
        try:
            slot, (x, y, z, yaw) = self.target()
            if self.states.get(slot) != "detached":
                raise RuntimeError("Waiting for the selected carton to detach in Gazebo.")
            color, layer, column = CARTON_SLOTS[slot]
            if placement is not None:
                expected_slot, layer, column = placement
                if slot != expected_slot:
                    raise RuntimeError("Fallback station carton differs from the moving target.")
            elif self.factory_mode and goal is not None:
                layer, column = divmod(goal.request.slot_index, 6)
            self.fixed_transfer_file(color, layer, column)
            support_number = column + 1
            support_slot = color if support_number == 1 else f"{color}_{support_number}"
            if layer:
                self.check_stack_support(support_slot, color, layer, column)
        except RuntimeError as error:
            response.message = str(error)
            return response
        if goal is not None:
            request = goal.request
            point = request.pick_position
            # Check the caller's pose against the settled carton before moving.
            # The scene sensor supplies the final contact correction in this bench.
            delta = math.dist((point.x, point.y, point.z), (x, y, z))
            yaw_error = (abs(math.remainder(request.pick_yaw - yaw, math.pi))
                         if math.isfinite(request.pick_yaw) else math.inf)
            if (request.color != color.upper() or request.slot_index != STACK_SLOT_INDICES[layer][column]
                    or not math.isfinite(delta)
                    or not math.isfinite(yaw_error) or delta > 0.04 or yaw_error > 0.18):
                response.message = "MISSED_WINDOW: goal does not match the stopped carton."
                return response
        self.busy = True
        self.publish_inventory()
        self.arm_clear.publish(Bool(data=False))
        px, _, _ = pallet_slot_pose(color, column, self.pallets, self.slot_spacing)
        started = monotonic()
        self.retime_stopped_pick = not preview and placement is None
        rear_pallet = self.pallets[color][0] < 0.0
        transfer_z = TRANSFER_TCP_Z if rear_pallet and abs(px) <= 0.85 else SIDE_TRANSFER_TCP_Z
        # Keep the belt stopped for the entire transfer. Each
        # placement is centered on its support surface with release clearance.
        try:
            self.update_collision_scene(slot)
            self.feedback(goal, "WAIT_INTERCEPT")
            self.move("approach", x, y, z + 0.12, yaw, front_pick=True,
                      stop_on_tracking_error=True)
            if preview:
                # Leave the arm above the selected carton for visual inspection.
                response.success = True
                response.message = f"Approach ready above {color} carton."
                return response
            observed_slot, (x, y, z, _) = self.target()
            if observed_slot != slot:
                raise RuntimeError("The carton at the pick station changed during approach.")
            self.feedback(goal, "SYNC_DESCEND")
            self.vertical("descend", z + SUCTION_GAP, (x, y))
            self.verify_contact(x, y, z)
            self.feedback(goal, "CLOSE")
            self.set_vacuum(slot, True)
            self.update_collision_scene(slot, attached=True)
            self.feedback(goal, "LIFT")
            self.vertical("lift clear of queue", transfer_z)
            self.place_attached_carton(slot, color, layer, column, transfer_z, goal)
            self.completed.add(slot)
            response.success = True
            response.message = f"Placed {slot} carton."
            self.get_logger().info(f"{slot}: arm cycle {monotonic() - started:.2f} s")
        except RuntimeError as error:
            # Leave the belt stopped and retain the current grasp on failure.
            self.fault = True
            response.message = str(error)
            self.get_logger().error(response.message)
        finally:
            self.retime_stopped_pick = False
            self.busy = False
            self.publish_inventory()
        return response


    def place_attached_carton(self, slot, color, layer, column, transfer_z, goal=None):
        # A rear pallet may require multiple recorded moves. Publish its
        # manifest only after the entire placement succeeds.
        capture = (self.transfer_capture_dir is not None
                   and self.fixed_transfer_file(color, layer, column) is None)
        self.transfer_capture = [] if capture else None
        try:
            self._place_attached_carton(slot, color, layer, column, transfer_z, goal)
            if self.transfer_capture:
                self.save_transfer_capture(color, layer, column, self.transfer_capture)
        finally:
            self.transfer_capture = None

    def _place_attached_carton(self, slot, color, layer, column, transfer_z, goal):
        # Both pickup modes use the transfer rules from sorting_32_smooth_final.mp4.
        px, py, place_yaw = pallet_slot_pose(color, column, self.pallets, self.slot_spacing)
        rear_pallet = self.pallets[color][0] < 0.0
        place_z = PLACE_TCP_Z + layer * CARTON_SIZE[2]
        pallet_approach_z = PALLET_APPROACH_Z + layer * CARTON_SIZE[2]
        self.feedback(goal, "MOVE")
        fixed_path = self.fixed_transfer_file(color, layer, column)
        # Red 3 uses the successful reference's short side transfer and
        # the recorded 0.40 rad final turn (reported to two decimal places).
        final_wrist_limit = {"red_2": MAX_TRANSFER_WRIST_TRAVEL, "red_3": 0.405}.get(slot, 0.12)
        max_travel = {"red_5": 3.0, "green": GREEN_FIRST_TRANSFER_LIMIT}.get(slot)
        if rear_pallet and fixed_path is None:
            # Preserve the assigned side and clearance on the way behind the arm.
            side_y = math.copysign(0.58, self.pallets[color][1])
            side_yaw = self.rear_waypoint_yaw(side_y, place_yaw)
            if color == "green":
                if not self.straight_transfer(
                    "green side transfer", 0.0, side_y, transfer_z, side_yaw,
                    allow_half_turn=False,
                ):
                    raise RuntimeError(f"{slot}: approved straight side transfer unavailable.")
            else:
                self.move("transfer around arm", 0.0, side_y, TRANSFER_TCP_Z,
                          side_yaw, keep_above=True, prefer_nearby_ik=True,
                          stop_on_tracking_error=True,
                          short_wrist_target=0.11 if color == "red" else None,
                          constrain_wrist_search=slot != "red_3")
        if fixed_path:
            target_z = transfer_z - 0.03 if slot in ("red_5", "green") else transfer_z
            self.replay_transfer_path(fixed_path, px, py, target_z, color, final_wrist_limit)
        elif max_travel is not None:
            # These two cartons require the approved straight transfer.
            # Abort with the carton attached if its checks fail.
            if not self.straight_transfer(
                f"{color} short transfer", px, py, transfer_z - 0.03, place_yaw,
                descent_z=pallet_approach_z, max_travel=max_travel,
                wrist_limit=0.12 if color == "red" else MAX_TRANSFER_WRIST_TRAVEL,
            ):
                raise RuntimeError(f"{slot}: approved straight transfer unavailable.")
        elif color == "yellow":
            if not self.straight_transfer("yellow transfer", px, py, transfer_z, place_yaw):
                raise RuntimeError(f"{slot}: approved straight transfer unavailable.")
        else:
            # The blue third slot has previously accepted a transfer whose
            # endpoint could not continue into the vertical placement.
            check_descent = color in ("red", "green") or (color == "blue" and layer == 0 and column == 2)
            self.move("transfer", px, py, transfer_z, place_yaw, keep_above=True,
                      descent_z=pallet_approach_z if check_descent else None,
                      prefer_nearby_ik=True, stop_on_tracking_error=True,
                      short_wrist_target=final_wrist_limit if color == "red" else None,
                      # Match the successful red 3 reference's height-only
                      # search. The same execution wrist cap still applies.
                      constrain_wrist_search=slot != "red_3")
        self.vertical("lower above pallet", pallet_approach_z)
        self.feedback(goal, "PLACE")
        self.vertical("place", place_z)
        self.feedback(goal, "OPEN")
        self.set_vacuum(slot, False)
        self.update_collision_scene(slot)
        # Reverse the short placement stroke to clear the released box.
        # Driving straight up to transfer height from a rear pallet can
        # exceed the wrist's available range. The next approach is
        # planned independently against the now-placed carton.
        self.feedback(goal, "RETURN")
        self.vertical("retreat", pallet_approach_z)
        self.update_collision_scene(None)


def main():
    rclpy.init()
    node = VacuumPick()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
