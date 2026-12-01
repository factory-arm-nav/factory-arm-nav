#!/usr/bin/env python3
"""Execute one stationary carton pick-and-place in the Gazebo sorting bench."""

import math
from threading import Event, Lock
from time import monotonic, sleep

import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import AttachedCollisionObject, CollisionObject, Constraints, JointConstraint, MotionPlanRequest, PositionConstraint
from moveit_msgs.srv import ApplyPlanningScene, GetCartesianPath, GetMotionPlan, GetPositionIK
from rclpy.action import ActionClient, ActionServer, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from ros_gz_interfaces.msg import LogicalCameraImage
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


CARTON_SIZE = (0.20, 0.13, 0.12)
TRANSFER_TCP_Z = 0.96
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


def carton_pose(model, sensor_y, sensor_z):
    # The sensor looks straight down: its +X is world -Z and +Z is world +X.
    point, q = model.pose.position, model.pose.orientation
    c = math.sqrt(0.5)
    x, y, z, w = c * (q.x + q.z), c * (q.w + q.y), c * (q.z - q.x), c * (q.w - q.y)
    yaw = math.atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))
    return 0.75 + point.z, sensor_y + point.y, sensor_z - point.x, yaw


def await_result(future, timeout):
    finished = Event()
    future.add_done_callback(lambda _: finished.set())
    if not finished.wait(timeout):
        raise RuntimeError("Timed out waiting for ROS response.")
    return future.result()


class TrajectoryTrackingError(RuntimeError):
    """The simulated joint controller stopped tracking the trajectory."""


class CartesianPlanningError(RuntimeError):
    """The requested straight Cartesian path could not be followed completely."""


class VacuumPick(Node):
    def __init__(self):
        super().__init__("sorting_vacuum_pick")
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
        for color in PALLETS:
            prefix = f"/sorting_vacuum/{color}"
            self.attach[color] = self.create_publisher(Empty, f"{prefix}/attach", 10)
            self.detach[color] = self.create_publisher(Empty, f"{prefix}/detach", 10)
            self.create_subscription(
                String, f"{prefix}/state",
                lambda message, name=color: self.states.update({name: message.data}), 10,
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
        self.scene = self.create_client(ApplyPlanningScene, "/apply_planning_scene")
        self.plan = self.create_client(GetMotionPlan, "/plan_kinematic_path")
        self.ik = self.create_client(GetPositionIK, "/compute_ik")
        self.cartesian = self.create_client(GetCartesianPath, "/compute_cartesian_path")
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.execute = ActionClient(self, ExecuteTrajectory, "/execute_trajectory")
        # Keep transport callbacks responsive while a pick service waits for MoveIt.
        self.pick_group = MutuallyExclusiveCallbackGroup()
        self.create_service(Trigger, "~/pick", self.pick, callback_group=self.pick_group)
        self.create_service(Trigger, "~/preview_approach", self.preview_approach,
                            callback_group=self.pick_group)
        self.create_service(Trigger, "~/check_belt_sync", self.check_belt_sync,
                            callback_group=self.pick_group)
        self.create_timer(0.1, self.publish_clear)
        self.inventory_output = None
        if PickPlace is not None:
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
        message.counts = [int(color in completed) for color in INVENTORY_COLORS]
        message.pallet_present = [True] * 4
        message.outbound_free = 4
        message.processed = len(completed)
        message.target = len(INVENTORY_COLORS)
        message.sort_state = (
            "PAUSED" if self.fault else "DONE" if message.processed == message.target
            else "RUNNING" if self.busy else "IDLE"
        )
        self.inventory_output.publish(message)

    def accept_shared_pick(self, request):
        # The standalone bench has one fixed carton and one center slot per
        # color. Intercept picks and other slots need their own executors.
        if (not request.stop_and_pick or request.slot_index != 0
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
        if not self.busy and not self.fault and not self.completed:
            for color, publisher in self.detach.items():
                if self.states.get(color) != "detached":
                    publisher.publish(Empty())
        ready = all(self.states.get(color) == "detached" for color in PALLETS)
        self.arm_clear.publish(Bool(data=ready and not self.busy and not self.fault))

    def target(self):
        if self.station is None or monotonic() - self.station[0] > 1.5:
            raise RuntimeError("Waiting for the station sensor.")
        if self.belt is None or self.belt[1] != 0.0 or monotonic() - self.belt[0] < 0.4:
            raise RuntimeError("Wait for the conveyor to stop at the pick position.")
        _, message = self.station
        for model in message.model:
            color = model.name.removeprefix("box_")
            if model.name != f"box_{color}" or color not in PALLETS or color in self.completed:
                continue
            point = model.pose.position
            if abs(point.y) > 0.13 or abs(point.z) > 0.20 or abs(point.x - 0.41) > 0.04:
                continue
            x, y, center_z, yaw = carton_pose(model, 0.0, 1.02)
            return color, (x, y, center_z + CARTON_SIZE[2] / 2, yaw % math.pi)
        raise RuntimeError("No unprocessed carton is in the pick zone.")

    def front_pick_goal(self, x, y, z, yaw):
        request = GetPositionIK.Request()
        ik = request.ik_request
        ik.group_name = "ur_manipulator"
        ik.ik_link_name = "tool0"
        ik.pose_stamped.header.frame_id = "world"
        # The 2×2 layout is symmetric under a half turn. Select the
        # equivalent yaw nearest the reference wrist instead of unwinding it.
        ik.pose_stamped.pose = goal_constraints(
            x, y, z, yaw + math.pi,
        ).position_constraints[0].constraint_region.primitive_poses[0]
        ik.robot_state.joint_state.name = list(UR_JOINTS)
        ik.robot_state.joint_state.position = list(FRONT_PICK_SEED)
        # Preserve attached bodies in the current planning scene.
        ik.robot_state.is_diff = True
        ik.avoid_collisions = True
        ik.timeout.nanosec = 250_000_000
        result = await_result(self.ik.call_async(request), 5.0)
        if result.error_code.val != 1:
            raise RuntimeError(f"Front pick IK code {result.error_code.val}.")
        joints = dict(zip(result.solution.joint_state.name, result.solution.joint_state.position))
        return Constraints(joint_constraints=[
            JointConstraint(joint_name=name, position=joints[name],
                            tolerance_above=0.004, tolerance_below=0.004, weight=1.0)
            for name in UR_JOINTS
        ])

    def move(self, stage, x, y, z, yaw, keep_above=False, front_pick=False):
        self.get_logger().info(stage)
        goals = ([self.front_pick_goal(x, y, z, yaw)] if front_pick else
                 [goal_constraints(x, y, z, yaw), goal_constraints(x, y, z, yaw + math.pi)])
        try:
            self.plan_and_move(stage, goals, 0.20, keep_above)
        except TrajectoryTrackingError:
            # Replan from the measured pose at a lower speed after a controller abort.
            self.get_logger().warning(f"{stage}: replanning at lower speed.")
            self.plan_and_move(stage, goals, 0.13, keep_above)

    def plan_and_move(self, stage, goals, speed, keep_above):
        request = GetMotionPlan.Request()
        request.motion_plan_request = MotionPlanRequest(
            group_name="ur_manipulator", allowed_planning_time=5.0, num_planning_attempts=3,
            max_velocity_scaling_factor=speed, max_acceleration_scaling_factor=0.20,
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
            ceiling.position.z = 1.51
            ceiling.orientation.w = 1.0
            height.constraint_region.primitive_poses = [ceiling]
            request.motion_plan_request.path_constraints = Constraints(position_constraints=[height])

        # OMPL can produce a path that the finer post-plan validator rejects.
        # Retry planning while keeping every collision check enabled.
        for _ in range(3):
            plan = await_result(self.plan.call_async(request), 9.0).motion_plan_response
            if plan.error_code.val == 1:
                break
        else:
            raise RuntimeError(f"{stage}: MoveIt planning code {plan.error_code.val}")
        self.run_trajectory(stage, plan.trajectory)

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

    def cartesian_plan(self, stage, waypoint):
        request = GetCartesianPath.Request(
            group_name="ur_manipulator", link_name="tool0", waypoints=[waypoint],
            max_step=0.006, avoid_collisions=True, revolute_jump_threshold=0.30,
            max_velocity_scaling_factor=0.30,
            max_acceleration_scaling_factor=0.25,
        )
        request.header.frame_id = "world"
        request.start_state.is_diff = True
        plan = await_result(self.cartesian.call_async(request), 9.0)
        if plan.error_code.val != 1 or plan.fraction < 0.999:
            raise CartesianPlanningError(f"{stage}: Cartesian path fraction {plan.fraction:.2f}, code {plan.error_code.val}.")
        return plan.solution

    def run_trajectory(self, stage, trajectory, samples=None):
        goal = await_result(self.execute.send_goal_async(
            ExecuteTrajectory.Goal(trajectory=trajectory),
        ), 5.0)
        if not goal.accepted:
            raise RuntimeError(f"{stage}: trajectory rejected.")
        try:
            future = goal.get_result_async()
            if samples is not None:
                deadline = monotonic() + 30.0
                while not future.done() and monotonic() < deadline:
                    self.record_tcp_sample(samples)
                    sleep(0.03)
                if not future.done():
                    raise RuntimeError(f"{stage}: timed out monitoring the trajectory.")
            result = await_result(future, 60.0)
        except RuntimeError:
            goal.cancel_goal_async()
            raise
        if result.result.error_code.val == -4:
            raise TrajectoryTrackingError(f"{stage}: simulated controller aborted execution.")
        if result.result.error_code.val != 1:
            raise RuntimeError(f"{stage}: execution code {result.result.error_code.val}")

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
        if self.fault or not all(self.states.get(color) == "detached" for color in PALLETS):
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

    def update_collision_scene(self, color, attached=False):
        if self.cartons is None or monotonic() - self.cartons[0] > 1.5:
            raise RuntimeError("Waiting for current carton positions.")
        request = bench_collision_scene()
        request.scene.robot_state.is_diff = True
        objects = request.scene.world.collision_objects
        # Refresh carton geometry from Gazebo. Only the target contact is
        # excluded from world collisions, because the cups must touch its top.
        target_name = f"box_{color}"
        positions = {
            item.name: carton_pose(item, 0.5, 2.5)
            for item in self.cartons[1].model
        }
        names = {f"box_{other}" for other in PALLETS} & positions.keys()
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

    def verify_contact(self, x, y, z):
        try:
            tcp = self.tf.lookup_transform("world", "gripper_tcp", rclpy.time.Time()).transform
        except TransformException as error:
            raise RuntimeError(f"suction contact: {error}") from error
        if math.dist((tcp.translation.x, tcp.translation.y), (x, y)) > 0.012:
            raise RuntimeError("Suction cups did not reach the carton top center.")
        if abs(tcp.translation.z - z) > 0.016:
            raise RuntimeError("Suction cups did not reach the carton top height.")
        q = tcp.rotation
        if 1 - 2 * (q.x*q.x + q.y*q.y) > -0.995:
            raise RuntimeError("Suction cups are not pointing down at the carton.")

    def set_vacuum(self, color, on):
        expected = "attached" if on else "detached"
        publisher = (self.attach if on else self.detach)[color]
        for _ in range(25):
            if self.states.get(color) == expected:
                return
            publisher.publish(Empty())
            sleep(0.1)
        raise RuntimeError(f"{color}: Gazebo did not confirm {expected}.")

    def preview_approach(self, request, response):
        return self.pick(request, response, preview=True)

    def pick(self, _, response, preview=False, goal=None):
        if not self.operation_lock.acquire(blocking=False):
            response.message = "The arm is already working."
            return response
        try:
            return self.run_pick(response, preview, goal)
        finally:
            self.operation_lock.release()

    def run_pick(self, response, preview, goal):
        if self.fault:
            response.message = "Pick paused after a fault. Restart the bench to reset."
            return response
        if not all(self.states.get(color) == "detached" for color in PALLETS):
            response.message = "Waiting for the initial Gazebo vacuum release."
            return response
        if not (self.scene.service_is_ready() and self.plan.service_is_ready()
                and self.ik.service_is_ready() and self.cartesian.service_is_ready()
                and self.execute.server_is_ready()):
            response.message = "Waiting for MoveIt."
            return response
        try:
            color, (x, y, z, yaw) = self.target()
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
            if (request.color != color.upper() or not math.isfinite(delta)
                    or not math.isfinite(yaw_error) or delta > 0.04 or yaw_error > 0.18):
                response.message = "MISSED_WINDOW: goal does not match the stopped carton."
                return response
        self.busy = True
        self.publish_inventory()
        self.arm_clear.publish(Bool(data=False))
        px, py, place_yaw = PALLETS[color]
        # Keep the belt stopped for the entire transfer. The first-tier
        # placement is centered on its pallet with release clearance.
        try:
            self.update_collision_scene(color)
            self.feedback(goal, "WAIT_INTERCEPT")
            self.move("approach", x, y, z + 0.12, yaw, front_pick=True)
            if preview:
                # Leave the arm above the selected carton for visual inspection.
                response.success = True
                response.message = f"Approach ready above {color} carton."
                return response
            observed_color, (x, y, z, _) = self.target()
            if observed_color != color:
                raise RuntimeError("The carton at the pick station changed during approach.")
            self.feedback(goal, "SYNC_DESCEND")
            try:
                self.vertical("descend", z + SUCTION_GAP, (x, y))
            except CartesianPlanningError:
                # Try a collision-checked intermediate pose instead of
                # executing a partially planned descent.
                self.move("align above carton", x, y, z + 0.06, yaw, front_pick=True)
                self.vertical("descend", z + SUCTION_GAP, (x, y))
            self.verify_contact(x, y, z)
            self.feedback(goal, "CLOSE")
            self.set_vacuum(color, True)
            self.update_collision_scene(color, attached=True)
            self.feedback(goal, "LIFT")
            self.vertical("lift", z + 0.15)
            self.vertical("raise above queue", TRANSFER_TCP_Z)
            self.feedback(goal, "MOVE")
            if px < 0.0:
                # Reach the rear pallets around the arm's left/right side.
                # Splitting the sweep lets each plan choose a valid wrist
                # configuration without dropping below the transfer height.
                side_y = math.copysign(0.58, py)
                self.move("transfer around arm", 0.0, side_y, TRANSFER_TCP_Z,
                          place_yaw, keep_above=True)
            self.move("transfer", px, py, TRANSFER_TCP_Z, place_yaw, keep_above=True)
            try:
                self.vertical("lower above pallet", PALLET_APPROACH_Z)
            except CartesianPlanningError as error:
                # A high transfer can finish on a wrist configuration that
                # cannot follow the full vertical path to the rear pallets.
                # Plan to a new pose above the deck with the carton attached
                # and the collision scene still active.
                self.get_logger().warning(f"{error} Replanning above the {color} pallet.")
                self.move("realign above pallet", px, py, PALLET_APPROACH_Z, place_yaw)
            self.feedback(goal, "PLACE")
            self.vertical("place", PLACE_TCP_Z)
            self.feedback(goal, "OPEN")
            self.set_vacuum(color, False)
            self.update_collision_scene(color)
            # Reverse the short placement stroke to clear the released box.
            # Driving straight up to transfer height from a rear pallet can
            # exceed the wrist's available range. The next approach is
            # planned independently against the now-placed carton.
            self.feedback(goal, "RETURN")
            try:
                self.vertical("retreat", PALLET_APPROACH_Z)
            except CartesianPlanningError as error:
                self.get_logger().warning(f"{error} Replanning retreat from the {color} pallet.")
                self.move("realign for retreat", px, py, PALLET_APPROACH_Z, place_yaw)
            self.update_collision_scene(None)
            self.completed.add(color)
            response.success = True
            response.message = f"Placed {color} carton."
        except RuntimeError as error:
            # Leave the belt stopped and retain the current grasp on failure.
            self.fault = True
            response.message = str(error)
            self.get_logger().error(response.message)
        finally:
            self.busy = False
            self.publish_inventory()
        return response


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
