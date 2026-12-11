#!/usr/bin/env python3
"""Exercise one RGB-guided moving pickup in an isolated Gazebo bench."""

import json
import math
import os
from pathlib import Path
from time import monotonic, sleep

import rclpy
from builtin_interfaces.msg import Duration
from factory_interfaces.action import PickPlace
from factory_interfaces.msg import BoxDetection
from geometry_msgs.msg import Pose
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import RobotTrajectory
from moveit_msgs.srv import GetCartesianPath, GetPositionFK, GetStateValidity
from rclpy.clock import Clock, ClockType
from rclpy.action import ActionServer, GoalResponse
from rclpy.serialization import deserialize_message
from std_msgs.msg import Bool, Empty, Float64
from std_srvs.srv import Trigger
from tf2_ros import TransformException
from trajectory_msgs.msg import JointTrajectoryPoint

from hsv_overhead_node import (
    ETA_CALIBRATION_MAX_Y, ETA_CALIBRATION_MIN_Y, ETA_LINE_Y, ETA_Y_OFFSET, ETA_Y_SCALE,
)
from vacuum_pick import (
    CARTON_SIZE, CARTON_SLOTS, INVENTORY_COLORS, SIDE_TRANSFER_TCP_Z, STACK_SLOT_INDICES, TRANSFER_TCP_Z,
    MOVING_MISS_PREFIX, SUCTION_GAP, UR_JOINTS, await_result, pallet_slot_pose,
)
from verify_arm_week1 import ArmTrial, main

BELT_SPEED = 0.10
FACTORY_STANDBY_SPEEDUP = 1.35
START_Y = 0.24
CONTACT_Y = 0.12
LIFT_START_Y = 0.062
END_Y = -0.14


def seconds(stamp):
    return stamp.sec + stamp.nanosec / 1e9


class InterceptionMiss(RuntimeError):
    """No trajectory was sent before the interception window closed."""


class MovingPickTrial(ArmTrial):
    def __init__(self):
        super().__init__()
        self.color = self.declare_parameter("trial_color", "blue").value
        self.sequence = self.color == "all"
        if self.sequence:
            self.color = "blue"
        if self.color not in INVENTORY_COLORS:
            raise ValueError(f"Unsupported trial color: {self.color}")
        self.box_name = f"box_{self.color}"
        self.preview = self.mode == "moving_preview"
        self.factory_trial = self.mode in ("factory_moving", "factory_moving_continuous")
        self.factory_continuous = self.mode == "factory_moving_continuous"
        self.continuous = self.mode == "moving_continuous"
        self.automatic = self.factory_trial or self.mode in ("moving_auto", "moving_fallback", "moving_continuous")
        self.goal_taken = False
        self.detection = None
        self.detections_by_color = {}
        self.forecast_by_color = {}
        self.eta_diagnostics = os.environ.get("SORTING_ETA_DIAGNOSTICS") == "1"
        self.belt_command = 0.0
        self.belt_output = (self.create_publisher(Bool, "/sorting_bench/moving_belt", 10)
                            if self.factory_trial else self.create_publisher(Float64, "/conveyor/cmd_vel", 10))
        self.create_subscription(BoxDetection, "/vision/detections", self.read_detection, 10)
        self.create_timer(0.10, self.send_belt, clock=Clock(clock_type=ClockType.STEADY_TIME))
        if self.automatic:
            self.shared_pick.destroy()
            self.shared_pick = ActionServer(
                self, PickPlace, "/arm/pick_place", self.execute_moving_goal,
                goal_callback=self.accept_moving_goal, callback_group=self.pick_group,
            )

    def run_trajectory(self, stage, trajectory, samples=None):
        if self.factory_continuous and stage == "moving pick standby":
            # Gain preparation time without changing the joint positions or
            # the belt-synchronized descent, contact and lift timings.
            trajectory = self.shorten_trajectory(trajectory, FACTORY_STANDBY_SPEEDUP)
            self.get_logger().info(f"{stage}: retimed preparation ×{FACTORY_STANDBY_SPEEDUP:.2f}")
        return super().run_trajectory(stage, trajectory, samples=samples)

    def publish_inventory(self):
        # The bench sort manager owns /inventory and counts verified placements.
        pass

    def accept_moving_goal(self, request):
        color = request.color.lower()
        msg = self.detections_by_color.get(color)
        if (self.goal_taken or self.factory_mode != self.factory_trial or self.fault or color not in INVENTORY_COLORS
                or msg is None or msg.track_id != request.track_id
                or request.stop_and_pick or (not (self.sequence or self.factory_trial) and color != self.color)
                or not any(request.slot_index in row for row in STACK_SLOT_INDICES)
                or (not self.factory_trial and request.slot_index != 0)
                or not 0 <= self.now() - seconds(request.stamp) <= 0.75):
            return GoalResponse.REJECT
        self.color, self.box_name, self.detection = color, f"box_{color}", msg
        self.goal_taken = True
        return GoalResponse.ACCEPT

    def execute_moving_goal(self, goal):
        response = PickPlace.Result()
        if not self.operation_lock.acquire(blocking=False):
            response.error = "The arm is already working."
            goal.abort()
            return response
        try:
            self.feedback(goal, "WAIT_INTERCEPT")
            self.run_trial(goal)
            response.success = True
            goal.succeed()
        except InterceptionMiss as error:
            if self.factory_continuous:
                # No descent trajectory or vacuum command was sent.
                response.error = MOVING_MISS_PREFIX + str(error)
                self.goal_taken = False
            else:
                self.fault = True
                response.error = str(error)
            goal.abort()
        except (RuntimeError, TransformException, OSError) as error:
            self.fault = True
            response.error = str(error)
            goal.abort()
        finally:
            if (self.sequence or self.factory_trial) and response.success:
                self.goal_taken = False
            self.operation_lock.release()
        return response

    def read_detection(self, message):
        p = message.position
        color = message.color.lower()
        if color in INVENTORY_COLORS and message.header.frame_id == "world" and 0.55 <= p.x <= 0.95:
            self.detections_by_color[color] = message
            if color == self.color:
                self.detection = message
            # During later approaches the belt is already moving, so retain
            # valid estimates even while MoveIt is preparing the trajectory.
            eta = seconds(message.eta)
            stamp = seconds(message.header.stamp)
            sim_now = self.now()
            accepted = (eta > 0 and ETA_CALIBRATION_MIN_Y <= p.y <= ETA_CALIBRATION_MAX_Y
                        and 0 <= sim_now - stamp < 0.25)
            if accepted:
                self.forecast_by_color[color] = (message.track_id, eta)
            if self.eta_diagnostics and color == self.color:
                self.get_logger().info(
                    f"RGB ETA: track={message.track_id} y={p.y:.4f} stamp={stamp:.3f} "
                    f"eta={eta:.3f} sim_time={sim_now:.3f} accepted={accepted}"
                )

    def send_belt(self):
        if self.factory_trial:
            # The common-world conveyor retains sole command ownership.
            # In continuous factory mode this heartbeat signals arm health
            # during preparation and between cartons as well as during descent.
            permit = not self.fault if self.factory_continuous else self.belt_command > 0
            self.belt_output.publish(Bool(data=permit))
        else:
            self.belt_output.publish(Float64(data=self.belt_command))

    def intercept_offset(self):
        # End the moving lift near the stopped-pick area before the existing
        # rear transfer. Shift the whole synchronized pickup so belt speed
        # and the contact-to-lift timing stay the same.
        if self.color == "green" or (self.factory_trial and self.box_name == "box_red_2"):
            return 0.21
        return 0.0

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def scheduled_intercept(self, eta, start_y):
        # Green crosses upstream of the common ETA reference. In the factory
        # trial the carton led the tool by about 14 mm at 0.10 m/s.
        # Adjust launch time while retaining the approved trajectory.
        early_start = 0.12 if self.factory_trial and self.color == "green" else 0.0
        return eta + (ETA_LINE_Y - start_y) / BELT_SPEED - early_start

    def make_trajectory(self, top):
        tool = self.tf.lookup_transform("world", "tool0", rclpy.time.Time()).transform
        tcp = self.tcp().translation
        contact_height = top + SUCTION_GAP
        req = GetCartesianPath.Request(group_name="ur_manipulator", link_name="tool0",
                                       max_step=0.006, avoid_collisions=True,
                                       max_velocity_scaling_factor=0.20,
                                       max_acceleration_scaling_factor=0.20)
        req.header.frame_id = "world"
        req.start_state.is_diff = True
        for y, z in ((CONTACT_Y, contact_height), (LIFT_START_Y, contact_height),
                     (END_Y, SIDE_TRANSFER_TCP_Z)):
            waypoint = Pose()
            waypoint.orientation = tool.rotation
            waypoint.position.x = tool.translation.x
            waypoint.position.y = tool.translation.y + y + self.intercept_offset() - tcp.y
            waypoint.position.z = tool.translation.z + z - tcp.z
            req.waypoints.append(waypoint)
        # MoveIt's time parameterization is joint-speed based. Recover the
        # world y of each point, then assign time from belt displacement.
        solution = await_result(self.cartesian.call_async(req), 9)
        if solution.error_code.val != 1 or solution.fraction < 0.999:
            raise RuntimeError(f"Moving Cartesian path planned only {solution.fraction:.1%}.")
        trajectory = solution.solution
        joint_path = trajectory.joint_trajectory
        retained = []
        for point in joint_path.points:
            fk = GetPositionFK.Request()
            fk.header.frame_id = "world"
            fk.fk_link_names = ["tool0"]
            fk.robot_state.is_diff = True
            fk.robot_state.joint_state.name = list(joint_path.joint_names)
            fk.robot_state.joint_state.position = list(point.positions)
            result = await_result(self.fk.call_async(fk), 4)
            if result.error_code.val != 1 or not result.pose_stamped:
                raise RuntimeError("No FK for trajectory point.")
            y = result.pose_stamped[0].pose.position.y
            t = (tool.translation.y - y) / BELT_SPEED
            if not retained or t - retained[-1][0] >= 0.003:
                retained.append((max(0.0, t), point))
        if len(retained) < 3 or retained[-1][0] < 3.7:
            raise RuntimeError("Incomplete retimed trajectory.")
        for i, (t, point) in enumerate(retained):
            ns = round(t * 1e9)
            point.time_from_start = Duration(sec=ns // 10**9, nanosec=ns % 10**9)
            point.accelerations = []
            if 0 < i < len(retained) - 1:
                ta, a = retained[i - 1]
                tb, b = retained[i + 1]
                point.velocities = [(q1 - q0) / (tb - ta) for q0, q1 in zip(a.positions, b.positions)]
            else:
                point.velocities = [0.0] * len(point.positions)
        joint_path.points = [point for _, point in retained]
        return trajectory, tcp.y

    def intercept_start(self, track, start_y):
        previous_sim_time = self.now()
        sim_deadline = previous_sim_time + 20.0
        last_clock_progress = monotonic()
        # The ETA and trajectory use simulation time. Wall time only guards
        # against a paused Gazebo or a disconnected clock.
        while rclpy.ok():
            sim_now = self.now()
            if sim_now < previous_sim_time:
                raise RuntimeError("Gazebo clock moved backwards while waiting for the RGB interception.")
            if sim_now > previous_sim_time:
                previous_sim_time = sim_now
                last_clock_progress = monotonic()
            elif monotonic() - last_clock_progress >= 5.0:
                raise RuntimeError(f"Gazebo clock stopped advancing at {sim_now:.3f} s during RGB interception.")
            if sim_now >= sim_deadline:
                break
            msg = self.detection
            if msg.track_id != track:
                raise RuntimeError(
                    f"RGB track changed on the way to interception: expected={track}, "
                    f"observed={msg.track_id}, stamp={seconds(msg.header.stamp):.6f}, "
                    f"y={msg.position.y:.4f}, sim_time={self.now():.6f}."
                )
            forecast = self.forecast_by_color.get(self.color)
            if forecast is not None and forecast[0] == track:
                # ETA references y=+0.35 m. Use the remaining travel to
                # schedule the start of the belt-synchronized trajectory.
                latest_eta = forecast[1]
                start = self.scheduled_intercept(latest_eta, start_y)
                if self.factory_continuous and self.color == "green":
                    # The upstream speed estimate can start the arm early.
                    # Time the existing trajectory from a fresh position on the
                    # same track, using the conveyor's synchronized speed.
                    stamp = seconds(msg.header.stamp)
                    if not 0 <= sim_now - stamp <= 0.15:
                        sleep(0.01)
                        continue
                    y = ETA_Y_SCALE * msg.position.y + ETA_Y_OFFSET
                    start = stamp + (y - start_y) / BELT_SPEED
                    if sim_now >= start:
                        self.get_logger().info(
                            f"Green pickup RGB phase: track={track}, y={y:.4f}, "
                            f"stamp={stamp:.3f}, start={start:.3f}, sim_time={sim_now:.3f}."
                        )
                if sim_now >= start:
                    if sim_now - start > 0.10:
                        raise InterceptionMiss(
                            f"planned start={start:.3f}s, current={sim_now:.3f}s; intersection window elapsed"
                        )
                    return latest_eta, start
            sleep(0.01)
        forecast = self.forecast_by_color.get(self.color)
        if forecast is not None and forecast[0] == track:
            start = self.scheduled_intercept(forecast[1], start_y)
            raise InterceptionMiss(
                f"RGB interception wait expired: track={track}, eta={forecast[1]:.3f}, "
                f"scheduled_start={start:.3f}, sim_time={self.now():.3f}."
            )
        raise InterceptionMiss(f"No accepted RGB arrival forecast for track {track}; sim_time={self.now():.3f}.")

    def follow(self, trajectory, top, report):
        start = self.now()
        handle = await_result(self.execute.send_goal_async(
            ExecuteTrajectory.Goal(trajectory=trajectory)), 5)
        if not handle.accepted:
            raise RuntimeError("MoveIt rejected synchronized execution.")
        future = handle.get_result_async()
        issued = False
        best = None
        samples = []
        deadline = monotonic() + 18
        try:
            while not future.done() and monotonic() < deadline:
                if (self.factory_trial and (self.belt is None
                        or abs(self.belt[1] - BELT_SPEED) > 0.005)):
                    raise RuntimeError("The conveyor command changed during synchronized pickup.")
                try:
                    # Gazebo ground truth gates the attachment and measures
                    # accuracy. RGB ETA determines when execution starts.
                    pose = self.tcp()
                    p, q = pose.translation, pose.rotation
                    x, y, z, _ = self.carton(self.box_name)
                except (RuntimeError, TransformException):
                    sleep(0.01)
                    continue
                stamp = self.now()
                samples.append((stamp, p.y, y))
                offset = self.intercept_offset()
                if LIFT_START_Y + offset + 0.01 <= p.y <= CONTACT_Y + offset + 0.005:
                    xy = math.hypot(p.x - x, p.y - y)
                    height_gap = p.z - (z + CARTON_SIZE[2] / 2)
                    if best is None or xy < best:
                        best = xy
                    previous = next((sample for sample in reversed(samples)
                                     if stamp - sample[0] >= 0.20), None)
                    relative_speed = math.inf
                    if previous is not None:
                        relative_speed = ((p.y - previous[1]) - (y - previous[2])) / (stamp - previous[0])
                    if (not self.preview and self.states.get(self.box_name.removeprefix("box_")) != "attached"
                            and xy <= 0.012 and abs(height_gap - SUCTION_GAP) <= 0.006
                            and abs(relative_speed) <= 0.04
                            and 1 - 2 * (q.x*q.x + q.y*q.y) <= -0.995):
                        slot = self.box_name.removeprefix("box_")
                        if not issued:
                            self.check_suction(slot)
                        self.attach[slot].publish(Empty())
                        if not issued:
                            report.update(contact_sim_time=stamp, contact_xy_error_mm=xy * 1000,
                                          contact_gap_mm=height_gap * 1000,
                                          contact_relative_speed_mps=relative_speed,
                                          belt_command_at_contact_mps=self.belt_command)
                            issued = True
                sleep(0.018)
            if not future.done() or future.result().result.error_code.val != 1:
                raise RuntimeError("Synchronized trajectory did not finish.")
        finally:
            if not future.done():
                handle.cancel_goal_async()
            report.update(execution_start_sim_time=start, best_contact_xy_mm=None if best is None else best * 1000,
                          tracking_samples=samples)
        if best is None or best > 0.012:
            raise RuntimeError("The TCP did not enter the moving contact tolerance.")
        if not self.preview and (not issued or self.states.get(self.box_name.removeprefix("box_")) != "attached"
                                 or self.carton(self.box_name)[2] < top + 0.05):
            raise RuntimeError("Moving grasp was not retained during the lift.")

    def run(self):
        if self.factory_mode != self.factory_trial or self.mode not in (
                "moving_preview", "moving_pick", "moving_auto", "moving_fallback", "moving_continuous",
                "factory_moving", "factory_moving_continuous"):
            raise RuntimeError("Moving-pick trials require an isolated bench and an explicit trial mode.")
        if self.sequence and not self.continuous:
            raise RuntimeError("The four-color sequence requires continuous conveyor mode.")
        if self.automatic:
            # Keep the action server available until the isolated launch exits.
            while rclpy.ok():
                sleep(0.1)
            return
        self.run_trial()

    def stopped_fallback(self, report, goal):
        # Only a pre-descent miss may use the existing stopped picker.
        # Wait for the same carton to reach the normal station before braking.
        if self.states.get(self.box_name.removeprefix("box_")) != "detached" or self.carton(self.box_name)[1] < 0.06:
            raise RuntimeError("Fallback unavailable: carton is beyond the safe stopping window.")
        self.wait_for(lambda: self.carton(self.box_name)[1] <= 0.12,
                      "Fallback carton never reached the stop station.", timeout=60 if self.factory_trial else 8)
        if self.carton(self.box_name)[1] < 0.06:
            raise RuntimeError("Fallback stop window was missed.")
        self.belt_command = 0.0
        self.send_belt()
        report["fallback"] = True
        self.feedback(goal, "STOPPED_FALLBACK")
        self.wait_for(lambda: self.belt is not None and self.belt[1] == 0.0
                      and monotonic() - self.belt[0] > 0.4,
                      "Fallback belt did not settle.")
        placement = None
        if self.factory_trial:
            layer, column = divmod(goal.request.slot_index, 6)
            placement = (self.box_name.removeprefix("box_"), layer, column)
        response = self.run_pick(Trigger.Response(), False, None, placement=placement)
        if not response.success:
            raise RuntimeError(response.message)
        report.update(placed=True, placed_center=self.carton(self.box_name)[:3])

    def finish_lift_at_saved_start(self, path, clearance):
        if path.suffix != ".cdr":
            names = json.loads(path.read_text())["segments"]
            if not names or any(Path(name).name != name for name in names):
                raise RuntimeError(f"{path.name}: invalid transfer manifest.")
            path = path.parent / names[0]
        saved = deserialize_message(path.read_bytes(), RobotTrajectory).joint_trajectory
        if (not saved.points or len(saved.joint_names) != len(UR_JOINTS)
                or set(saved.joint_names) != set(UR_JOINTS)):
            raise RuntimeError(f"{path.name}: missing or invalid starting joints.")
        sample = self.joint_sample
        if sample is None or monotonic() - sample[0] > 1.5:
            raise RuntimeError("Current joints are unavailable for the moving lift handoff.")
        actual = dict(zip(UR_JOINTS, sample[1]))
        start = [actual[name] for name in saved.joint_names]
        delta = [end - pos for pos, end in zip(start, saved.points[0].positions)]
        maximum = max(map(abs, delta))
        if maximum <= 0.04:
            return
        if not math.isfinite(maximum) or maximum > 0.50:
            raise RuntimeError(f"Moving lift handoff requires {maximum:.3f} rad (limit 0.50 rad).")

        # Blend directly into the exact recorded joint position. Check every
        # sampled position with the carton attached before commanding the arm.
        joints = RobotTrajectory().joint_trajectory
        joints.joint_names = list(saved.joint_names)
        validity = GetStateValidity.Request(group_name="ur_manipulator")
        validity.robot_state.is_diff = True
        validity.robot_state.joint_state.name = list(saved.joint_names)
        fk = GetPositionFK.Request(fk_link_names=["gripper_tcp"])
        fk.header.frame_id = "world"
        duration = max(1.0, maximum * 4.0)
        steps = math.ceil(maximum / 0.012) * 2
        for index in range(steps + 1):
            t = index / steps
            fraction = t * t * (3.0 - 2.0 * t)
            positions = [pos + fraction * change for pos, change in zip(start, delta)]
            validity.robot_state.joint_state.position = positions
            fk.robot_state = validity.robot_state
            if not await_result(self.state_validity.call_async(validity), 2.0).valid:
                raise RuntimeError("Moving lift handoff would collide with the current scene.")
            pose = await_result(self.fk.call_async(fk), 2.0)
            if (pose.error_code.val != 1 or not pose.pose_stamped
                    or pose.pose_stamped[0].pose.position.z < clearance - 0.012):
                raise RuntimeError("Moving lift handoff would leave the transfer clearance.")
            sec, nsec = divmod(round(t * duration * 1e9), 10**9)
            joints.points.append(JointTrajectoryPoint(
                positions=positions, time_from_start=Duration(sec=sec, nanosec=nsec)))
        self.get_logger().info(f"moving lift handoff: matching saved start, correction {maximum:.3f} rad")
        self.run_trajectory("moving lift handoff", RobotTrajectory(joint_trajectory=joints))

    def run_trial(self, goal=None):
        report = {"color": self.color, "preview": self.preview, "success": False, "placed": False}
        with self.report.open("a" if self.sequence or self.factory_trial else "x") as stream:
            try:
                layer, column = divmod(goal.request.slot_index, 6) if goal is not None else (0, 0)
                if self.factory_trial:
                    # The manager spawns one active carton. Bind it by its belt
                    # location and color so reused colors use the right vacuum joint.
                    self.wait_for(lambda: self.cartons is not None, "No common-world carton poses.")
                    camera = self.cartons[1]
                    names = [model.name for model in camera.model
                             if model.name.removeprefix("box_") in CARTON_SLOTS
                             and CARTON_SLOTS[model.name.removeprefix("box_")][0] == self.color
                             and 0.55 <= camera.pose.position.x + model.pose.position.z <= 0.95]
                    if len(names) != 1:
                        raise RuntimeError("Expected one matching carton on the common belt.")
                    self.box_name = names[0]
                    self.fixed_transfer_file(self.color, layer, column)
                report.update(carton=self.box_name, layer=layer, column=column)
                self.wait_for(lambda: self.cartons is not None and self.joint_sample is not None
                              and self.execute.server_is_ready() and self.fk.service_is_ready()
                              and self.states.get(self.box_name.removeprefix("box_")) == "detached"
                              and self.detection is not None
                              and (goal is None or self.detection.track_id == goal.request.track_id)
                              and self.belt_output.get_subscription_count() > 0,
                              "Gazebo bench or RGB detection not ready.", timeout=60)
                # The runner owns the belt during the trial. A second
                # conveyor publisher would make the intercept unrepeatable.
                if self.count_publishers("/conveyor/cmd_vel") != 1:
                    raise RuntimeError("The trial needs exactly one conveyor command publisher.")
                camera = self.cartons[1]
                on_belt = [model.name for model in camera.model if model.name.startswith("box_")
                           and 0.55 <= camera.pose.position.x + model.pose.position.z <= 0.95]
                if on_belt != [self.box_name]:
                    raise RuntimeError(f"The isolated moving trial expects only {self.box_name} on the belt.")
                self.busy = True
                msg = self.detection
                if goal is not None and goal.request.track_id != msg.track_id:
                    raise RuntimeError("RGB track changed after the manager requested the pick.")
                report["track_id"] = msg.track_id
                self.update_collision_scene(self.box_name.removeprefix("box_"))
                self.move("moving pick standby", msg.position.x, START_Y + self.intercept_offset(),
                          msg.position.z + 0.095,
                          msg.yaw, front_pick=True)
                trajectory, start_y = self.make_trajectory(msg.position.z)
                self.belt_command = BELT_SPEED
                self.send_belt()
                if self.factory_trial:
                    self.wait_for(lambda: self.belt is not None
                                  and abs(self.belt[1] - BELT_SPEED) <= 0.005,
                                  "The manager or conveyor did not grant moving permission.", timeout=3)
                report["intercept_ready_sim_time"] = self.now()
                try:
                    eta, start = self.intercept_start(msg.track_id, start_y)
                except RuntimeError as error:
                    if self.factory_continuous:
                        raise
                    if self.factory_trial:
                        # A recovery is safe only before execution, for the same carton.
                        if not isinstance(error, InterceptionMiss):
                            raise
                        report["interception_miss"] = str(error)
                        self.stopped_fallback(report, goal)
                        report["success"] = True
                        return
                    if self.continuous and self.states.get(self.box_name.removeprefix("box_")) == "detached":
                        # A pre-descent miss needs no arm recovery. The
                        # isolated belt can carry the unpicked carton past.
                        report["pass_through"] = True
                        raise
                    if goal is None:
                        raise
                    self.stopped_fallback(report, goal)
                    report["success"] = True
                    return
                report.update(rgb_eta_sim_time=eta, planned_start_sim_time=start)
                if self.mode == "moving_fallback":
                    report["injected_miss"] = True
                    self.stopped_fallback(report, goal)
                    report["success"] = True
                    return
                self.feedback(goal, "SYNC_DESCEND")
                self.follow(trajectory, msg.position.z, report)
                report["lift_verified"] = not self.preview
                if not self.preview:
                    self.update_collision_scene(self.box_name.removeprefix("box_"), attached=True)
                    x, y, _ = pallet_slot_pose(self.color, column, self.pallets, self.slot_spacing)
                    transfer_z = (TRANSFER_TCP_Z if self.pallets[self.color][0] < 0.0 and abs(x) <= 0.85
                                  else SIDE_TRANSFER_TCP_Z)
                    # The moving lift hands off at the existing clearance
                    # height before running the same color-specific transfer.
                    if abs(self.tcp().translation.z - transfer_z) > 0.005:
                        self.vertical("match approved clearance", transfer_z)
                    if self.factory_trial:
                        saved_path = self.fixed_transfer_file(self.color, layer, column)
                        if saved_path:
                            self.finish_lift_at_saved_start(saved_path, transfer_z)
                    self.place_attached_carton(
                        self.box_name.removeprefix("box_"), self.color, layer, column, transfer_z, goal,
                    )
                    sleep(0.35)
                    px, py, pz, _ = self.carton(self.box_name)
                    report["placed_center"] = [px, py, pz]
                    report["placed"] = math.hypot(px - x, py - y) <= 0.04 and abs(pz - (0.21 + layer * CARTON_SIZE[2])) <= 0.02
                    if not report["placed"]:
                        raise RuntimeError(f"The carton did not settle on {self.color} pallet slot {layer}:{column}.")
                report["success"] = True
            except (RuntimeError, TransformException) as error:
                report["error"] = str(error)
                raise
            finally:
                # Keep the belt running after a completed placement. A
                # motion or grasp fault still stops the isolated bench.
                if not (self.continuous and (report["success"] or report.get("pass_through"))):
                    self.belt_command = 0.0
                self.send_belt()
                report["belt_command_at_result_mps"] = (
                    self.belt[1] if self.factory_continuous and self.belt is not None else self.belt_command
                )
                self.busy = False
                self.write_result(stream, report)


if __name__ == "__main__":
    raise SystemExit(main(MovingPickTrial))
