#!/usr/bin/env python3
"""Replay a recorded transfer in an isolated MoveIt instance without a controller."""
import argparse
from copy import deepcopy
import json
from pathlib import Path

import numpy as np
import rclpy
from controller_manager_msgs.srv import ListControllers
from moveit_msgs.msg import PlanningScene, RobotTrajectory
from moveit_msgs.srv import ApplyPlanningScene, GetMotionPlan, GetPositionFK, GetStateValidity
from rclpy.serialization import deserialize_message


def call(node, client, request):
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=15.0)
    if not future.done():
        future.cancel()
        raise RuntimeError(f"Timed out calling {client.srv_name}")
    return future.result()


def service(node, kind, name):
    client = node.create_client(kind, name)
    if not client.wait_for_service(timeout_sec=20):
        raise RuntimeError(f"Service unavailable: {name}")
    return client


def joint_samples(trajectory, count=41):
    joints = trajectory.joint_trajectory
    positions = np.asarray([point.positions for point in joints.points], dtype=float)
    if not len(positions):
        raise RuntimeError("The plan has no joint positions.")
    # Compare equal fractions of joint-space travel rather than matching waypoint indices.
    distances = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(positions, axis=0), axis=1))]
    distances, unique = np.unique(distances, return_index=True)
    grid = np.linspace(0.0, distances[-1], count)
    samples = np.column_stack([np.interp(grid, distances, axis[unique]) for axis in positions.T])
    return joints.joint_names, positions, samples


def measure(node, trajectory, motion, fk, validity):
    names, positions, samples = joint_samples(trajectory)
    tcp, orientation, valid = [], [], []
    state = deepcopy(motion.start_state)
    for position in samples:
        # Retain the recorded attached carton and the same constraints for every check.
        state.joint_state.name = names
        state.joint_state.position = position.tolist()
        request = GetPositionFK.Request(robot_state=state, fk_link_names=["gripper_tcp"])
        request.header.frame_id = "world"
        pose = call(node, fk, request)
        if pose.error_code.val != 1:
            raise RuntimeError(f"Forward kinematics failed: {pose.error_code.val}")
        palm = pose.pose_stamped[0].pose
        tcp.append([palm.position.x, palm.position.y, palm.position.z])
        orientation.append([palm.orientation.x, palm.orientation.y, palm.orientation.z, palm.orientation.w])
        check = GetStateValidity.Request(
            robot_state=state, group_name=motion.group_name, constraints=motion.path_constraints,
        )
        valid.append(call(node, validity, check).valid)
    return {
        "samples": samples.tolist(),
        "joint_names": names,
        "tcp": tcp,
        "orientation": orientation,
        "valid_samples": sum(valid),
        "sample_count": len(samples),
        "signed_joint_travel_rad": (positions[-1] - positions[0]).tolist(),
        "wrist_3_travel_rad": float(np.abs(np.diff(positions[:, names.index("wrist_3_joint")])).sum()),
    }


def summarize(reference, measured):
    order = [measured["joint_names"].index(name) for name in reference["joint_names"]]
    joints = np.asarray(reference["samples"]) - np.asarray(measured["samples"])[:, order]
    tcp = np.asarray(reference["tcp"]) - np.asarray(measured["tcp"])
    dot = np.sum(np.asarray(reference["orientation"]) * np.asarray(measured["orientation"]), axis=1)
    return {
        "max_joint_delta_rad": float(np.max(np.abs(joints))),
        "max_tcp_delta_mm": float(1000.0 * np.max(np.linalg.norm(tcp, axis=1))),
        "max_tool_rotation_delta_deg": float(np.degrees(2.0 * np.arccos(np.clip(np.abs(dot), 0.0, 1.0))).max()),
        "min_tcp_height_m": min(point[2] for point in measured["tcp"]),
        "valid_samples": measured["valid_samples"],
        "sample_count": measured["sample_count"],
        "wrist_3_travel_rad": measured["wrist_3_travel_rad"],
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--runs", type=int, default=3)
    args = parser.parse_args()
    if args.runs < 1 or not (args.capture / "executed").is_file():
        parser.error("Supply a completed transfer capture and at least one run.")
    # A fresh request on every pass preserves the exact captured joint start
    # even though the FK and collision probes modify their local robot state.
    request_bytes = (args.capture / "request.cdr").read_bytes()
    scene = deserialize_message((args.capture / "scene.cdr").read_bytes(), PlanningScene)
    approved = deserialize_message((args.capture / "trajectory.cdr").read_bytes(), RobotTrajectory)
    rclpy.init(args=[])
    node = rclpy.create_node("compare_transfer_plans")
    try:
        apply = service(node, ApplyPlanningScene, "/apply_planning_scene")
        # Applying the recorded scene must never replace the scene of a running cell.
        manager = node.create_client(ListControllers, "/controller_manager/list_controllers")
        if manager.wait_for_service(timeout_sec=0.5):
            raise RuntimeError("Use a separate ROS domain with a planning-only MoveIt instance.")
        plan = service(node, GetMotionPlan, "/plan_kinematic_path")
        fk = service(node, GetPositionFK, "/compute_fk")
        validity = service(node, GetStateValidity, "/check_state_validity")
        if not call(node, apply, ApplyPlanningScene.Request(scene=scene)).success:
            raise RuntimeError("MoveIt rejected the recorded planning scene.")
        reference = measure(node, approved, deserialize_message(request_bytes, GetMotionPlan.Request).motion_plan_request,
                            fk, validity)
        results = []
        for _ in range(args.runs):
            request = deserialize_message(request_bytes, GetMotionPlan.Request)
            response = call(node, plan, request).motion_plan_response
            result = {"moveit_code": response.error_code.val, "planning_time_s": response.planning_time}
            if response.error_code.val == 1:
                measured = measure(node, response.trajectory, request.motion_plan_request, fk, validity)
                result.update(summarize(reference, measured))
            results.append(result)
            print(json.dumps(result), flush=True)
        args.output.write_text(json.dumps({"reference": summarize(reference, reference), "runs": results}, indent=2))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
