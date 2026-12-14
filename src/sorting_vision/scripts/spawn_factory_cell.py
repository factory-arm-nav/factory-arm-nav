#!/usr/bin/env python3
"""Load the sorting equipment into the existing factory world."""
import argparse
from math import atan, cos, isfinite, sin, tan
import os
from pathlib import Path
from time import monotonic, sleep
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers
from moveit_msgs.srv import GetMotionPlan, GetPositionIK
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.entity_pb2 import Entity
from gz.msgs10.entity_factory_v_pb2 import EntityFactory_V
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node
import yaml

from vacuum_pick import STARTUP_IK_TIMEOUT, UR_JOINTS


def wait_for_active_controller(node, controller_name, timeout):
    client = node.create_client(ListControllers, "/controller_manager/list_controllers")
    deadline = monotonic() + timeout
    last_state = "list service unavailable"
    while rclpy.ok() and monotonic() < deadline:
        if not client.wait_for_service(timeout_sec=min(0.5, max(0.0, deadline - monotonic()))):
            continue
        future = client.call_async(ListControllers.Request())
        rclpy.spin_until_future_complete(
            node, future, timeout_sec=min(1.0, max(0.0, deadline - monotonic()))
        )
        if future.done():
            last_state = next(
                (item.state for item in future.result().controller if item.name == controller_name),
                "not listed",
            )
            if last_state == "active":
                return
        else:
            future.cancel()
            last_state = "list request timed out"
        sleep(min(0.1, max(0.0, deadline - monotonic())))
    raise SystemExit(f"UR10e controller {controller_name} did not become active (last state: {last_state}).")


def wait_for_world_clock(node, timeout):
    first = last = None
    advances = 0

    def receive(message):
        nonlocal first, last, advances
        stamp = rclpy.time.Time.from_msg(message.clock).nanoseconds
        if last is None or stamp < last:
            first, advances = stamp, 0
        elif stamp > last:
            advances += 1
        last = stamp

    node.create_subscription(Clock, "/clock", receive, qos_profile_sensor_data)
    deadline = monotonic() + timeout
    while rclpy.ok() and monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
        if advances >= 3 and last - first >= 100_000_000:
            node.get_logger().info("Factory /clock is advancing; starting the robot launch processes.")
            return
    raise SystemExit(f"Factory /clock did not start advancing in {timeout} s "
                     f"(publishers={node.count_publishers('/clock')}, advances={advances}, last_ns={last}).")


def wait_for_planning_inputs(node, timeout):
    clock_stamp = joint_stamp = None
    clock_advanced_at = joints_received_at = float("-inf")
    clock_samples = clock_advances = joint_samples = valid_joint_samples = 0

    def receive_clock(message):
        nonlocal clock_stamp, clock_advanced_at, clock_samples, clock_advances
        clock_samples += 1
        stamp = rclpy.time.Time.from_msg(message.clock).nanoseconds
        if clock_stamp is not None and stamp > clock_stamp:
            clock_advanced_at = monotonic()
            clock_advances += 1
        elif clock_stamp is None or stamp < clock_stamp:
            clock_advanced_at = float("-inf")
        clock_stamp = stamp

    def receive_joints(message):
        nonlocal joint_stamp, joints_received_at, joint_samples, valid_joint_samples
        joint_samples += 1
        joints = dict(zip(message.name, message.position))
        if all(name in joints and isfinite(joints[name]) for name in UR_JOINTS):
            valid_joint_samples += 1
            joint_stamp = rclpy.time.Time.from_msg(message.header.stamp).nanoseconds
            joints_received_at = monotonic()

    node.create_subscription(Clock, "/clock", receive_clock, qos_profile_sensor_data)
    node.create_subscription(JointState, "/joint_states", receive_joints, qos_profile_sensor_data)
    ik = node.create_client(GetPositionIK, "/compute_ik")
    plan = node.create_client(GetMotionPlan, "/plan_kinematic_path")
    deadline = monotonic() + timeout
    pending = []
    while rclpy.ok() and monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=min(0.2, max(0.0, deadline - monotonic())))
        now = monotonic()
        pending = []
        # Check clock progress and ROS timestamps as well as receipt time so
        # old joint messages or a paused simulator cannot start the first MoveIt request.
        if now - clock_advanced_at > 2.0:
            pending.append("advancing /clock")
        if (joint_stamp is None or clock_stamp is None or joint_stamp <= 0
                or now - joints_received_at > 2.0 or abs(clock_stamp - joint_stamp) > 500_000_000):
            pending.append("fresh UR10e /joint_states")
        if not ik.service_is_ready():
            pending.append("/compute_ik")
        if not plan.service_is_ready():
            pending.append("/plan_kinematic_path")
        if not pending:
            node.get_logger().info("Gazebo clock, six UR10e joints, and MoveIt services are ready.")
            return
    # Separate missing ROS traffic from a frozen clock or stale UR timestamps.
    clock_detail = (f"/clock samples={clock_samples}, advances={clock_advances}, "
                    f"publishers={node.count_publishers('/clock')}, last_ns={clock_stamp}")
    joint_detail = (f"/joint_states samples={joint_samples}, UR10e samples={valid_joint_samples}, "
                    f"publishers={node.count_publishers('/joint_states')}, last_ur_ns={joint_stamp}")
    raise SystemExit(f"UR10e planning inputs not ready: {', '.join(pending) or 'ROS shut down'}. "
                     f"{clock_detail}. {joint_detail}.")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("phase", choices=("clock", "clear", "equipment"))
    parser.add_argument("--reject-bin", choices=("true", "false"), default="false")
    args, _ = parser.parse_known_args()
    phase = args.phase
    if phase == "clock":
        rclpy.init(args=[])
        clock_node = rclpy.create_node("sorting_world_clock_check")
        try:
            wait_for_world_clock(clock_node, timeout=65)
        finally:
            clock_node.destroy_node()
            rclpy.try_shutdown()
        return
    gz = Node()
    if phase == "clear":
        deadline = monotonic() + 40
        while monotonic() < deadline and "/world/factory/remove" not in gz.service_list():
            sleep(0.2)
        placeholders = ["conveyor_placeholder"]
        if args.reject_bin == "true":
            # The factory placeholder is solid and would stop cartons above the tray.
            placeholders.append("reject_bin_placeholder")
        for name in placeholders:
            ok, response = gz.request("/world/factory/remove",
                                      Entity(name=name, type=Entity.MODEL), Entity, Boolean, 5000)
            if not ok or not response.data:
                raise SystemExit(f"Could not replace factory model {name}.")
        return
    # Physical equipment is added after Gazebo's initial joint hold.
    rclpy.init(args=[])
    node = rclpy.create_node("sorting_equipment_loader")
    try:
        controller_name = "joint_trajectory_controller"
        controller = ActionClient(node, FollowJointTrajectory, f"/{controller_name}/follow_joint_trajectory")
        park = node.create_client(Trigger, "/sorting_vacuum_pick/initialize")
        if not controller.wait_for_server(timeout_sec=75):
            raise SystemExit("UR10e joint trajectory action server is not ready.")
        if not park.wait_for_service(timeout_sec=15):
            raise SystemExit("UR10e initialization service is not ready.")
        # An advertised action can reject goals until ros2_control activates the controller.
        wait_for_active_controller(node, controller_name, timeout=60)
        for attempt in range(2):
            wait_for_planning_inputs(node, timeout=45)
            node.get_logger().info(f"{controller_name} is active; requesting the UR10e startup pose.")
            future = park.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(node, future, timeout_sec=80)
            response = future.result() if future.done() else None
            # The first IK request cannot move the arm. Later timeouts may
            # happen after a trajectory was sent, so never resubmit those.
            if response is None or response.success or response.message != STARTUP_IK_TIMEOUT or attempt:
                break
            node.get_logger().warning("First startup IK timed out; rechecking inputs before one retry.")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    if response is None or not response.success:
        raise SystemExit("UR10e could not reach its startup pose: "
                         + (response.message if response else "initialization service timed out after 80 s"))
    print("UR10e startup pose reached.", flush=True)
    # The forklift spawner releases the startup joints before sorting is
    # launched. Restore the documented starting poses after that release.
    share = Path(get_package_share_directory("factory_gazebo"))
    zones = yaml.safe_load((share / "config/zone_poses.yaml").read_text())
    poses = Pose_V()
    for color, zone in zones["pallets"].items():
        center = zone["center"]
        pose = poses.pose.add()
        pose.name = zones["pallet_name_format"].format(color=color.lower(), gen=0)
        pose.position.x, pose.position.y, pose.position.z = center["x"], center["y"], 0.002
        pose.orientation.z, pose.orientation.w = sin(center["yaw"]/2), cos(center["yaw"]/2)
    ok, response = gz.request("/world/factory/set_pose_vector", poses, Pose_V, Boolean, 5000)
    if not ok or not response.data:
        raise SystemExit("Could not restore the common starting pallet poses.")
    share = Path(get_package_share_directory("sorting_vision"))
    models = ET.parse(share / "worlds/sorting_bench.sdf").findall("world/model")
    request = EntityFactory_V()
    for model in models:
        name = model.attrib["name"]
        if name == "conveyor":
            model.find("pose").text = "0.75 0.50 0.50 0 0 -1.57079632679"
            for size in model.findall(".//box/size"):
                size.text = "4.0 0.4 0.1"
        elif name not in {"overhead_camera", "conveyor_stands"}:
            continue
        if name == "overhead_camera":
            if os.path.exists("/dev/dxg") and os.environ.get("DISPLAY"):
                rate_el = model.find(".//sensor[@name='overhead_rgb']/update_rate")
                if rate_el is not None:
                    rate_el.text = "60"
            if args.reject_bin == "true":
                # Widen the tracked view while retaining the inspection camera's
                # original center, height and pixel scale for the learned detector.
                camera = model.find(".//sensor[@name='overhead_rgb']/camera")
                fov = camera.find("horizontal_fov")
                width = camera.find("image/width")
                fov.text = str(2 * atan(tan(float(fov.text) / 2) * 1200 / int(width.text)))
                width.text = "1200"
        if name == "conveyor_stands":
            link = model.find("link")
            for child in list(link):
                pose = child.findtext("pose", "").split()
                if pose and float(pose[1]) > 2.5:
                    link.remove(child)
        entry = request.data.add()
        entry.name = name
        entry.sdf = '<sdf version="1.9">' + ET.tostring(model, encoding="unicode") + '</sdf>'

    if args.reject_bin == "true":
        # The factory belt ends at world y=-1.50. The carton falls into this tray.
        tray = request.data.add()
        tray.name = "sorting_reject_tray"
        model = ET.Element("model", {"name": tray.name})
        ET.SubElement(model, "static").text = "true"
        ET.SubElement(model, "pose").text = "0.75 -1.83 0 0 0 0"
        link = ET.SubElement(model, "link", {"name": "tray"})
        for name, pose, size in (
            ("floor", "0 0 .07 0 0 0", ".56 .64 .10"),
            ("end", "0 -.30 .19 0 0 0", ".56 .04 .24"),
            ("left", "-.26 0 .19 0 0 0", ".04 .64 .24"),
            ("right", ".26 0 .19 0 0 0", ".04 .64 .24"),
        ):
            for kind in ("collision", "visual"):
                item = ET.SubElement(link, kind, {"name": name})
                ET.SubElement(item, "pose").text = pose
                box = ET.SubElement(ET.SubElement(item, "geometry"), "box")
                ET.SubElement(box, "size").text = size
        tray.sdf = '<sdf version="1.9">' + ET.tostring(model, encoding="unicode") + '</sdf>'

    ok, response = gz.request("/world/factory/create_multiple", request,
                              EntityFactory_V, Boolean, 10000)
    if not ok or not response.data:
        raise SystemExit("Could not spawn the factory sorting equipment.")
    print("Factory sorting equipment spawned.", flush=True)


if __name__ == "__main__":
    main()
