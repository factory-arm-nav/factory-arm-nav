#!/usr/bin/env python3
"""Load the sorting equipment into the existing factory world."""
import argparse
from math import cos, sin
from pathlib import Path
from time import monotonic, sleep
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers
import rclpy
from rclpy.action import ActionClient
from std_srvs.srv import Trigger
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.entity_pb2 import Entity
from gz.msgs10.entity_factory_v_pb2 import EntityFactory_V
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node
import yaml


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


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("phase", choices=("clear", "equipment"))
    args, _ = parser.parse_known_args()
    phase = args.phase
    gz = Node()
    if phase == "clear":
        deadline = monotonic() + 40
        while monotonic() < deadline and "/world/factory/remove" not in gz.service_list():
            sleep(0.2)
        ok, response = gz.request("/world/factory/remove",
                                  Entity(name="conveyor_placeholder", type=Entity.MODEL),
                                  Entity, Boolean, 5000)
        if not ok or not response.data:
            raise SystemExit("Could not replace the factory conveyor placeholder.")
        return
    # Physical equipment is added after Gazebo's initial joint hold.
    rclpy.init(args=[])
    node = rclpy.create_node("sorting_equipment_loader")
    try:
        controller_name = "joint_trajectory_controller"
        controller = ActionClient(node, FollowJointTrajectory, f"/{controller_name}/follow_joint_trajectory")
        park = node.create_client(Trigger, "/sorting_vacuum_pick/initialize")
        if not controller.wait_for_server(timeout_sec=75) or not park.wait_for_service(timeout_sec=15):
            raise SystemExit("UR10e action server or initialization service is not ready.")
        # An advertised action can reject goals until ros2_control activates the controller.
        wait_for_active_controller(node, controller_name, timeout=60)
        node.get_logger().info(f"{controller_name} is active; requesting the UR10e startup pose.")
        future = park.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=80)
        response = future.result() if future.done() else None
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    if response is None or not response.success:
        raise SystemExit("UR10e could not reach its startup pose: "
                         + (response.message if response else "timeout"))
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
        if name == "conveyor_stands":
            link = model.find("link")
            for child in list(link):
                pose = child.findtext("pose", "").split()
                if pose and float(pose[1]) > 2.5:
                    link.remove(child)
        entry = request.data.add()
        entry.name = name
        entry.sdf = '<sdf version="1.9">' + ET.tostring(model, encoding="unicode") + '</sdf>'

    ok, response = gz.request("/world/factory/create_multiple", request,
                              EntityFactory_V, Boolean, 10000)
    if not ok or not response.data:
        raise SystemExit("Could not spawn the factory sorting equipment.")
    print("Factory sorting equipment spawned.", flush=True)


if __name__ == "__main__":
    main()
