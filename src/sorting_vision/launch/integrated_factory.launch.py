"""Run the team factory with the sorting cell's simulation physics profile."""
import os
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler, TimerAction)
from launch.event_handlers import OnShutdown
from launch.conditions import UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def launch_factory(context):
    share = Path(get_package_share_directory("factory_gazebo"))
    headless = LaunchConfiguration("headless").perform(context)
    person = LaunchConfiguration("with_person").perform(context)
    files = TemporaryDirectory(prefix="sorting_factory_")
    # Keep the generated world and bridge config alive for the launch.
    directory = Path(files.name)
    xml = subprocess.check_output(
        ["xacro", str(share / "worlds/factory.sdf.xacro")],
        env=dict(os.environ, FACTORY_WITH_PERSON=person), text=True,
    )
    root = ET.fromstring(xml)
    world = root.find("world")
    physics = world.find("physics")
    if physics is None:
        physics = ET.SubElement(world, "physics", {"name": "sorting_integration", "type": "ignored"})
    ET.SubElement(physics, "max_step_size").text = "0.002"
    ET.SubElement(physics, "real_time_factor").text = "1"
    ET.SubElement(ET.SubElement(physics, "dart"), "collision_detector").text = "bullet"
    world_path = directory / "factory.sdf"
    ET.ElementTree(root).write(world_path)
    bridge_file = directory / "bridge.yaml"
    bridge_file.write_text(yaml.safe_dump([
        {"ros_topic_name": "/clock", "gz_topic_name": "/world/factory/clock",
         "ros_type_name": "rosgraph_msgs/msg/Clock", "gz_type_name": "gz.msgs.Clock",
         "direction": "GZ_TO_ROS"},
        {"service_name": "/world/factory/create", "ros_type_name": "ros_gz_interfaces/srv/SpawnEntity",
         "gz_req_type_name": "gz.msgs.EntityFactory", "gz_rep_type_name": "gz.msgs.Boolean"},
    ]))
    own_launch = Path(get_package_share_directory("sorting_vision")) / "launch"
    forklift_launch = Path(get_package_share_directory("forklift_navigation")) / "launch"
    return [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=lambda _: files.cleanup())])),
        ExecuteProcess(cmd=["gz", "sim", "-r", "-s", "--headless-rendering", str(world_path)], output="screen"),
        ExecuteProcess(cmd=["gz", "sim", "-g"],
                       condition=UnlessCondition(LaunchConfiguration("headless")), output="screen"),
        Node(package="ros_gz_bridge", executable="parameter_bridge", name="factory_common_bridge",
             parameters=[{"config_file": str(bridge_file)}]),
        # Let the existing forklift detach and settle the four initial
        # pallets before inserting a second articulated model into the world.
        TimerAction(period=24.0, actions=[
            IncludeLaunchDescription(PythonLaunchDescriptionSource(str(own_launch / "sorting_vision.launch.py"))),
        ]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(forklift_launch / "sim_nav.launch.py")),
            launch_arguments={"start_world": "false", "headless": headless, "with_person": person}.items(),
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("headless", default_value="true"),
        DeclareLaunchArgument("with_person", default_value="false"),
        OpaqueFunction(function=launch_factory),
    ])
