"""Run the team factory with the sorting cell's simulation physics profile."""
import os
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, EmitEvent, ExecuteProcess,
                            IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler,
                            SetEnvironmentVariable, TimerAction)
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.conditions import IfCondition, UnlessCondition
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def launch_factory(context):
    share = Path(get_package_share_directory("factory_gazebo"))
    headless = LaunchConfiguration("headless").perform(context)
    person = LaunchConfiguration("with_person").perform(context)
    with_forklift = LaunchConfiguration("start_forklift").perform(context) == "true"
    pedestal_collision = LaunchConfiguration("pedestal_collision").perform(context) == "true"
    files = TemporaryDirectory(prefix="sorting_factory_")
    # Keep the generated world and bridge config alive for the launch.
    directory = Path(files.name)
    wsl_gpu = os.path.exists("/dev/dxg") and bool(os.environ.get("DISPLAY"))
    xml = subprocess.check_output(
        ["xacro", str(share / "worlds/factory.sdf.xacro")],
        env=dict(os.environ, FACTORY_WITH_PERSON=person,
                 FACTORY_CELL_CAM_HZ="60" if wsl_gpu else "2",
                 FACTORY_OVERVIEW_CAM_HZ="30" if wsl_gpu else "1"), text=True,
    )
    root = ET.fromstring(xml)
    world = root.find("world")
    if not pedestal_collision:
        # The UR10e now occupies the origin in this generated world.
        for pedestal in world.findall("model[@name='arm_pedestal']"):
            world.remove(pedestal)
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
         # Match the standard ROS clock QoS so subscribers receive current simulation time.
         "direction": "GZ_TO_ROS", "qos_profile": "CLOCK"},
        {"service_name": "/world/factory/create", "ros_type_name": "ros_gz_interfaces/srv/SpawnEntity",
         "gz_req_type_name": "gz.msgs.EntityFactory", "gz_rep_type_name": "gz.msgs.Boolean"},
        # Overhead sorting-cell and whole-factory cameras for the web dashboard.
        {"ros_topic_name": "/cell_cam/image_raw", "gz_topic_name": "/cell_cam/image_raw",
         "ros_type_name": "sensor_msgs/msg/Image", "gz_type_name": "gz.msgs.Image",
         "direction": "GZ_TO_ROS"},
        {"ros_topic_name": "/factory_cam/image_raw", "gz_topic_name": "/factory_cam/image_raw",
         "ros_type_name": "sensor_msgs/msg/Image", "gz_type_name": "gz.msgs.Image",
         "direction": "GZ_TO_ROS"},
    ]))
    own_launch = Path(get_package_share_directory("sorting_vision")) / "launch"
    forklift_launch = Path(get_package_share_directory("forklift_navigation")) / "launch"
    # WSL Fast DDS shared-memory port locks can block ROS discovery. Keep
    # explicit transport settings and other DDS implementations intact.
    environment = context.environment
    use_wsl_udp = ("microsoft" in os.uname().release.lower()
                   and environment.get("RMW_IMPLEMENTATION", "") in (
                       "", "rmw_fastrtps_cpp", "rmw_fastrtps_dynamic_cpp")
                   and "FASTDDS_BUILTIN_TRANSPORTS" not in environment)
    transport = [SetEnvironmentVariable("FASTDDS_BUILTIN_TRANSPORTS", "UDPv4")] if use_wsl_udp else []
    clock_check = Node(package="sorting_vision", executable="spawn_factory_cell.py",
                       arguments=["clock"], output="screen")
    robot_launches = [
        # Let the existing forklift detach and settle the four initial
        # pallets before inserting a second articulated model into the world.
        TimerAction(period=24.0 if with_forklift else 2.0, actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(own_launch / "sorting_vision.launch.py")),
                launch_arguments={"moving_mode": LaunchConfiguration("moving_mode"),
                                  "moving_report": LaunchConfiguration("moving_report"),
                                  "quality_gate": LaunchConfiguration("quality_gate"),
                                  "carton_mass_sequence": LaunchConfiguration("carton_mass_sequence"),
                                  "suction_pressure_kpa": LaunchConfiguration("suction_pressure_kpa"),
                                  "suction_effective_area_cm2": LaunchConfiguration("suction_effective_area_cm2"),
                                  "suction_capacity_n": LaunchConfiguration("suction_capacity_n"),
                                  "suction_safety_factor": LaunchConfiguration("suction_safety_factor")}.items()),
        ]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(forklift_launch / "sim_nav.launch.py")),
            condition=IfCondition(LaunchConfiguration("start_forklift")),
            launch_arguments={"start_world": "false", "headless": headless, "with_person": person}.items(),
        ),
    ]
    defect_weights = Path.home() / "study/factory-arm-nav/models/carton_defect_yolo.pt"
    defect_script = Path.home() / "study/factory-arm-nav/src/sorting_vision/scripts/carton_defect_node.py"
    venv_py = Path.home() / "study/factory-arm-nav/.venv/bin/python"
    if defect_weights.exists() and defect_script.exists():
        py_bin = str(venv_py) if venv_py.exists() else "python3"
        robot_launches.append(
            TimerAction(period=26.0 if with_forklift else 4.0, actions=[
                ExecuteProcess(
                    cmd=[py_bin, str(defect_script), "--ros-args", "-p", f"weights:={defect_weights}"],
                    output="screen",
                ),
            ])
        )

    def start_robots(event, _):
        if event.returncode != 0:
            return [EmitEvent(event=Shutdown(reason="Factory clock startup check failed"))]
        return robot_launches

    gz_cmd = ["gz", "sim", "-r", "-s"] + ([] if wsl_gpu else ["--headless-rendering"]) + [str(world_path)]
    gz_env = {}
    if wsl_gpu:
        ld = os.environ.get("LD_LIBRARY_PATH", "")
        gz_env = {
            "GALLIUM_DRIVER": "d3d12",
            "MESA_D3D12_DEFAULT_ADAPTER_NAME": "NVIDIA",
            "LD_LIBRARY_PATH": f"/usr/lib/wsl/lib:{ld}" if ld else "/usr/lib/wsl/lib",
        }

    return transport + [
        AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", str(share / "models")),
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=lambda _: files.cleanup())])),
        RegisterEventHandler(OnProcessExit(target_action=clock_check, on_exit=start_robots)),
        ExecuteProcess(cmd=gz_cmd, additional_env=gz_env, output="screen"),
        ExecuteProcess(cmd=["gz", "sim", "-g"],
                       condition=UnlessCondition(LaunchConfiguration("headless")), output="screen"),
        Node(package="ros_gz_bridge", executable="parameter_bridge", name="factory_common_bridge",
             parameters=[{"config_file": str(bridge_file)}]),
        clock_check,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("headless", default_value="true"),
        DeclareLaunchArgument("with_person", default_value="false"),
        DeclareLaunchArgument("start_forklift", default_value="true"),
        DeclareLaunchArgument(
            "pedestal_collision", default_value="false", choices=["true", "false"],
            description="Restore the placeholder pedestal and its collision for comparison trials.",
        ),
        DeclareLaunchArgument("moving_mode", default_value="off", choices=["off", "shadow", "moving"]),
        DeclareLaunchArgument("quality_gate", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("moving_report", default_value="/tmp/factory_moving_pick.jsonl"),
        DeclareLaunchArgument("carton_mass_sequence", default_value="1",
                              description="Comma-separated Gazebo carton masses in kg"),
        DeclareLaunchArgument("suction_capacity_n", default_value="0.0"),
        DeclareLaunchArgument("suction_pressure_kpa", default_value="0.0"),
        DeclareLaunchArgument("suction_effective_area_cm2", default_value="0.0"),
        DeclareLaunchArgument("suction_safety_factor", default_value="2.0"),
        OpaqueFunction(function=launch_factory),
    ])
