"""Start the UR10e and MoveIt inside the standalone sorting bench."""

import os
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import AndSubstitution, NotSubstitution, OrSubstitution
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    share = Path(get_package_share_directory("sorting_vision"))
    projection_guard = Path(get_package_prefix("sorting_vision")) / "lib/libsorting_ompl_optional_projection.so"
    # The execution manager unloads its plugin before its ROS node is destroyed.
    # Retain the controller library while the node releases its callbacks.
    controller_plugin = (Path(get_package_prefix("moveit_simple_controller_manager"))
                         / "lib/libmoveit_simple_controller_manager.so")
    move_group_preload = ":".join(filter(
        None, (str(projection_guard), str(controller_plugin), os.environ.get("LD_PRELOAD")),
    ))
    rviz = LaunchConfiguration("rviz")
    vacuum_pick = LaunchConfiguration("vacuum_pick")
    world = ET.parse(share / "worlds/sorting_bench.sdf")
    # Each carton model has an independent Gazebo suction slot.
    vacuum_slots = [
        model.attrib["name"].removeprefix("box_")
        for model in world.findall("world/model")
        if model.attrib["name"].startswith("box_")
    ]
    def sorting_topic(topic):
        return PythonExpression([
            f"'/sorting{topic}' if '", LaunchConfiguration("factory_mode"),
            f"' == 'true' else '{topic}'",
        ])

    description_topic = sorting_topic("/robot_description")
    # Both robot descriptions define base_link. Keep their TF graphs
    # separate while retaining the tested UR joint and MoveIt group names.
    tf_remaps = [(topic, sorting_topic(topic)) for topic in ("/tf", "/tf_static")]
    description_xml = Command([
            "xacro ", str(share / "urdf/ur10e_vacuum.urdf.xacro"),
            " ur_type:=ur10e bench_vacuum:=", LaunchConfiguration("vacuum_pick"),
            " wrist_camera:=", LaunchConfiguration("wrist_camera"),
            " description_topic:=", description_topic,
            " simulation_controllers:=",
            str(share / "config/bench_controllers.yaml"),
    ])
    description = ParameterValue(description_xml, value_type=str)
    # MoveIt, TF, and the Gazebo spawner all consume the same robot description.
    moveit = (
        MoveItConfigsBuilder("ur", package_name="ur_moveit_config")
        .robot_description_semantic(share / "urdf/ur10e_vacuum.srdf.xacro")
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
        .to_dict()
    )
    moveit["robot_description"] = description
    # The shared simulator can drift a few hundredths of a radian while
    # planning under load. Contact alignment is still checked at the cups.
    moveit["trajectory_execution.allowed_start_tolerance"] = ParameterValue(
        PythonExpression(["0.04 if '", LaunchConfiguration("factory_mode"),
                          "' == 'true' else 0.01"]), value_type=float,
    )
    moveit["ompl"].setdefault("ur_manipulator", {})["longest_valid_segment_fraction"] = 0.002
    controllers = moveit["moveit_simple_controller_manager"]
    controllers["controller_names"] = ["joint_trajectory_controller"]
    controllers["joint_trajectory_controller"]["default"] = True

    return LaunchDescription([
        DeclareLaunchArgument("factory_mode", default_value="false"),
        DeclareLaunchArgument("world_name", default_value="sorting_bench"),
        DeclareLaunchArgument("world_file", default_value=str(share / "worlds/sorting_bench.sdf")),
        DeclareLaunchArgument("gui", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="false", description="Open RViz MotionPlanning"),
        DeclareLaunchArgument("arm_speed", default_value="0.42"),
        DeclareLaunchArgument("fixed_transfer_dir", default_value=""),
        DeclareLaunchArgument("stopped_pick_speedup", default_value="2.0"),
        DeclareLaunchArgument("suction_capacity_n", default_value="0.0"),
        DeclareLaunchArgument("suction_pressure_kpa", default_value="0.0"),
        DeclareLaunchArgument("suction_effective_area_cm2", default_value="0.0"),
        DeclareLaunchArgument("suction_safety_factor", default_value="2.0"),
        DeclareLaunchArgument("wrist_camera", default_value="false"),
        DeclareLaunchArgument("belt_speed", default_value="0.22"),
        DeclareLaunchArgument("auto_conveyor", default_value="true"),
        DeclareLaunchArgument("pick_station_bridge", default_value="false"),
        DeclareLaunchArgument("vacuum_pick", default_value="true"),
        DeclareLaunchArgument("pick_executable", default_value="vacuum_pick.py",
                              choices=["vacuum_pick.py", "verify_arm_week1.py", "verify_moving_pick.py"]),
        DeclareLaunchArgument("trial_mode", default_value="carry",
                              choices=["reach", "carry", "moving_preview", "moving_pick",
                                       "moving_auto", "moving_fallback", "moving_continuous", "factory_moving",
                                       "factory_moving_continuous"]),
        DeclareLaunchArgument("trial_count", default_value="20"),
        DeclareLaunchArgument("trial_color", default_value="blue"),
        DeclareLaunchArgument("trial_report", default_value="/tmp/sorting_arm_week1.jsonl"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / "launch/bench.launch.py")),
            condition=UnlessCondition(LaunchConfiguration("factory_mode")),
            launch_arguments={
                "gui": LaunchConfiguration("gui"),
                "world_file": LaunchConfiguration("world_file"),
                "belt_speed": LaunchConfiguration("belt_speed"),
                "auto_conveyor": LaunchConfiguration("auto_conveyor"),
                "pick_station_bridge": LaunchConfiguration("pick_station_bridge"),
                "wait_for_arm": LaunchConfiguration("vacuum_pick"),
            }.items(),
        ),
        Node(
            package="robot_state_publisher", executable="robot_state_publisher", name="sorting_robot_state_publisher",
            parameters=[{"robot_description": description, "use_sim_time": True}],
            remappings=[("/robot_description", description_topic), *tf_remaps],
        ),
        Node(
            package="ros_gz_sim", executable="create", output="screen",
            arguments=["-world", LaunchConfiguration("world_name"), "-name", "ur", "-string", description_xml,
                       "-x", "0", "-y", "0", "-z", "0"],
        ),
        Node(
            package="controller_manager", executable="spawner", output="screen",
            arguments=["joint_state_broadcaster", "joint_trajectory_controller",
                       "--controller-manager-timeout", "60"],
        ),
        Node(
            package="moveit_ros_move_group", executable="move_group", output="screen",
            parameters=[moveit, {"use_sim_time": True}],
            # This RGB-only cell supplies collision objects through Planning Scene.
            # Jazzy starts the OctoMap monitor even without an input sensor.
            arguments=[
                "--ros-args", "--log-level",
                "move_group.moveit.moveit.ros.occupancy_map_monitor:=fatal",
            ],
            # Load the OMPL 1.7 compatibility guard only in the sorting planner.
            additional_env={"LD_PRELOAD": move_group_preload},
            remappings=[("/robot_description", description_topic), *tf_remaps],
        ),
        Node(
            package="rviz2", executable="rviz2", output="screen",
            condition=IfCondition(LaunchConfiguration("rviz")),
            arguments=["-d", str(share / "config/sorting_bench.rviz")],
            # Pass the same custom URDF and SRDF without relying on topic timing.
            parameters=[moveit, {"use_sim_time": True}],
            remappings=tf_remaps,
            additional_env={"QT_QPA_PLATFORM": "xcb", "LIBGL_ALWAYS_SOFTWARE": "1"},
        ),
        Node(
            package="sorting_vision", executable="bench_markers.py", output="screen",
            condition=IfCondition(rviz),
            parameters=[{"world_file": LaunchConfiguration("world_file")}],
        ),
        Node(
            package="ros_gz_bridge", executable="parameter_bridge",
            condition=IfCondition(LaunchConfiguration("wrist_camera")),
            arguments=[
                "/wrist_cam/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
                "/wrist_cam/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
            ],
        ),
        Node(
            package="ros_gz_bridge", executable="parameter_bridge",
            condition=IfCondition(AndSubstitution(OrSubstitution(rviz, vacuum_pick),
                                                 NotSubstitution(LaunchConfiguration("factory_mode")))),
            arguments=[
                "/sorting_bench/carton_scene@ros_gz_interfaces/msg/LogicalCameraImage[gz.msgs.LogicalCameraImage",
            ],
        ),
        Node(
            package="ros_gz_bridge", executable="parameter_bridge",
            condition=IfCondition(LaunchConfiguration("vacuum_pick")),
            arguments=[
                f"/sorting_vacuum/{color}/{command}@std_msgs/msg/Empty]gz.msgs.Empty"
                for color in vacuum_slots
                for command in ("attach", "detach")
            ] + [
                f"/sorting_vacuum/{color}/state@std_msgs/msg/String[gz.msgs.StringMsg"
                for color in vacuum_slots
            ],
        ),
        Node(
            package="sorting_vision", executable=LaunchConfiguration("pick_executable"), output="screen",
            condition=IfCondition(LaunchConfiguration("vacuum_pick")),
            remappings=tf_remaps,
            parameters=[{"use_sim_time": True, "arm_speed": LaunchConfiguration("arm_speed"),
                         "suction_pressure_kpa": ParameterValue(
                             LaunchConfiguration("suction_pressure_kpa"), value_type=float),
                         "suction_effective_area_cm2": ParameterValue(
                             LaunchConfiguration("suction_effective_area_cm2"), value_type=float),
                         "stopped_pick_speedup": ParameterValue(
                             LaunchConfiguration("stopped_pick_speedup"), value_type=float),
                         "suction_capacity_n": ParameterValue(
                             LaunchConfiguration("suction_capacity_n"), value_type=float),
                         "suction_safety_factor": ParameterValue(
                             LaunchConfiguration("suction_safety_factor"), value_type=float),
                         "fixed_transfer_dir": ParameterValue(
                             LaunchConfiguration("fixed_transfer_dir"), value_type=str),
                         "factory_mode": LaunchConfiguration("factory_mode"),
                         "trial_mode": LaunchConfiguration("trial_mode"),
                         "trial_count": LaunchConfiguration("trial_count"),
                         "trial_color": LaunchConfiguration("trial_color"),
                         "report": LaunchConfiguration("trial_report")}],
        ),
        Node(
            package="sorting_vision", executable="reach_check.py", output="screen",
            parameters=[{"use_sim_time": True}],
        ),
    ])
