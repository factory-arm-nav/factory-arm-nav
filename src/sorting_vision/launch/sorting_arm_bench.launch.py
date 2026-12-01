"""Start the UR10e and MoveIt inside the standalone sorting bench."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import OrSubstitution
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    share = Path(get_package_share_directory("sorting_vision"))
    rviz = LaunchConfiguration("rviz")
    vacuum_pick = LaunchConfiguration("vacuum_pick")
    description = ParameterValue(
        Command([
            "xacro ", str(share / "urdf/ur10e_vacuum.urdf.xacro"),
            " ur_type:=ur10e bench_vacuum:=", LaunchConfiguration("vacuum_pick"),
            " simulation_controllers:=",
            str(share / "config/bench_controllers.yaml"),
        ]),
        value_type=str,
    )
    # MoveIt, TF, and the Gazebo spawner all consume the same robot description.
    moveit = (
        MoveItConfigsBuilder("ur", package_name="ur_moveit_config")
        .robot_description_semantic(share / "urdf/ur10e_vacuum.srdf.xacro")
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
        .to_dict()
    )
    moveit["robot_description"] = description
    moveit["ompl"].setdefault("ur_manipulator", {})["longest_valid_segment_fraction"] = 0.002
    controllers = moveit["moveit_simple_controller_manager"]
    controllers["controller_names"] = ["joint_trajectory_controller"]
    controllers["joint_trajectory_controller"]["default"] = True

    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="false", description="Open RViz MotionPlanning"),
        DeclareLaunchArgument("auto_conveyor", default_value="true"),
        DeclareLaunchArgument("vacuum_pick", default_value="true"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / "launch/bench.launch.py")),
            launch_arguments={
                "gui": LaunchConfiguration("gui"),
                "auto_conveyor": LaunchConfiguration("auto_conveyor"),
                "wait_for_arm": LaunchConfiguration("vacuum_pick"),
            }.items(),
        ),
        Node(
            package="robot_state_publisher", executable="robot_state_publisher",
            parameters=[{"robot_description": description, "use_sim_time": True}],
        ),
        Node(
            package="ros_gz_sim", executable="create", output="screen",
            arguments=["-world", "sorting_bench", "-name", "ur", "-topic", "robot_description",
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
        ),
        Node(
            package="rviz2", executable="rviz2", output="screen",
            condition=IfCondition(LaunchConfiguration("rviz")),
            arguments=["-d", str(share / "config/sorting_bench.rviz")],
            # Pass the same custom URDF and SRDF without relying on topic timing.
            parameters=[moveit, {"use_sim_time": True}],
            additional_env={"QT_QPA_PLATFORM": "xcb", "LIBGL_ALWAYS_SOFTWARE": "1"},
        ),
        Node(
            package="sorting_vision", executable="bench_markers.py", output="screen",
            condition=IfCondition(rviz),
            parameters=[{"world_file": str(share / "worlds/sorting_bench.sdf")}],
        ),
        Node(
            package="ros_gz_bridge", executable="parameter_bridge",
            condition=IfCondition(OrSubstitution(rviz, vacuum_pick)),
            arguments=[
                "/sorting_bench/carton_scene@ros_gz_interfaces/msg/LogicalCameraImage[gz.msgs.LogicalCameraImage",
            ],
        ),
        Node(
            package="ros_gz_bridge", executable="parameter_bridge",
            condition=IfCondition(LaunchConfiguration("vacuum_pick")),
            arguments=[
                f"/sorting_vacuum/{color}/{command}@std_msgs/msg/Empty]gz.msgs.Empty"
                for color in ("blue", "red", "green", "yellow")
                for command in ("attach", "detach")
            ] + [
                f"/sorting_vacuum/{color}/state@std_msgs/msg/String[gz.msgs.StringMsg"
                for color in ("blue", "red", "green", "yellow")
            ],
        ),
        Node(
            package="sorting_vision", executable="vacuum_pick.py", output="screen",
            condition=IfCondition(LaunchConfiguration("vacuum_pick")),
            parameters=[{"use_sim_time": True}],
        ),
        Node(
            package="sorting_vision", executable="reach_check.py", output="screen",
            parameters=[{"use_sim_time": True}],
        ),
    ])
