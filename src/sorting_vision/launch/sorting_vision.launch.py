"""Add the sorting cell to factory_bringup's existing Gazebo world."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    launch_dir = Path(get_package_share_directory("sorting_vision")) / "launch"
    loader = Node(package="sorting_vision", executable="spawn_factory_cell.py",
                  arguments=["clear", "--reject-bin", LaunchConfiguration("quality_gate")], output="screen")
    equipment = Node(package="sorting_vision", executable="spawn_factory_cell.py",
                     arguments=["equipment", "--reject-bin", LaunchConfiguration("quality_gate")], output="screen")

    def start_sorting(event, context):
        if event.returncode != 0:
            return [EmitEvent(event=Shutdown(reason="Factory sorting equipment failed to load"))]
        moving = context.perform_substitution(LaunchConfiguration("moving_mode")) == "moving"
        arguments = {"factory_mode": "true", "world_name": "factory",
                     "wrist_camera": LaunchConfiguration("wrist_camera"),
                     "suction_pressure_kpa": LaunchConfiguration("suction_pressure_kpa"),
                     "suction_effective_area_cm2": LaunchConfiguration("suction_effective_area_cm2"),
                     "fixed_transfer_dir": LaunchConfiguration("fixed_transfer_dir"),
                     "stopped_pick_speedup": LaunchConfiguration("stopped_pick_speedup"),
                     "suction_capacity_n": LaunchConfiguration("suction_capacity_n"),
                     "suction_safety_factor": LaunchConfiguration("suction_safety_factor")}
        if moving:
            arguments.update(pick_executable="verify_moving_pick.py", trial_mode="factory_moving_continuous",
                             trial_report=LaunchConfiguration("moving_report"))
        return [TimerAction(period=1.0, actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(launch_dir / "sorting_arm_bench.launch.py")),
                launch_arguments=arguments.items(),
            ),
            equipment,
        ])]

    def start_conveyor(event, context):
        if event.returncode != 0:
            return [EmitEvent(event=Shutdown(reason="Factory sorting equipment failed to load"))]
        mode = context.perform_substitution(LaunchConfiguration("moving_mode"))
        quality = LaunchConfiguration("quality_gate").perform(context) == "true"
        return [
            Node(package="ros_gz_bridge", executable="parameter_bridge", arguments=[
                "/conveyor_cam/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
                "/conveyor_cam/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
                "/model/conveyor/link/belt/track_cmd_vel@std_msgs/msg/Float64]gz.msgs.Double",
            ], remappings=[("/model/conveyor/link/belt/track_cmd_vel", "/conveyor/cmd_vel")]),
            Node(package="sorting_vision", executable="hsv_overhead_node.py",
                 parameters=[{"use_sim_time": True, "station_stop_recovery": quality and mode == "off",
                              "publish_inspection_image": quality}]),
            Node(package="sorting_vision", executable="conveyor_auto.py",
                 parameters=[{"wait_for_arm": True, "wait_for_manager": True,
                              "managed_moving": mode == "moving",
                              "quality_bypass": ParameterValue(LaunchConfiguration("quality_gate"), value_type=bool),
                              "belt_speed": 0.10 if mode == "moving" or quality else 0.22}]),
            Node(package="sorting_vision", executable="factory_sort_manager.py",
                 parameters=[{"use_sim_time": True, "moving_mode": mode,
                              "quality_gate": ParameterValue(LaunchConfiguration("quality_gate"), value_type=bool),
                              "first_layer_dispatch": ParameterValue(
                                  LaunchConfiguration("first_layer_dispatch"), value_type=bool),
                              "carton_mass_sequence": ParameterValue(
                                  LaunchConfiguration("carton_mass_sequence"), value_type=str)}], output="screen"),
        ]

    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("moving_mode", default_value="off", choices=["off", "shadow", "moving"]),
        DeclareLaunchArgument("quality_gate", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("wrist_camera", default_value=LaunchConfiguration("quality_gate"),
                              choices=["true", "false"]),
        DeclareLaunchArgument("moving_report", default_value="/tmp/factory_moving_pick.jsonl"),
        DeclareLaunchArgument("first_layer_dispatch", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("carton_mass_sequence", default_value="1"),
        DeclareLaunchArgument("fixed_transfer_dir", default_value=""),
        DeclareLaunchArgument("stopped_pick_speedup", default_value="2.0"),
        DeclareLaunchArgument("suction_capacity_n", default_value="0.0"),
        DeclareLaunchArgument("suction_pressure_kpa", default_value="0.0"),
        DeclareLaunchArgument("suction_effective_area_cm2", default_value="0.0"),
        DeclareLaunchArgument("suction_safety_factor", default_value="2.0"),
        RegisterEventHandler(OnProcessExit(target_action=loader, on_exit=start_sorting)),
        RegisterEventHandler(OnProcessExit(target_action=equipment, on_exit=start_conveyor)),
        loader,
    ])
