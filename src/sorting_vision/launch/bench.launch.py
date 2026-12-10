from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, OrSubstitution, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    world = PathJoinSubstitution([
        FindPackageShare("sorting_vision"), "worlds", "sorting_bench.sdf",
    ])
    gui = LaunchConfiguration("gui")
    auto = LaunchConfiguration("auto_conveyor")
    return LaunchDescription([
        DeclareLaunchArgument("world_file", default_value=world),
        DeclareLaunchArgument("belt_only", default_value="true"),
        DeclareLaunchArgument("timing_diagnostics", default_value="false"),
        DeclareLaunchArgument("belt_speed", default_value="0.22"),
        DeclareLaunchArgument("wait_for_arm", default_value="false"),
        DeclareLaunchArgument("auto_conveyor", default_value="false"),
        DeclareLaunchArgument("pick_station_bridge", default_value="false"),
        DeclareLaunchArgument("gui", default_value="false", description="Open the Gazebo 3D window"),
        ExecuteProcess(
            cmd=["gz", "sim", "-r", LaunchConfiguration("world_file")],
            condition=IfCondition(gui),
            additional_env={"QT_QPA_PLATFORM": "xcb", "LIBGL_ALWAYS_SOFTWARE": "1"},
            output="screen",
        ),
        DeclareLaunchArgument("render_flag", default_value="--headless-rendering"),
        ExecuteProcess(
            cmd=["gz", "sim", "-s", "-r", LaunchConfiguration("render_flag"), LaunchConfiguration("world_file")],
            condition=UnlessCondition(gui),
            output="screen",
        ),
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            arguments=[
                "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
                "/conveyor_cam/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
                "/conveyor_cam/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
                "/model/conveyor/link/belt/track_cmd_vel@std_msgs/msg/Float64]gz.msgs.Double",
            ],
            remappings=[
                ("/model/conveyor/link/belt/track_cmd_vel", "/conveyor/cmd_vel"),
            ],
        ),
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            condition=IfCondition(OrSubstitution(auto, LaunchConfiguration("pick_station_bridge"))),
            arguments=["/sorting_bench/pick_presence@ros_gz_interfaces/msg/LogicalCameraImage[gz.msgs.LogicalCameraImage"],
        ),
        Node(
            package="sorting_vision",
            executable="conveyor_auto.py",
            condition=IfCondition(auto),
            parameters=[{"wait_for_arm": LaunchConfiguration("wait_for_arm"),
                         "belt_speed": LaunchConfiguration("belt_speed")}],
            output="screen",
        ),
        Node(
            package="sorting_vision",
            executable="hsv_overhead_node.py",
            parameters=[{"use_sim_time": True, "belt_only": LaunchConfiguration("belt_only"),
                         "timing_diagnostics": LaunchConfiguration("timing_diagnostics")}],
            output="screen",
        ),
    ])
