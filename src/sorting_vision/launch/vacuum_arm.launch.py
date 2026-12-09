from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    description = PathJoinSubstitution([
        FindPackageShare("sorting_vision"), "urdf", "ur10e_vacuum.urdf.xacro",
    ])
    ur_launch = PathJoinSubstitution([
        FindPackageShare("ur_simulation_gz"), "launch", "ur_sim_control.launch.py",
    ])
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(ur_launch),
            launch_arguments={
                "ur_type": "ur10e",
                "description_file": description,
                "launch_rviz": "false",
                "gazebo_gui": "true",
            }.items(),
        ),
    ])
