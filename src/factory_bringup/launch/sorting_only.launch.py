"""성민 개발용: 공장 world + 분류 셀 노드(로봇팔·비전·분류 관리자) (+ 업무 화면). 지게차·Nav2는 띄우지 않음.

  ros2 launch factory_bringup sorting_only.launch.py gui:=false
분류 쪽 패키지는 launch/<패키지>.launch.py가 있으면 자동 포함 (규칙: launch/parts.py 맨 위)
"""
import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import parts  # noqa: E402


def generate_launch_description():
    headless, gui = LaunchConfiguration('headless'), LaunchConfiguration('gui')
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='True', description='True면 Gazebo 창 없이'),
        DeclareLaunchArgument('gui', default_value='true', description='업무 화면 띄우기'),
        parts.world('false', headless),
        *parts.sorting_parts(),
        GroupAction(condition=IfCondition(gui), actions=parts.optional_part(*parts.WORKER_UI)),
    ])
