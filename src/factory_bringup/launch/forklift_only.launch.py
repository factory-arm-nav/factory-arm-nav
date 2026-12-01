"""지게차 담당 개발용: 공장 world + 지게차 + Nav2 + 팔레트 스포너 (+ 관제 GUI). 분류 셀 노드는 띄우지 않음.

  ros2 launch factory_bringup forklift_only.launch.py gui:=false
  (forklift_navigation sim_nav.launch.py와 같은 결과. 여기는 다른 실행 파일과 인자를 맞춘 것)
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
    person, headless, gui = (LaunchConfiguration(n) for n in ('with_person', 'headless', 'gui'))
    return LaunchDescription([
        DeclareLaunchArgument('with_person', default_value='false', description='걷는 사람 3명 포함'),
        DeclareLaunchArgument('headless', default_value='True', description='True면 Gazebo 창 없이'),
        DeclareLaunchArgument('gui', default_value='true', description='관제 GUI 띄우기'),
        parts.world(person, headless),
        parts.forklift(person, headless),
        GroupAction(condition=IfCondition(gui), actions=[parts.control_gui()]),
    ])
