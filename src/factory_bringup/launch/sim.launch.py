"""전체 실행 (공동): 공장 world + 분류 셀(성민) + 지게차(지게차 담당) + GUI.

  ros2 launch factory_bringup sim.launch.py                       # 전체 + 관제 GUI·업무 화면
  ros2 launch factory_bringup sim.launch.py gui:=false            # GUI 없이 (측정·녹화용)
  ros2 launch factory_bringup sim.launch.py with_person:=true     # 사람 3명 포함

분류 쪽 패키지는 설치돼 있는 것만 포함된다 (규칙: launch/parts.py 맨 위)
GUI는 가상환경(.venv, PySide6)을 켠 셸에서 실행할 것.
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
        DeclareLaunchArgument('gui', default_value='true', description='관제 GUI·업무 화면 띄우기'),
        parts.world(person, headless),
        *parts.sorting_parts(),
        parts.forklift(person, headless),
        GroupAction(condition=IfCondition(gui),
                    actions=[parts.control_gui(), *parts.optional_part(*parts.WORKER_UI)]),
    ])
