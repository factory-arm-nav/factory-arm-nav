"""factory_bringup 실행 파일들이 같이 쓰는 조각.

분류 쪽 규칙 (성민): 각 패키지에 launch/<패키지 이름>.launch.py 를 만들면 전체·분류 실행에 자동으로 포함된다.
  - world는 띄우지 말 것 (factory_gazebo/world.launch.py가 이미 띄움). /clock·/world/factory/create 브리지도 이미 있음
  - 받는 인자: use_sim_time (항상 'true'로 넘어감). 필요하면 더 추가해도 됨 (넘기지 않으면 기본값)
  - 아직 없는 패키지는 "건너뜀"으로 표시만 하고 나머지는 그대로 실행
"""
import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch.actions import IncludeLaunchDescription, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

# (패키지, 설명) — 순서대로 실행
SORTING_PARTS = [
    ('sorting_arm', '로봇팔 UR10e + 그리퍼 + MoveIt'),
    ('sorting_vision', '비전 (색·위치·회전 인식, 추적)'),
    ('sort_manager', '분류 관리자 (수량 시퀀스·재고)'),
]
WORKER_UI = ('worker_ui', '업무 화면 + 에이전트')


def world(with_person, headless):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('factory_gazebo'), 'launch', 'world.launch.py')),
        launch_arguments={'with_person': with_person, 'headless': headless}.items())


def forklift(with_person, headless):
    """이미 떠 있는 world에 지게차 + Nav2 + 팔레트 스포너."""
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('forklift_navigation'), 'launch', 'sim_nav.launch.py')),
        launch_arguments={'start_world': 'false', 'with_person': with_person, 'headless': headless}.items())


def optional_part(package, what):
    """패키지에 launch/<패키지>.launch.py가 있으면 포함, 없으면 건너뜀을 알림."""
    try:
        path = os.path.join(get_package_share_directory(package), 'launch', f'{package}.launch.py')
    except PackageNotFoundError:
        return [LogInfo(msg=f'[factory_bringup] {package} ({what}): 아직 없음 → 건너뜀')]
    if not os.path.exists(path):
        return [LogInfo(msg=f'[factory_bringup] {package} ({what}): {path} 없음 → 건너뜀')]
    return [LogInfo(msg=f'[factory_bringup] {package} ({what}) 실행'),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(path),
                                     launch_arguments={'use_sim_time': 'true'}.items())]


def sorting_parts():
    out = []
    for package, what in SORTING_PARTS:
        out += optional_part(package, what)
    return out


def control_gui():
    """관제 GUI. PySide6가 가상환경(.venv)에 있으므로 가상환경을 켠 셸에서 실행해야 함 (prefix python3 = 그 셸의 python3)."""
    return Node(package='control_gui', executable='control_gui', prefix='python3', output='screen')
