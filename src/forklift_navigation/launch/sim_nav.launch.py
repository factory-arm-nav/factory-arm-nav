"""공장 world + TurtleBot3(지게차 대역) + Nav2 를 한 번에 띄운다.

nav2_bringup 의 tb3_simulation_launch.py 를 그대로 쓰고, world·지도·설정·시작 위치만 우리 것으로 바꾼다.
1주차에는 TurtleBot3로 지도와 주행을 확인하고, 2주차에 지게차 모델로 교체한다(robot_sdf 인자).

시작 위치(대기점)는 factory_gazebo/config/zone_poses.yaml 의 standby 하나만 고치면 된다.
→ 로봇 스폰 위치와 AMCL 초기 위치에 같이 들어간다.

사용 예
  # 1) 지도 만들기: 사람 없이, 로봇 크기는 TurtleBot3 실제 크기로
  ros2 launch forklift_navigation sim_nav.launch.py slam:=True robot_size:=turtlebot
  # 2) 만든 지도로 주행 (지게차 크기 외곽)
  ros2 launch forklift_navigation sim_nav.launch.py
  # 3) 사람 3명까지 넣고 안전 시험
  ros2 launch forklift_navigation sim_nav.launch.py with_person:=true
  # Gazebo 창·RViz 보기 (CPU 렌더링이라 느림)
  ros2 launch forklift_navigation sim_nav.launch.py headless:=False use_rviz:=True
"""
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

# 로봇 크기별 코스트맵 설정
#   forklift : 차체 1.0 × 0.6 m + 포크 0.6 m (뒤 0.5, 앞 1.1). 외접 반경 1.15 m → 팽창 반경 1.2 m
#   turtlebot: TurtleBot3 Waffle 실제 크기(반경 0.22 m). 지도 만들 때 좁은 곳에서도 돌 수 있게
ROBOT_SIZES = {
    'forklift': {'footprint': '[[1.1, 0.3], [1.1, -0.3], [-0.5, -0.3], [-0.5, 0.3]]',
                 'inflation_radius': 1.2},
    'turtlebot': {'footprint': None, 'robot_radius': 0.22, 'inflation_radius': 0.7},
}


def load_standby():
    path = os.path.join(get_package_share_directory('factory_gazebo'), 'config', 'zone_poses.yaml')
    with open(path) as f:
        return yaml.safe_load(f)['standby']


def make_params(context, *args, **kwargs):
    """Nav2 설정 파일을 읽어 대기점·로봇 크기를 반영한 임시 파일을 만들고, Nav2 시뮬레이션을 띄운다."""
    size = LaunchConfiguration('robot_size').perform(context)
    if size not in ROBOT_SIZES:
        raise RuntimeError(f"robot_size는 {list(ROBOT_SIZES)} 중 하나여야 합니다: '{size}'")
    standby = load_standby()

    with open(LaunchConfiguration('params_file').perform(context)) as f:
        params = yaml.safe_load(f)

    # AMCL 초기 위치 = 대기점
    params['amcl']['ros__parameters']['initial_pose'] = {
        'x': standby['x'], 'y': standby['y'], 'z': 0.0, 'yaw': standby['yaw']}

    # 지역·전역 코스트맵 외곽과 팽창 반경
    cfg = ROBOT_SIZES[size]
    for cm in ('local_costmap', 'global_costmap'):
        p = params[cm][cm]['ros__parameters']
        if cfg['footprint']:
            p['footprint'] = cfg['footprint']
            p.pop('robot_radius', None)
        else:
            p.pop('footprint', None)
            p['robot_radius'] = cfg['robot_radius']
        p['inflation_layer']['inflation_radius'] = cfg['inflation_radius']

    tmp = tempfile.NamedTemporaryFile('w', prefix=f'nav2_{size}_', suffix='.yaml', delete=False)
    yaml.safe_dump(params, tmp, sort_keys=False)
    tmp.close()

    nav2_dir = get_package_share_directory('nav2_bringup')
    gazebo_dir = get_package_share_directory('factory_gazebo')
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_dir, 'launch', 'tb3_simulation_launch.py')),
        launch_arguments={
            'world': os.path.join(gazebo_dir, 'worlds', 'factory.sdf.xacro'),
            'map': LaunchConfiguration('map'),
            'params_file': tmp.name,
            'slam': LaunchConfiguration('slam'),
            'headless': LaunchConfiguration('headless'),
            'use_rviz': LaunchConfiguration('use_rviz'),
            'x_pose': str(standby['x']),
            'y_pose': str(standby['y']),
            'yaw': str(standby['yaw']),
        }.items(),
    )]


def generate_launch_description():
    nav_dir = get_package_share_directory('forklift_navigation')
    args = [
        DeclareLaunchArgument('slam', default_value='False',
                              description='True면 slam_toolbox로 지도를 만들고, False면 저장된 지도로 AMCL 위치 추정'),
        DeclareLaunchArgument('robot_size', default_value='forklift',
                              description='코스트맵 로봇 크기: forklift(주행 시험) / turtlebot(지도 만들기)'),
        DeclareLaunchArgument('map', default_value=os.path.join(nav_dir, 'maps', 'warehouse.yaml'),
                              description='주행에 쓸 지도 (slam:=False일 때)'),
        DeclareLaunchArgument('with_person', default_value='false',
                              description='걷는 사람 3명(actor) 포함 여부. 지도 만들 때는 false'),
        DeclareLaunchArgument('headless', default_value='True',
                              description='True면 Gazebo 창 없이 실행'),
        DeclareLaunchArgument('use_rviz', default_value='False',
                              description='RViz 띄우기'),
        DeclareLaunchArgument('params_file', default_value=os.path.join(nav_dir, 'params', 'nav2_params.yaml'),
                              description='Nav2 설정 파일 (대기점·로봇 크기는 실행 시 덮어씀)'),
    ]
    # world xacro는 Nav2 실행 파일이 headless 인자만 넘겨주므로, 사람 포함 여부는 환경변수로 전달
    set_person = SetEnvironmentVariable('FACTORY_WITH_PERSON', LaunchConfiguration('with_person'))
    return LaunchDescription(args + [set_person, OpaqueFunction(function=make_params)])
