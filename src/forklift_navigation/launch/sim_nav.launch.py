"""공장 world + 지게차(또는 TurtleBot3) + Nav2 를 한 번에 띄운다.

robot:=forklift (기본) : 우리 지게차 모델(forklift_description). world·스폰·브리지·robot_state_publisher·Nav2를 직접 조립
robot:=turtlebot        : nav2_bringup 의 tb3_simulation_launch.py 를 그대로 사용 (지도 만들 때)
토픽·프레임 이름은 두 로봇이 같아서 Nav2 설정·지도·관제 GUI를 그대로 쓴다.

시작 위치(대기점)는 factory_gazebo/config/zone_poses.yaml 의 standby 하나만 고치면 된다.
→ 로봇 스폰 위치와 AMCL 초기 위치에 같이 들어간다.

사용 예
  # 1) 지도 만들기: 사람 없이, 작은 TurtleBot3로
  ros2 launch forklift_navigation sim_nav.launch.py slam:=True robot:=turtlebot robot_size:=turtlebot
  # 2) 만든 지도로 주행 (지게차 크기 외곽)
  ros2 launch forklift_navigation sim_nav.launch.py
  # 3) 사람 3명까지 넣고 안전 시험
  ros2 launch forklift_navigation sim_nav.launch.py with_person:=true
  # 이미 떠 있는 world에 지게차만 (factory_bringup 전체 실행이 이렇게 부름)
  ros2 launch forklift_navigation sim_nav.launch.py start_world:=false
  # Gazebo 창·RViz 보기 (CPU 렌더링이라 느림)
  ros2 launch forklift_navigation sim_nav.launch.py headless:=False use_rviz:=True
"""
import os
import subprocess
import tempfile
import xml.etree.ElementTree as ET

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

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


def make_bridge_config(base_file, robot_description):
    """기본 브리지 설정 + URDF의 팔레트 붙이기 플러그인 토픽을 합친 임시 설정 파일을 만든다.

    URDF에서 읽으므로 플러그인을 늘리거나 이름을 바꿔도 브리지가 자동으로 따라간다.
    attach·detach: ROS → Gazebo (std_msgs/Empty), state: Gazebo → ROS (std_msgs/String)
    """
    with open(base_file) as f:
        entries = yaml.safe_load(f)
    for plugin in ET.fromstring(robot_description).iter('plugin'):
        if plugin.get('name') != 'gz::sim::systems::DetachableJoint':
            continue
        for tag, ros_type, gz_type, direction in (
                ('attach_topic', 'std_msgs/msg/Empty', 'gz.msgs.Empty', 'ROS_TO_GZ'),
                ('detach_topic', 'std_msgs/msg/Empty', 'gz.msgs.Empty', 'ROS_TO_GZ'),
                ('output_topic', 'std_msgs/msg/String', 'gz.msgs.StringMsg', 'GZ_TO_ROS')):
            topic = plugin.findtext(tag)
            entries.append({'ros_topic_name': topic, 'gz_topic_name': topic,
                            'ros_type_name': ros_type, 'gz_type_name': gz_type, 'direction': direction})
    tmp = tempfile.NamedTemporaryFile('w', prefix='forklift_bridge_', suffix='.yaml', delete=False)
    yaml.safe_dump(entries, tmp, sort_keys=False, allow_unicode=True)
    tmp.close()
    return tmp.name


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

    # 지게차: collision_monitor는 자기 외곽(포크·실은 팔레트) 점을 지운 라이다를 씀 (scan_self_filter)
    # 실은 팔레트가 '외곽 안 장애물'로 보여 멈추는 문제. 코스트맵·AMCL은 원래 /scan 그대로
    if LaunchConfiguration('robot').perform(context) == 'forklift':
        cm = params['collision_monitor']['ros__parameters']
        for src in cm.get('observation_sources', []):
            if cm.get(src, {}).get('type', 'scan') == 'scan':
                cm[src]['topic'] = 'scan_filtered'

    tmp = tempfile.NamedTemporaryFile('w', prefix=f'nav2_{size}_', suffix='.yaml', delete=False)
    yaml.safe_dump(params, tmp, sort_keys=False)
    tmp.close()

    nav2_dir = get_package_share_directory('nav2_bringup')
    gazebo_dir = get_package_share_directory('factory_gazebo')
    if LaunchConfiguration('robot').perform(context) == 'forklift':
        return forklift_actions(context, tmp.name, standby)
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


def forklift_actions(context, params_file, standby):
    """지게차 모델로 시뮬레이션 + Nav2 조립 (tb3_simulation_launch.py와 같은 순서)."""
    lc = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    gazebo_dir = get_package_share_directory('factory_gazebo')
    desc_dir = get_package_share_directory('forklift_description')
    nav2_dir = get_package_share_directory('nav2_bringup')

    # 지게차 모델 (URDF): robot_state_publisher와 Gazebo 스폰에 같이 씀
    robot_description = subprocess.run(
        ['xacro', os.path.join(desc_dir, 'urdf', 'forklift.urdf.xacro')],
        capture_output=True, text=True, check=True).stdout

    actions = []
    # world (+ /clock·모델 생성 브리지)는 factory_gazebo/world.launch.py 한 곳에서. 전체 실행(factory_bringup)은
    # world를 먼저 띄우고 start_world:=false로 이 파일을 불러 지게차만 올린다
    if lc('start_world').lower() == 'true':
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(gazebo_dir, 'launch', 'world.launch.py')),
            launch_arguments={'with_person': lc('with_person'), 'headless': lc('headless')}.items()))
    actions += [
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[{'use_sim_time': True, 'robot_description': robot_description}]),
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             parameters=[{'config_file': make_bridge_config(os.path.join(desc_dir, 'config', 'bridge.yaml'),
                                                            robot_description),
                          'use_sim_time': True}]),
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-name', 'forklift', '-string', robot_description,
                        '-x', str(standby['x']), '-y', str(standby['y']), '-z', '0.01', '-Y', str(standby['yaw'])]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav2_dir, 'launch', 'bringup_launch.py')),
            launch_arguments={'slam': lc('slam'), 'map': lc('map'), 'use_sim_time': 'True',
                              'params_file': params_file, 'autostart': 'True',
                              'use_composition': 'True', 'use_respawn': 'False'}.items()),
        # 팔레트 스포너: 시작하면 지게차에 자동으로 붙은 세대 0 팔레트를 모두 떼고(D-107 규칙 2),
        # /forklift/spawn_pallet 서비스로 빈 팔레트를 만든다. 지게차 모델에 붙이기 플러그인이 있어 항상 필요
        # use_sim_time은 켜지 않음: /clock(1000 Hz)마다 Python 실행기가 깨어나 CPU 1코어를 씀 (2026-12-02 측정)
        Node(package='forklift_mission', executable='pallet_spawner', output='screen'),
        # 라이다 자기 제거: 외곽 안 점을 지운 /scan_filtered → collision_monitor (sim time 안 씀)
        Node(package='forklift_mission', executable='scan_self_filter', output='screen'),
        # 반출 미션 서버 /forklift/fetch_zone (sim time 안 씀, Gazebo 위치는 gz.transport로)
        Node(package='forklift_mission', executable='fetch_zone_server', output='screen'),
    ]
    if lc('use_rviz').lower() == 'true':
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav2_dir, 'launch', 'rviz_launch.py')),
            launch_arguments={'use_sim_time': 'True'}.items()))
    return actions


def generate_launch_description():
    nav_dir = get_package_share_directory('forklift_navigation')
    args = [
        DeclareLaunchArgument('slam', default_value='False',
                              description='True면 slam_toolbox로 지도를 만들고, False면 저장된 지도로 AMCL 위치 추정'),
        DeclareLaunchArgument('robot', default_value='forklift',
                              description='시뮬레이션 로봇: forklift(지게차 모델) / turtlebot(TurtleBot3, 지도 만들 때)'),
        DeclareLaunchArgument('robot_size', default_value='forklift',
                              description='코스트맵 로봇 크기: forklift(주행 시험) / turtlebot(지도 만들기)'),
        DeclareLaunchArgument('map', default_value=os.path.join(nav_dir, 'maps', 'warehouse.yaml'),
                              description='주행에 쓸 지도 (slam:=False일 때)'),
        DeclareLaunchArgument('with_person', default_value='false',
                              description='걷는 사람 3명(actor) 포함 여부. 지도 만들 때는 false'),
        DeclareLaunchArgument('start_world', default_value='true',
                              description='false면 world를 띄우지 않고 이미 떠 있는 world에 지게차만 올림 (factory_bringup 전체 실행용)'),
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
