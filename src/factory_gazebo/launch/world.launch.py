"""공장 world만 띄운다 (공동): Gazebo 서버 + 모두가 같이 쓰는 브리지(/clock, 모델 생성 서비스).

로봇(지게차·로봇팔)은 각자 실행 파일에서 이 world 위에 스폰한다. world를 두 번 띄우거나 /clock을
두 번 연결하지 않도록, world와 공용 브리지는 여기 한 곳에서만 띄운다.

사용
  ros2 launch factory_gazebo world.launch.py                      # 창 없이
  ros2 launch factory_gazebo world.launch.py with_person:=true headless:=False
"""
import os
import subprocess
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# 공용 브리지: 시뮬레이션 시계와 실행 중 모델 생성 (지게차의 팔레트 스포너, 분류 셀의 상자 스포너가 같이 씀)
COMMON_BRIDGE = [
    {'ros_topic_name': 'clock', 'gz_topic_name': '/clock', 'ros_type_name': 'rosgraph_msgs/msg/Clock',
     'gz_type_name': 'gz.msgs.Clock', 'direction': 'GZ_TO_ROS'},
    {'service_name': '/world/factory/create', 'ros_type_name': 'ros_gz_interfaces/srv/SpawnEntity',
     'gz_req_type_name': 'gz.msgs.EntityFactory', 'gz_rep_type_name': 'gz.msgs.Boolean'},
    # 분류 셀·공장 전체 천장 카메라 → 웹 관제
    {'ros_topic_name': '/cell_cam/image_raw', 'gz_topic_name': '/cell_cam/image_raw',
     'ros_type_name': 'sensor_msgs/msg/Image', 'gz_type_name': 'gz.msgs.Image', 'direction': 'GZ_TO_ROS'},
    {'ros_topic_name': '/factory_cam/image_raw', 'gz_topic_name': '/factory_cam/image_raw',
     'ros_type_name': 'sensor_msgs/msg/Image', 'gz_type_name': 'gz.msgs.Image', 'direction': 'GZ_TO_ROS'},
]


def world_actions(context):
    lc = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    gazebo_dir = get_package_share_directory('factory_gazebo')
    wsl_gpu = os.path.exists('/dev/dxg') and bool(os.environ.get('DISPLAY'))
    # world xacro → 임시 SDF (사람 포함 여부는 xacro가 환경변수로 읽음)
    env = dict(os.environ, FACTORY_WITH_PERSON=lc('with_person'),
               FACTORY_CELL_CAM_HZ='60' if wsl_gpu else '2',
               FACTORY_OVERVIEW_CAM_HZ='30' if wsl_gpu else '1')
    world_sdf = tempfile.NamedTemporaryFile('w', prefix='factory_world_', suffix='.sdf', delete=False).name
    subprocess.run(['xacro', '-o', world_sdf, os.path.join(gazebo_dir, 'worlds', 'factory.sdf.xacro')],
                   env=env, check=True)

    import yaml
    bridge = tempfile.NamedTemporaryFile('w', prefix='factory_common_bridge_', suffix='.yaml', delete=False)
    yaml.safe_dump(COMMON_BRIDGE, bridge, sort_keys=False)
    bridge.close()

    gz_env = {}
    if wsl_gpu:
        ld = os.environ.get('LD_LIBRARY_PATH', '')
        gz_env = {
            'GALLIUM_DRIVER': 'd3d12',
            'MESA_D3D12_DEFAULT_ADAPTER_NAME': 'NVIDIA',
            'LD_LIBRARY_PATH': f'/usr/lib/wsl/lib:{ld}' if ld else '/usr/lib/wsl/lib',
        }

    actions = [
        ExecuteProcess(cmd=['gz', 'sim', '-r', '-s', world_sdf], additional_env=gz_env, output='screen'),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='factory_common_bridge',
             output='screen', parameters=[{'config_file': bridge.name, 'use_sim_time': True}]),
    ]
    if lc('headless').lower() == 'false':      # Gazebo 3D 창 (CPU 렌더링이라 느림)
        actions.append(ExecuteProcess(cmd=['gz', 'sim', '-g'], output='screen'))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('with_person', default_value='false', description='걷는 사람 3명(actor) 포함'),
        DeclareLaunchArgument('headless', default_value='True', description='True면 Gazebo 창 없이'),
        OpaqueFunction(function=world_actions),
    ])
