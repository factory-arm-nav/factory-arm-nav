from setuptools import setup

package_name = 'forklift_mission'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='factory-arm-nav',
    maintainer_email='factory-arm-nav@users.noreply.github.com',
    description='지게차 반출 미션: 팔레트 스포너, (2주차) FetchZone 액션 서버',
    license='MIT',
    entry_points={
        'console_scripts': [
            'pallet_spawner = forklift_mission.pallet_spawner:main',
            'scan_self_filter = forklift_mission.scan_self_filter:main',
            'fetch_zone_server = forklift_mission.fetch_zone_server:main',
            'interlock = forklift_mission.interlock_node:main',
            'vlm_camera = forklift_mission.vlm_camera_node:main',
            'event_recorder = forklift_mission.event_recorder:main',
            'forklift_agent = forklift_mission.forklift_agent:main',
        ],
    },
)
