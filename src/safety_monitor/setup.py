from glob import glob

from setuptools import setup

package_name = 'safety_monitor'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='factory-arm-nav',
    maintainer_email='factory-arm-nav@users.noreply.github.com',
    description='지게차 안전: 자세추정 + 라이다로 사람 감속·정지, 속도 명령 마지막 관문',
    license='MIT',
    entry_points={
        'console_scripts': [
            'safety_monitor = safety_monitor.safety_monitor_node:main',
            'cmd_vel_gate = safety_monitor.cmd_vel_gate:main',
        ],
    },
)
