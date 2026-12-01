from setuptools import setup

package_name = 'factory_gui_common'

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
    description='관제 GUI·업무 화면이 함께 쓰는 ROS ↔ Qt 연결 모듈',
    license='MIT',
)
