from setuptools import setup

package_name = 'control_gui'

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
    description='전체 관제 GUI',
    license='MIT',
    entry_points={
        'console_scripts': [
            'control_gui = control_gui.main:main',
        ],
    },
)
