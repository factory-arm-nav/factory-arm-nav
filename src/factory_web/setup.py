from glob import glob

from setuptools import setup

package_name = 'factory_web'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/web', glob('web/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='factory-arm-nav',
    maintainer_email='factory-arm-nav@users.noreply.github.com',
    description='웹 관제 화면',
    license='MIT',
    entry_points={
        'console_scripts': [
            'factory_web = factory_web.server:main',
        ],
    },
)
