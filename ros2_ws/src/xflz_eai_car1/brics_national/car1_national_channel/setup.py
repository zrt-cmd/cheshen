from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'car1_national_channel'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob(os.path.join('launch', '*launch.[pxy][yma]*'))),
        ('share/' + package_name + '/config', glob(os.path.join('config', '*.yaml'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='developer',
    maintainer_email='dev@example.com',
    description='国赛 M2 窄道：雷达墙线驱动 7 步 FSM + EKF 转向',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'channel_nav = car1_national_channel.channel_nav_node:main',
            'channel_monitor = car1_national_channel.channel_monitor:main',
            'channel_viz = car1_national_channel.channel_viz:main',
            'wall_brake = car1_national_channel.wall_brake_node:main',
        ],
    },
)
