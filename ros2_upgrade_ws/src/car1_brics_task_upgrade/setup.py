from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'car1_brics_task_upgrade'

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
    description='BRICS-FS-57 任务编排：状态机调度导航/感知/机械臂/语音',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'mission_orchestrator = car1_brics_task_upgrade.mission_orchestrator:main',
            'pickup = car1_brics_task_upgrade.mission_orchestrator:main',
            'record_waypoint = car1_brics_task_upgrade.record_waypoint:main',
            'update_waypoints = car1_brics_task_upgrade.update_waypoints:main',
        ],
    },
)
