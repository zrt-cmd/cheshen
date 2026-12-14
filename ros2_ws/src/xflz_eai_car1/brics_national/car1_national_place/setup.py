from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'car1_national_place'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob(os.path.join('launch', '*launch.py'))),
        ('share/' + package_name + '/config', glob(os.path.join('config', '*.yaml'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='developer',
    maintainer_email='dev@example.com',
    description='国赛投放：TTS 播报 + 进仓前 OCR 识别 + waypoint 导航 A/B/C',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'place_node = car1_national_place.place_node:main',
        ],
    },
)