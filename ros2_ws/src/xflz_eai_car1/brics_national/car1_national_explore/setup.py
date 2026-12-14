from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'car1_national_explore'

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
    description='国赛 M3 物品探索搜索：沿矩形四边闭环走 + 边走边实时YOLO，检出即暂停续搜',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'explore_node = car1_national_explore.explore_node:main',
        ],
    },
)