from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'car1_national_perception'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob(os.path.join('launch', '*launch.py'))),
        ('share/' + package_name + '/config', glob(os.path.join('config', '*.yaml'))),
        ('share/' + package_name + '/models', glob(os.path.join('models', '*.*'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='developer',
    maintainer_email='dev@example.com',
    description='国赛视觉感知：YOLO 物品检测(cube_detector) + 深度定位器(DepthLocator)',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'cube_detector = car1_national_perception.cube_detector_node:main',
        ],
    },
)