from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'car1_yolo_perception'
static_root = os.path.join('car1_yolo_perception', 'static')

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob(os.path.join('launch', '*launch.[pxy][yma]*'))),
        ('share/' + package_name + '/config', glob(os.path.join('config', '*.yaml'))),
        ('share/' + package_name + '/models', glob(os.path.join('models', '*.rknn'))),
        ('share/' + package_name + '/test_images', glob(os.path.join('test_images', '*'))),
    ] + [('share/' + package_name + '/static/' + os.path.relpath(d, static_root),
          [os.path.join(d, f) for f in files])
        for d, _, files in os.walk(static_root)],

    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='developer',
    maintainer_email='dev@example.com',
    description='YOLOv8 / YOLOv8-OBB RKNN 检测节点',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'cube_detector = car1_yolo_perception.cube_detector_node:main',
            'item_obb = car1_yolo_perception.item_obb_node:main',
            'live_view = car1_yolo_perception.live_view_node:main',
            'web_detect = car1_yolo_perception.web_detect_node:main',
        ],
    },
)
