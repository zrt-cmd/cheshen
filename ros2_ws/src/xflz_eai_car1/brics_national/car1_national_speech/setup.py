from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'car1_national_speech'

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
    description='国赛 M1 唤醒触发：三唤醒词任一触发，删 ASR/LLM',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'wake_trigger = car1_national_speech.wake_trigger_node:main',
        ],
    },
)
