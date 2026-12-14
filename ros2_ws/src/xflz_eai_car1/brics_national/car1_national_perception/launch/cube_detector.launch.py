"""国赛 cube_detector 一键启动（YOLO 检测节点，提供 /cube_detector/detect）。

用法：
  ros2 launch car1_national_perception cube_detector.launch.py
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch_ros.actions import Node

_VENV_SP = '/home/iflytek/ros2_venv/lib/python3.10/site-packages'


def generate_launch_description():
    pkg_share = get_package_share_directory('car1_national_perception')
    config_file = os.path.join(pkg_share, 'config', 'cube_detector.yaml')
    model_path = os.path.join(pkg_share, 'models', 'item_detect.rknn')

    py_path = os.environ.get('PYTHONPATH', '')
    new_py_path = _VENV_SP + (':' + py_path if py_path else '')

    return LaunchDescription([
        DeclareLaunchArgument('window', default_value='false'),
        SetEnvironmentVariable('PYTHONPATH', new_py_path),
        Node(
            package='car1_national_perception',
            executable='cube_detector',
            name='cube_detector',
            output='screen',
            parameters=[config_file, {'model_path': model_path}],
            emulate_tty=True,
        ),
    ])