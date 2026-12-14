import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
from launch_ros.actions import Node

_VENV_SP = '/home/iflytek/ros2_venv/lib/python3.10/site-packages'


def generate_launch_description():
    pkg_share = get_package_share_directory('car1_yolo_perception')
    config_file = os.path.join(pkg_share, 'config', 'item_obb.yaml')
    model_path = os.path.join(pkg_share, 'models', 'yolov8n_obb.rknn')

    # rknnlite/shapely 装在 ros2_venv，运行时需把其 site-packages 加入 PYTHONPATH
    py_path = os.environ.get('PYTHONPATH', '')
    new_py_path = _VENV_SP + (':' + py_path if py_path else '')

    return LaunchDescription([
        SetEnvironmentVariable('PYTHONPATH', new_py_path),
        Node(
            package='car1_yolo_perception',
            executable='item_obb',
            name='item_obb',
            output='screen',
            parameters=[config_file, {'model_path': model_path}],
            emulate_tty=True,
        ),
    ])
