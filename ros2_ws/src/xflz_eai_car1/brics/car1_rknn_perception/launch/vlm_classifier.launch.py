import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('car1_rknn_perception')
    config_file = os.path.join(pkg_share, 'config', 'vlm_classifier.yaml')

    return LaunchDescription([
        Node(
            package='car1_rknn_perception',
            executable='vlm_node',
            name='vlm_classifier',
            output='screen',
            parameters=[config_file],
            emulate_tty=True,
        ),
    ])
