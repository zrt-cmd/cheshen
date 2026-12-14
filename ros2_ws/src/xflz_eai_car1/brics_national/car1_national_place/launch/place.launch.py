"""国赛 投放节点一键启动（可选带 bringup 臂 + 导航）。

用法：
  ros2 launch car1_national_place place.launch.py            # 带 bringup+导航
  ros2 launch car1_national_place place.launch.py with_nav:=false
"""
import os
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    with_nav = LaunchConfiguration('with_nav')
    with_bringup = LaunchConfiguration('with_bringup')

    actions = [
        DeclareLaunchArgument('with_nav', default_value='false', description='是否启动导航'),
        DeclareLaunchArgument('with_bringup', default_value='false', description='是否启动臂 bringup'),
    ]

    if with_nav:
        pass  # 导航需 map 参数，外部按需

    actions.append(Node(
        package='car1_national_place',
        executable='place_node',
        name='place_node',
        output='screen',
        parameters=[os.path.join(
            get_package_share_directory('car1_national_place'), 'config', 'place.yaml')],
    ))

    return LaunchDescription(actions)