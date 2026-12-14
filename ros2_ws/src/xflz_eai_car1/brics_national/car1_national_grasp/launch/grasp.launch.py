"""国赛 抓取节点一键启动（bringup 臂需在位）。

用法：
  # 一键启动（默认带 bringup=臂+底盘）
  ros2 launch car1_national_grasp grasp.launch.py

  # 不要 bringup（如已另起）
  ros2 launch car1_national_grasp grasp.launch.py with_bringup:=false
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
    with_bringup = LaunchConfiguration('with_bringup')

    actions = [
        DeclareLaunchArgument('with_bringup', default_value='true',
                              description='是否启动臂 bringup'),
    ]

    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('car1_bringup'), 'launch', 'bringup.launch.py')),
        condition=IfCondition(with_bringup),
    )
    actions.append(bringup)

    # 臂控制器（IK 抓取需要）
    arm_ctrl = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('car1_arm_controller'), 'launch', 'arm_controller.launch.py')),
        condition=IfCondition(with_bringup),
    )
    actions.append(arm_ctrl)

    actions.append(Node(
        package='car1_national_grasp',
        executable='grasp_node',
        name='grasp_node',
        output='screen',
        parameters=[os.path.join(
            get_package_share_directory('car1_national_grasp'), 'config', 'grasp.yaml')],
    ))

    return LaunchDescription(actions)