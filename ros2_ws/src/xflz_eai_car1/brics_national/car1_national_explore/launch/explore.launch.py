"""国赛 M3 物质探索搜索一键启动（雷达 + bringup + 探索节点）。

用法：
  # 一键启动（默认：雷达 + bringup(run_init_pose:=false) + explore_node）
  ros2 launch car1_national_explore explore.launch.py

  # 触发探索：
  ros2 service call /explore/start std_srvs/srv/Trigger
  # 检出后暂停 / 续搜 / 停止：
  ros2 service call /explore/pause std_srvs/srv/Trigger
  ros2 service call /explore/resume std_srvs/srv/Trigger
  ros2 service call /explore/stop std_srvs/srv/Trigger

  # 不要 bringup/雷达（如已另起）：
  ros2 launch car1_national_explore explore.launch.py with_bringup:=false with_lidar:=false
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
    with_lidar = LaunchConfiguration('with_lidar')
    with_bringup = LaunchConfiguration('with_bringup')

    actions = [
        DeclareLaunchArgument('with_lidar', default_value='true',
                              description='是否启动雷达（COIN-D6 /scan）'),
        DeclareLaunchArgument('with_bringup', default_value='true',
                              description='是否启动底盘 bringup（odom/ekf；run_init_pose:=false 臂不动）'),
    ]

    actions.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('car1_peripherals'), 'launch', 'lidar.launch.py')),
            condition=IfCondition(with_lidar),
        )
    )

    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('car1_bringup'), 'launch', 'bringup.launch.py')),
        launch_arguments={'run_init_pose': 'false'}.items(),
        condition=IfCondition(with_bringup),
    )
    actions.append(bringup)

    actions.append(Node(
        package='car1_national_explore',
        executable='explore_node',
        name='explore_node',
        output='screen',
        parameters=[os.path.join(
            get_package_share_directory('car1_national_explore'), 'config', 'explore.yaml')],
    ))

    return LaunchDescription(actions)