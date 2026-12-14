"""国赛 M2 窄道一键启动（自建 bringup，不改其它项目）。

在 car1_national_channel 包内自行组合窄道测试所需**主流程**节点：
  雷达(COIN-D6) + base_driver(STM32) + URDF/TF + chassis_controller
  (run_init_pose:=false 臂不动) + channel_nav。

不依赖/不修改 brics、car1_bringup 等其它项目文件；参考 brics 的
bringup/chassis_controller 启动方式在包内重排。

可视化 channel_viz 不随本 launch（专用终端单独运行）：
  ros2 run car1_national_channel channel_viz

默认不带深度相机（窄道只用激光+EKF）。

用法：
  ros2 launch car1_national_channel narrow_channel.launch.py
  # 触发： ros2 service call /channel_nav/start std_srvs/srv/Trigger
  # 停止： ros2 service call /channel_nav/stop std_srvs/srv/Trigger
  # 可视化专用终端： ros2 run car1_national_channel channel_viz
  # 不要 base/底盘： with_base:=false
  # 不要雷达：       with_lidar:=false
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
    with_base = LaunchConfiguration('with_base')

    actions = [
        DeclareLaunchArgument('with_lidar', default_value='true',
                              description='是否启动雷达（COIN-D6 /scan）'),
        DeclareLaunchArgument('with_base', default_value='true',
                              description='是否启动底盘/URDF/chassis（odom/ekf/servo；run_init_pose:=false 臂不动）'),
    ]

    # 1. 雷达
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('car1_peripherals'), 'launch', 'lidar.launch.py')),
        condition=IfCondition(with_lidar),
    ))

    # 2. 底盘 + URDF/TF + chassis_controller（参考 brics bringup，在包内自建，不改其它项目）
    base_pkg = get_package_share_directory('car1_base_driver')
    cb_pkg = get_package_share_directory('controller')
    desc_pkg = get_package_share_directory('car1_description')
    urdf_file = os.path.join(desc_pkg, 'urdf', 'car1.urdf')
    with open(urdf_file, 'r') as f:
        robot_desc = f.read()

    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(base_pkg, 'launch', 'base_driver.launch.py')),
        condition=IfCondition(with_base),
    ))
    actions.append(Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[{'robot_description': robot_desc}],
        output='screen',
        condition=IfCondition(with_base),
    ))
    actions.append(Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        arguments=[urdf_file],
        parameters=[{'source_list': ['joint_states']}, {'rate': 20}],
        output='screen',
        condition=IfCondition(with_base),
    ))
    actions.append(Node(
        package='car1_bringup',
        executable='robot_description_pub',
        name='robot_description_pub',
        output='screen',
        condition=IfCondition(with_base),
    ))
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            cb_pkg, 'launch', 'chassis_controller.launch.py')),
        # run_init_pose:=false → 机械臂不归位（窄道测试臂不动）
        launch_arguments={'run_init_pose': 'false'}.items(),
        condition=IfCondition(with_base),
    ))

    # 3. 窄道节点
    actions.append(Node(
        package='car1_national_channel',
        executable='channel_nav',
        name='channel_nav_node',
        output='screen',
        parameters=[os.path.join(
            get_package_share_directory('car1_national_channel'), 'config', 'channel.yaml')],
    ))

    return LaunchDescription(actions)
