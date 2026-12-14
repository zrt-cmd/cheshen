"""Bring up the arm and RGB-D perception for a single stationary grasp test."""

import time
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap
from launch_ros.parameter_descriptions import ParameterValue


def _include(package, filename, **arguments):
    source = Path(get_package_share_directory(package)) / 'launch' / filename
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(source)),
                                    launch_arguments=arguments.items())


def _check_shared_hardware(_context):
    import rclpy
    from rclpy.context import Context

    context = Context()
    rclpy.init(context=context)
    probe = rclpy.create_node('stationary_grasp_launch_probe', context=context)
    shared = {'car1_base_driver', 'servo_controller', 'camera_publisher',
              'ascamera_node', 'cube_detector', 'robot_state_publisher'}
    try:
        for _ in range(8):
            occupied = shared.intersection(probe.get_node_names())
            if occupied:
                raise RuntimeError(f'已有节点在使用相同硬件: {", ".join(sorted(occupied))}')
            time.sleep(0.1)
    finally:
        probe.destroy_node()
        rclpy.shutdown(context=context)


def generate_launch_description():
    urdf = Path(get_package_share_directory('car1_description')) / 'urdf' / 'car1.urdf'
    return LaunchDescription([
        DeclareLaunchArgument('web', default_value='false',
                              description='启动原地抓取的 RGB 和深度网页监控'),
        DeclareLaunchArgument('web_fps', default_value='5.0',
                              description='网页视频推流帧率'),
        DeclareLaunchArgument('hover_only', default_value='false',
                              description='找到物块后保持在上方悬停，供测量使用'),
        DeclareLaunchArgument('compensate_reach', default_value='false',
                              description='启用三点前伸补偿并保持悬停'),
        OpaqueFunction(function=_check_shared_hardware),
        GroupAction([
            SetRemap(src='/car1_base_driver/set_motor', dst='/stationary_grasp/unused_motor_input'),
            _include('car1_base_driver', 'base_driver.launch.py'),
        ]),
        _include('car1_servo_controller', 'servo_controller.launch.py'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': urdf.read_text(encoding='utf-8')}],
             output='screen'),
        _include('car1_peripherals', 'depth_camera.launch.py'),
        _include('car1_yolo_perception', 'cube_detector.launch.py',
                 web=LaunchConfiguration('web'), web_fps=LaunchConfiguration('web_fps'),
                 show_cube_locate='false'),
        Node(package='car1_brics_task', executable='stationary_grasp',
             name='stationary_grasp', output='screen', emulate_tty=True,
             parameters=[{
                 'hover_only': ParameterValue(LaunchConfiguration('hover_only'), value_type=bool),
                 'compensate_reach': ParameterValue(
                     LaunchConfiguration('compensate_reach'), value_type=bool),
             }]),
    ])
