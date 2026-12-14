#!/usr/bin/env python3
"""HP60C 深度相机 + YOLO 实时检测网页服务（一个命令拉起）。

Combine:
  - ascamera 驱动（RGB/Depth，原生话题名，勿改名）
  - cube_detector 检测节点
  - web_detect 网页服务（默认 8899，web:=false 可关掉）

用法：
    ros2 launch car1_yolo_perception detect_web.launch.py
    # 指定端口 / 关网页
    ros2 launch car1_yolo_perception detect_web.launch.py web_port:=9000
    ros2 launch car1_yolo_perception detect_web.launch.py web:=false
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

_VENV_SP = '/home/iflytek/ros2_venv/lib/python3.10/site-packages'


def generate_launch_description():
    pkg_share = get_package_share_directory('car1_yolo_perception')
    config_file = os.path.join(pkg_share, 'config', 'cube_detector.yaml')
    model_path = os.path.join(pkg_share, 'models', 'item_detect.rknn')
    confi_path = '/home/iflytek/ros2_ws/src/xflz_eai_car1/examples/camera/HP60C/src/ascamera/configurationfiles'

    py_path = os.environ.get('PYTHONPATH', '')
    new_py_path = _VENV_SP + (':' + py_path if py_path else '')

    ascamera_node = Node(
        namespace='ascamera_hp60c',
        package='ascamera',
        executable='ascamera_node',
        respawn=False,
        output='both',
        parameters=[
            {"confiPath": confi_path},
            {"usb_bus_no": -1},
            {"usb_path": "null"},
            {"color_pcl": False},
            {"pub_tfTree": False},
            {"depth_width": 640},
            {"depth_height": 480},
            {"rgb_width": 640},
            {"rgb_height": 480},
            {"fps": 25},
        ],
        remappings=[],
    )

    cube_detector_node = Node(
        package='car1_yolo_perception',
        executable='cube_detector',
        name='cube_detector',
        output='screen',
        parameters=[config_file, {'model_path': model_path}],
        emulate_tty=True,
    )

    web_detect_node = Node(
        package='car1_yolo_perception',
        executable='web_detect',
        name='web_detect',
        output='screen',
        parameters=[config_file,
                    {'model_path': model_path,
                     'require_mission_running': False,
                     'port': LaunchConfiguration('web_port')}],
        emulate_tty=True,
        condition=IfCondition(LaunchConfiguration('web')),
    )

    return LaunchDescription([
        DeclareLaunchArgument('web', default_value='true',
                              description='是否启动网页检测服务 (web:=false 关闭)'),
        DeclareLaunchArgument('web_port', default_value='8899',
                              description='网页检测服务端口'),
        SetEnvironmentVariable('PYTHONPATH', new_py_path),
        ascamera_node,
        cube_detector_node,
        web_detect_node,
    ])