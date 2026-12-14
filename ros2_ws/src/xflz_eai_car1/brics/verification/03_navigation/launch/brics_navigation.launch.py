#!/usr/bin/env python3
"""BRICS navigation launch: wraps car1_navigation with brics-specific map."""
import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    # BRICS 地图绝对路径
    brics_map = os.path.expanduser(
        '~/ros2_ws/src/xflz_eai_car1/brics/maps/brics_field.yaml'
    )

    # 复用通用导航栈，传入 brics 地图
    nav_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.expanduser(
                '~/ros2_ws/src/xflz_eai_car1/navigation/car1_navigation/launch/navigation.launch.py'
            )
        ),
        launch_arguments={
            'map_file': brics_map,
            'use_rviz': 'true',
        }.items()
    )

    return LaunchDescription([nav_launch])
