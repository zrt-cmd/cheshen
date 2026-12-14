"""Start the hybrid BRICS task through the existing upgrade launch command."""
import time
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def guard_existing_nodes(context):
    import rclpy

    mission_nodes = {'pickup_upgrade', 'mission_orchestrator'}
    stack_nodes = {'car1_base_driver', 'camera_publisher', 'ascamera_node',
                   'cube_detector', 'odom_publisher', 'robot_state_publisher',
                   'm1ct_d2_node', 'bt_navigator', 'servo_controller', 'ocr_node',
                   'arm_controller', 'tts_node', 'wake_word_node'}
    occupied = mission_nodes.copy()
    if IfCondition(LaunchConfiguration('start_stack')).evaluate(context):
        occupied.update(stack_nodes)
    probe_context = rclpy.Context()
    rclpy.init(args=[], context=probe_context)
    probe = rclpy.create_node('pickup_stack_probe', context=probe_context)
    try:
        deadline = time.monotonic() + 1.4
        while time.monotonic() < deadline:
            running = {name for name, _ in probe.get_node_names_and_namespaces()} & occupied
            if running:
                raise RuntimeError(f'已有车载节点 {sorted(running)}。请确认本车当前任务后再启动。')
            time.sleep(.1)
    finally:
        probe.destroy_node()
        rclpy.shutdown(context=probe_context)
    return []


def generate_launch_description():
    share = Path(get_package_share_directory('car1_brics_task_upgrade'))
    base_map = Path.home() / 'ros2_ws/src/xflz_eai_car1/brics/maps/brics_prelim_field_nav.yaml'
    start_stack = LaunchConfiguration('start_stack')
    options = {
        'start_navigation': start_stack,
        'start_arm': start_stack,
        'start_camera': start_stack,
        'start_perception': start_stack,
        'start_speech': start_stack,
        'velocity_source_control': LaunchConfiguration('velocity_source_control'),
        'map_file': LaunchConfiguration('map_file'),
        'params_file': LaunchConfiguration('params_file'),
        'use_rviz': LaunchConfiguration('use_rviz'),
        'web': 'false',
        'auto_start': 'false',
    }
    inner = PythonLaunchDescriptionSource(str(share / 'launch/brics_mission.launch.py'))
    return LaunchDescription([
        DeclareLaunchArgument('start_stack', default_value='false'),
        DeclareLaunchArgument('velocity_source_control', default_value='true'),
        DeclareLaunchArgument('map_file', default_value=str(base_map)),
        DeclareLaunchArgument('params_file', default_value=str(share / 'config/mission.yaml')),
        DeclareLaunchArgument('use_rviz', default_value='false'),
        OpaqueFunction(function=guard_existing_nodes),
        IncludeLaunchDescription(inner, launch_arguments=options.items()),
    ])
