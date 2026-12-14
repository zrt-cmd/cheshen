"""国赛 M1 唤醒触发节点独立 launch。

单开本节点即可独立测试唤醒触发（不依赖任务状态机）。

用法：
  # 只验 detected 话题（mock 订阅端）：
  ros2 launch car1_national_speech wake_trigger.launch.py trigger_mode:=topic
  # 另一终端：ros2 topic echo /wake_trigger/detected

  # 只验 start 服务（需 mock /mission_orchestrator/start）：
  ros2 launch car1_national_speech wake_trigger.launch.py trigger_mode:=service

  # 默认 both
  ros2 launch car1_national_speech wake_trigger.launch.py
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    trigger_mode = LaunchConfiguration('trigger_mode')
    single_shot = LaunchConfiguration('single_shot')

    args = [
        DeclareLaunchArgument('trigger_mode', default_value='both',
                              description='service/topic/both'),
        DeclareLaunchArgument('single_shot', default_value='true',
                              description='命中一次即禁用唤醒'),
    ]

    node = Node(
        package='car1_national_speech',
        executable='wake_trigger',
        name='wake_trigger_node',
        output='screen',
        parameters=[{
            'trigger_mode': trigger_mode,
            'single_shot': single_shot,
        }],
    )

    return LaunchDescription(args + [node])
