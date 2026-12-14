"""真机数字孪生调试台一键启动 launch。

一条命令拉起：前置 bringup（含 robot_state_publisher / EKF / servo controller）
+ 深度相机驱动 + twin_bridge_node 调试中继。

用法：
  ros2 launch twin_debug.launch.py [with_bringup:=true|false] [with_camera:=true|false] \
      [no_camera:=true|false] [detect:=true|false] [port:=8001]

（run_twin_debug.sh 已封装智能检测：已有前置/相机则自动跳过对应驱动。）
"""
import os

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression


def _maybe_include_path(package, launch_file):
    """返回已安装包内 launch 文件的绝对路径；包缺失时返回 None。"""
    try:
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory(package), launch_file)
        if os.path.isfile(path):
            return path
    except Exception:
        pass
    return None


def generate_launch_description():
    script = os.path.abspath(os.path.join(
        os.path.dirname(__file__), '..', 'twin_bridge_node.py'))

    # twin 节点的 no_camera / detect 通过环境变量传递（Humble 无 IfElse，用 PythonExpression）
    def _bool_flag(cond):
        return PythonExpression(
            ["'1' if '", LaunchConfiguration(cond), "' == 'true' else '0'"])

    # ExecuteProcess 传 env 会替换整个环境（Humble），必须显式并入 os.environ 保留 PYTHONPATH 等
    env = {
        **os.environ,
        'TWIN_NO_CAMERA': _bool_flag('no_camera'),
        'TWIN_DETECT': _bool_flag('detect'),
    }

    actions = []

    # 前置 bringup（可选）：base_driver + robot_state_publisher + EKF + servo controller
    # 传 run_init_pose:=false —— 调试台启动时跳过 init_pose 归位，机械臂保持不动（不污染共享配置）
    bringup_path = _maybe_include_path('car1_bringup', 'launch/bringup.launch.py')
    if bringup_path is not None:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(bringup_path),
            launch_arguments={'run_init_pose': 'false'}.items(),
            condition=IfCondition(LaunchConfiguration('with_bringup'))))
    else:
        print('[twin_debug] car1_bringup 未找到，跳过 bringup（请确认已 colcon build）')

    # 深度相机驱动（可选）
    camera_path = _maybe_include_path('car1_peripherals', 'launch/depth_camera.launch.py')
    if camera_path is not None:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(camera_path),
            condition=IfCondition(LaunchConfiguration('with_camera'))))
    else:
        print('[twin_debug] car1_peripherals 未找到，跳过相机驱动')

    # arm_controller：让"下发真机执行"能真正驱动舵机（订阅 /arm_controller/joint_command）
    # 其 start_bringup 默认 false，不会重复起 bringup
    arm_path = _maybe_include_path('car1_arm_controller', 'launch/arm_controller.launch.py')
    if arm_path is not None:
        actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(arm_path)))
    else:
        print('[twin_debug] car1_arm_controller 未找到，跳过 arm_controller（下发真机将不执行）')

    actions.append(ExecuteProcess(
        cmd=['python3', script, '--port', LaunchConfiguration('port')],
        output='screen',
        env=env,
    ))

    return LaunchDescription([
        DeclareLaunchArgument('with_bringup', default_value='false',
                              description='是否启动前置 bringup'),
        DeclareLaunchArgument('with_camera', default_value='false',
                              description='是否启动深度相机驱动'),
        DeclareLaunchArgument('no_camera', default_value='false',
                              description='调试台是否不订阅相机画面'),
        DeclareLaunchArgument('detect', default_value='false',
                              description='是否启用方块检测'),
        DeclareLaunchArgument('port', default_value='8001'),
        *actions,
    ])
