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

    # rknnlite/shapely 装在 ros2_venv，运行时需把其 site-packages 加入 PYTHONPATH
    py_path = os.environ.get('PYTHONPATH', '')
    new_py_path = _VENV_SP + (':' + py_path if py_path else '')

    return LaunchDescription([
        DeclareLaunchArgument('window', default_value='false',
                              description='是否启动实时显示窗口 live_view'),
        DeclareLaunchArgument('web', default_value='true',
                              description='是否启动四画面网页服务 web_detect (端口可 web_port:=8899)'),
        DeclareLaunchArgument('web_port', default_value='8899',
                              description='网页检测服务端口'),
        DeclareLaunchArgument('show_depth', default_value='true',
                              description='网页显示 Depth 伪彩色画面'),
        DeclareLaunchArgument('show_rgb_raw', default_value='true',
                              description='网页显示 RGB 原图画面'),
        DeclareLaunchArgument('show_cube_locate', default_value='true',
                              description='网页显示 opencv 白框画面'),
        DeclareLaunchArgument('web_fps', default_value='10.0',
                              description='网页推流帧率'),
        SetEnvironmentVariable('PYTHONPATH', new_py_path),
        Node(
            package='car1_yolo_perception',
            executable='cube_detector',
            name='cube_detector',
            output='screen',
            parameters=[config_file, {'model_path': model_path}],
            emulate_tty=True,
        ),
        # 实时显示窗口（可选，window:=true 时启动）：cv2.imshow 实时标注摄像头画面
        Node(
            package='car1_yolo_perception',
            executable='live_view',
            name='live_view',
            output='screen',
            parameters=[config_file, {'model_path': model_path}],
            emulate_tty=True,
            condition=IfCondition(LaunchConfiguration('window')),
        ),
        # 四画面网页服务（可选，web:=true 时启动）：局域网浏览器访问 0.0.0.0:<web_port>
        # 四画面 = RGB+YOLO / RGB原图 / Depth伪彩色 / opencv白框（web_detect 轮询
        # cube_detector 服务拿 YOLO 结果，不自己加载 rknn）
        Node(
            package='car1_yolo_perception',
            executable='web_detect',
            name='web_detect',
            output='screen',
            parameters=[config_file,
                        {'port': LaunchConfiguration('web_port'),
                         'fps': LaunchConfiguration('web_fps'),
                         'show_depth': LaunchConfiguration('show_depth'),
                         'show_rgb_raw': LaunchConfiguration('show_rgb_raw'),
                         'show_cube_locate': LaunchConfiguration('show_cube_locate')}],
            emulate_tty=True,
            condition=IfCondition(LaunchConfiguration('web')),
        ),
    ])
