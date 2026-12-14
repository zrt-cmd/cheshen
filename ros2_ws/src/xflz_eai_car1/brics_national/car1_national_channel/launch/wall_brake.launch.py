"""雷达墙距刹车测试一键启动（car1_national_channel 内自建，不改其它项目）。

组合刹车测试所需主流程节点：
  雷达(COIN-D6) + base_driver(STM32) + URDF/TF + chassis_controller
  (run_init_pose:=false 臂不动) + wall_brake。

可覆盖的被测参数（命令行传参）：
  target_wall / approach_v / target_dist / dist_tol / angle_tol_deg
其余参数从 config/wall_brake.yaml 读。

用法：
  ros2 launch car1_national_channel wall_brake.launch.py \
      target_wall:=front approach_v:=0.15 target_dist:=0.20 dist_tol:=0.02 angle_tol_deg:=3
  # 触发： ros2 service call /wall_brake/start std_srvs/srv/Trigger
  # 停止： ros2 service call /wall_brake/stop std_srvs/srv/Trigger
  # 看结果： ros2 topic echo /wall_brake/result   （一次性 latched）
  # 不要底盘/雷达： with_base:=false / with_lidar:=false
"""
import os
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    with_lidar = LaunchConfiguration('with_lidar')
    with_base = LaunchConfiguration('with_base')

    actions = [
        DeclareLaunchArgument('with_lidar', default_value='true',
                              description='是否启动雷达（COIN-D6 /scan）'),
        DeclareLaunchArgument('with_base', default_value='true',
                              description='是否启动底盘/URDF/chassis（odom/ekf；臂不动）'),
        DeclareLaunchArgument('target_wall', default_value='front',
                              description='目标墙：front | left | right'),
        DeclareLaunchArgument('approach_v', default_value='0.10',
                              description='逼近速度 (m/s)'),
        DeclareLaunchArgument('target_dist', default_value='0.08',
                              description='目标垂距：雷达到墙 (m)'),
        DeclareLaunchArgument('dist_tol', default_value='0.03',
                              description='距离容差 (m)'),
        DeclareLaunchArgument('angle_tol_deg', default_value='5.0',
                              description='方正角容差 (deg)'),
        DeclareLaunchArgument('front_lateral_mode', default_value='auto',
                              description='横向防护：auto=自适应居中 | fixed=贴指定侧墙 | off'),
        DeclareLaunchArgument('corridor_width_m', default_value='0.45',
                              description='通道标称宽 (m, 雷达口径)'),
        DeclareLaunchArgument('width_tol_m', default_value='0.15',
                              description='通道判据容差 (m)'),
        DeclareLaunchArgument('front_ref_side', default_value='right',
                              description='fixed 模式贴的参照侧墙：left | right'),
        DeclareLaunchArgument('side_follow_m', default_value='0.20',
                              description='fixed 模式参照侧墙目标距离 (m, 雷达口径)'),
        DeclareLaunchArgument('front_sector_deg', default_value='35.0',
                              description='前墙取点扇区 ±(deg)'),
        DeclareLaunchArgument('front_core_deg', default_value='5.0',
                              description='正前方窄波束 ±(deg)，估前墙距离'),
        DeclareLaunchArgument('front_x_band_m', default_value='0.08',
                              description='前墙 x 带半宽 (m)，滤侧墙'),
        DeclareLaunchArgument('yaw_lpf_alpha', default_value='0.3',
                              description='航向一阶低通系数(1=不滤波)'),
        DeclareLaunchArgument('yaw_deadband_deg', default_value='0.5',
                              description='航向死区 (deg)'),
        DeclareLaunchArgument('decel_margin_m', default_value='0.015',
                              description='停判据减速余量 (m)：越大停得越早、越保守'),
        DeclareLaunchArgument('turn_to_opening', default_value='true',
                              description='到位后是否判开口并原地转 90°（false=只测前墙）'),
        DeclareLaunchArgument('opening_m', default_value='0.50',
                              description='侧墙距 > 此值判为开口 (m)'),
        DeclareLaunchArgument('turn_angle_deg', default_value='90.0',
                              description='转向角 (deg)'),
        DeclareLaunchArgument('turn_tol_deg', default_value='3.0',
                              description='转向到位容差 (deg)'),
        DeclareLaunchArgument('max_cycles', default_value='20',
                              description='循环上限（逼近→判开口→转90°）'),
        DeclareLaunchArgument('front_max_range_m', default_value='10.0',
                              description='前墙检测量程上限 (m)，超过视为前方无墙'),
        DeclareLaunchArgument('stop_on_both_open', default_value='true',
                              description='直行中两侧都开口即停止（到达目的地）'),
        DeclareLaunchArgument('trim_heading', default_value='true',
                              description='到位后是否小幅修航向（不做大角度原地转）'),
        DeclareLaunchArgument('trim_max_deg', default_value='8.0',
                              description='允许修的最大倾角 (deg)，超过放弃'),
        DeclareLaunchArgument('trim_wz_max', default_value='0.25',
                              description='修正角速度上限 (rad/s)'),
    ]

    # 1. 雷达
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('car1_peripherals'), 'launch', 'lidar.launch.py')),
        condition=IfCondition(with_lidar),
    ))

    # 2. 底盘 + URDF/TF + chassis_controller（臂不动）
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
        launch_arguments={'run_init_pose': 'false'}.items(),
        condition=IfCondition(with_base),
    ))

    # 3. 刹车测试节点（yaml 默认 + 命令行覆盖）
    actions.append(Node(
        package='car1_national_channel',
        executable='wall_brake',
        name='wall_brake_node',
        output='screen',
        parameters=[
            os.path.join(get_package_share_directory('car1_national_channel'),
                         'config', 'wall_brake.yaml'),
            {
                # 字符串型；浮点用 ParameterValue(value_type=float) 强制，
                # 否则 angle_tol_deg:=3 会被推断成 INTEGER 而节点声明的是 DOUBLE
                'target_wall': ParameterValue(
                    LaunchConfiguration('target_wall'), value_type=str),
                'approach_v': ParameterValue(
                    LaunchConfiguration('approach_v'), value_type=float),
                'target_dist': ParameterValue(
                    LaunchConfiguration('target_dist'), value_type=float),
                'dist_tol': ParameterValue(
                    LaunchConfiguration('dist_tol'), value_type=float),
                'angle_tol_deg': ParameterValue(
                    LaunchConfiguration('angle_tol_deg'), value_type=float),
                'front_lateral_mode': ParameterValue(
                    LaunchConfiguration('front_lateral_mode'), value_type=str),
                'corridor_width_m': ParameterValue(
                    LaunchConfiguration('corridor_width_m'), value_type=float),
                'width_tol_m': ParameterValue(
                    LaunchConfiguration('width_tol_m'), value_type=float),
                'front_ref_side': ParameterValue(
                    LaunchConfiguration('front_ref_side'), value_type=str),
                'side_follow_m': ParameterValue(
                    LaunchConfiguration('side_follow_m'), value_type=float),
                'front_sector_deg': ParameterValue(
                    LaunchConfiguration('front_sector_deg'), value_type=float),
                'front_core_deg': ParameterValue(
                    LaunchConfiguration('front_core_deg'), value_type=float),
                'front_x_band_m': ParameterValue(
                    LaunchConfiguration('front_x_band_m'), value_type=float),
                'yaw_lpf_alpha': ParameterValue(
                    LaunchConfiguration('yaw_lpf_alpha'), value_type=float),
                'yaw_deadband_deg': ParameterValue(
                    LaunchConfiguration('yaw_deadband_deg'), value_type=float),
                'decel_margin_m': ParameterValue(
                    LaunchConfiguration('decel_margin_m'), value_type=float),
                'turn_to_opening': ParameterValue(
                    LaunchConfiguration('turn_to_opening'), value_type=bool),
                'opening_m': ParameterValue(
                    LaunchConfiguration('opening_m'), value_type=float),
                'turn_angle_deg': ParameterValue(
                    LaunchConfiguration('turn_angle_deg'), value_type=float),
                'turn_tol_deg': ParameterValue(
                    LaunchConfiguration('turn_tol_deg'), value_type=float),
                'max_cycles': ParameterValue(
                    LaunchConfiguration('max_cycles'), value_type=int),
                'front_max_range_m': ParameterValue(
                    LaunchConfiguration('front_max_range_m'), value_type=float),
                'stop_on_both_open': ParameterValue(
                    LaunchConfiguration('stop_on_both_open'), value_type=bool),
                'trim_heading': ParameterValue(
                    LaunchConfiguration('trim_heading'), value_type=bool),
                'trim_max_deg': ParameterValue(
                    LaunchConfiguration('trim_max_deg'), value_type=float),
                'trim_wz_max': ParameterValue(
                    LaunchConfiguration('trim_wz_max'), value_type=float),
            },
        ],
    ))

    return LaunchDescription(actions)
