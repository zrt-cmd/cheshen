#!/usr/bin/env python3
"""BRICS-FS-57 完整任务一键启动（依赖驱动事件链，替代固定 Timer 错峰）。

启动编排（依赖 DAG → 分层并行）：
  Stage0  navigation        t=0     底盘 + 雷达 + AMCL + Nav2（导航内含 bringup）
  Stage1  arm/camera/speech bt_navigator 启动后并行拉起
  Stage2  OCR               ascamera_node 启动后拉起（OCR 订阅相机 rgb0/image）
  Stage3  CUBE              ocr_node 启动后拉起（OCR 后起，避 NPU 争抢）
  Stage4  task              cube_detector 启动后拉起（依赖 NAV/CAMERA/OCR/CUBE）
  Stage5  rviz              mission_orchestrator 启动自检收尾(READY/FAILED)后拉起。
                            导航不再内建 RViz（nav use_rviz:=false）：把 RViz 移出启动期，
                            避免其软渲染抢 CPU 拖慢 OCR/CUBE/LLM 模型加载。语义=成功即起，
                            失败(自检超时 FAILED ~62s)也兜底起，留地图/TF 画面供排障。

每个阶段 gate 双触发：
  - OnProcessStart(关键进程)  → 进程启动即放行下一阶段
  - TimerAction(0s) 兜底      → 若对应 start_*=false（模块被禁用，如空转验证），
                                跳过等待直接放行，避免链卡死。

触发任务（service）：
  ros2 service call /mission_orchestrator/start std_srvs/srv/Trigger

空转验证（不开任何硬件，全模拟跑状态机；无导航无地图，RViz 无画面故一并关掉）：
  ros2 launch car1_brics_task brics_mission.launch.py \
    start_navigation:=false start_arm:=false start_camera:=false \
    start_perception:=false start_speech:=false \
    auto_start:=true dry_run:=true nav_simulate:=true \
    cube_simulate:=true cube_locate_backend:=simulate use_rviz:=false

关闭（一键优雅）：
  bash src/xflz_eai_car1/brics/shutdown.sh
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit, OnProcessStart
from launch.events.process import matches_executable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _pkg_launch(pkg, launch_file):
    pkg_share = get_package_share_directory(pkg)
    return PythonLaunchDescriptionSource(os.path.join(pkg_share, 'launch', launch_file))


def _pickup_spin_nodes(context):
    if any(IfCondition(LaunchConfiguration(mode)).evaluate(context)
           for mode in ('dry_run', 'nav_simulate')):
        return []

    managed = IfCondition(LaunchConfiguration('velocity_source_control')).evaluate(context)
    return [
        Node(
            package='nav2_behaviors',
            executable='behavior_server',
            name='pickup_spin_server',
            parameters=[{
                'behavior_plugins': ['pickup_search_spin'],
                'pickup_search_spin.plugin': 'nav2_behaviors/Spin',
                'global_frame': 'odom',
                'robot_base_frame': 'base_footprint',
                'max_rotational_vel': 0.50,
                'min_rotational_vel': 0.25,
                'rotational_acc_lim': 0.8,
            }],
            remappings=[('cmd_vel', 'cmd_vel_nav' if managed else 'cmd_vel')],
            output='screen',
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='pickup_spin_lifecycle',
            parameters=[{'autostart': True, 'node_names': ['pickup_spin_server']}],
            output='screen',
        ),
    ]


def generate_launch_description():
    task_pkg = get_package_share_directory('car1_brics_task_upgrade')
    default_params = os.path.join(task_pkg, 'config', 'mission.yaml')
    brics_map = os.path.join(
        os.path.expanduser('~'), 'ros2_ws', 'src', 'xflz_eai_car1',
        'brics', 'maps', 'brics_prelim_field_nav.yaml')

    args = [
        DeclareLaunchArgument('map_file', default_value=brics_map),
        DeclareLaunchArgument('use_rviz', default_value='true',
                              description='是否在模块自检通过后启动 RViz（改由本 launch 延迟拉起，导航不再内建；无导航的调试/空转请设 false）'),
        DeclareLaunchArgument('start_navigation', default_value='true'),
        DeclareLaunchArgument('velocity_source_control',
                              default_value=LaunchConfiguration('start_navigation')),
        DeclareLaunchArgument('start_arm', default_value='true'),
        DeclareLaunchArgument('start_camera', default_value='true'),
        DeclareLaunchArgument('start_perception', default_value='true'),
        DeclareLaunchArgument('start_speech', default_value='true'),
        DeclareLaunchArgument('web', default_value='true',
                              description='是否启动四画面网页(web_detect)，web:=false 关闭'),
        DeclareLaunchArgument('web_port', default_value='8899',
                              description='四画面网页端口'),
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('auto_start', default_value='false'),
        DeclareLaunchArgument('dry_run', default_value='false'),
        DeclareLaunchArgument('nav_simulate', default_value='false'),
        DeclareLaunchArgument('cube_simulate', default_value='false'),
        DeclareLaunchArgument('cube_locate_backend', default_value='yolo'),
    ]

    # --- Stage0 navigation：内含 bringup + lidar + AMCL + Nav2 ---
    navigation_launch = IncludeLaunchDescription(
        _pkg_launch('car1_navigation', 'navigation.launch.py'),
        # RViz 不由导航内建（t=0 会抢占启动期 CPU），改由 Stage5 自检通过后统一拉起，
        # 故这里固定传给导航 use_rviz:=false；RViz 是否要由下方 use_rviz 参数控制。
        launch_arguments={
            'map_file': LaunchConfiguration('map_file'),
            'use_rviz': 'false',
            'velocity_source_control': LaunchConfiguration('velocity_source_control'),
            # Nav2 组（controller/planner/behavior/bt/velocity + lifecycle manager）
            # 交给下方监督器单独拉起，便于失败时只重启这一组、保留底盘和定位。
            'start_nav_group': 'false',
        }.items(),
        condition=IfCondition(LaunchConfiguration('start_navigation')),
    )

    # --- Stage1 arm（依赖 navigation 内含 bringup）/ camera / speech ---
    arm_launch = IncludeLaunchDescription(
        _pkg_launch('car1_arm_controller', 'arm_controller.launch.py'),
        launch_arguments={'start_bringup': 'false'}.items(),
        condition=IfCondition(LaunchConfiguration('start_arm')),
    )
    camera_launch = IncludeLaunchDescription(
        _pkg_launch('car1_peripherals', 'depth_camera.launch.py'),
        condition=IfCondition(LaunchConfiguration('start_camera')),
    )
    speech_launch = IncludeLaunchDescription(
        _pkg_launch('car1_speech', 'speech.launch.py'),
        condition=IfCondition(LaunchConfiguration('start_speech')),
    )

    # --- Stage2 OCR / Stage3 CUBE ---
    ocr_launch = IncludeLaunchDescription(
        _pkg_launch('car1_rknn_perception', 'ocr.launch.py'),
        condition=IfCondition(LaunchConfiguration('start_perception')),
    )
    cube_launch = IncludeLaunchDescription(
        _pkg_launch('car1_yolo_perception', 'cube_detector.launch.py'),
        # 四画面网页(web_detect)默认启动（现场调试看白框/深度），web:=false 关闭。
        # web_detect 轮询 cube_detector 服务拿 YOLO 结果，不自己加载 rknn（无双实例）。
        launch_arguments={
            'web': LaunchConfiguration('web'),
            'web_port': LaunchConfiguration('web_port'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('start_perception')),
    )

    # --- Stage4 task：mission_orchestrator ---
    task_node = Node(
        package='car1_brics_task_upgrade',
        executable='mission_orchestrator',
        name='mission_orchestrator',
        output='screen',
        emulate_tty=True,
        parameters=[
            LaunchConfiguration('params_file'),
            {'auto_start': LaunchConfiguration('auto_start'),
             'dry_run': LaunchConfiguration('dry_run'),
             'nav_simulate': LaunchConfiguration('nav_simulate'),
             'velocity_source_control': LaunchConfiguration('velocity_source_control'),
             'cube_simulate': LaunchConfiguration('cube_simulate'),
             'cube_locate_backend': LaunchConfiguration('cube_locate_backend')},
        ],
    )

    # ---- 依赖门控：严格串联（上一阶段拉起后间隔 STAGE_GAP 秒再拉下一阶段）----
    # 原实现用 bt_navigator「进程启动」当门控，但进程启动≠Nav2 激活：OCR/YOLO/语音
    # 模型加载会与 Nav2 lifecycle 激活抢 CPU，导致心跳/服务调用超时、bringup 中止
    # （现场出现过 behavior_server bond 超时、controller_server get_state 失败）。
    # 现在：等 Nav2 真正 active → 1s → arm → 1s → camera → 1s → speech → 1s → OCR
    #       → 1s → CUBE → 1s → mission_orchestrator。
    STAGE_GAP = 1.0

    def _make_gate(proc_name, switch, actions, msg):
        """gate：本阶段关键进程启动 → 间隔 STAGE_GAP 秒后放行下一阶段。

        模块被禁用(start_*=false)时立即放行，避免依赖进程永不出现导致链卡死。
        """
        fired = {'done': False}

        def _fire(context):
            if fired['done']:
                return None
            fired['done'] = True
            return [LogInfo(msg=msg),
                    TimerAction(period=STAGE_GAP, actions=actions)]

        def _on_proc_start(event, context):
            return _fire(context)

        def _fallback(context):
            # 模块被禁用：跳过等待，直接放行下一阶段（避免依赖进程永不出现导致链卡死）
            if context.launch_configurations.get(switch, 'true') == 'false':
                return _fire(context)
            return None

        # 用 matches_executable（匹配 cmd[0].endswith）而非 matches_name：
        # launch 会给进程名自动加 `-N` 后缀（如 bt_navigator-1），matches_name 会匹配失败，
        # 导致真机事件链静默卡死只剩 fallback 兜底。
        return [
            RegisterEventHandler(
                OnProcessStart(target_action=matches_executable(proc_name),
                               on_start=_on_proc_start)),
            TimerAction(period=0.0, actions=[OpaqueFunction(function=_fallback)]),
        ]

    # ---- Nav2 组监督器：定位 active 后拉 Nav2，失败只重启 Nav2 组（最多 2 次）----
    # 背景：启动期 lifecycle change_state/get_state 偶发超时会导致
    # "Failed to bring up all requested nodes"。原实现只看等待进程退出、不看退出码，
    # 失败也会放行后续模块，日志还会误报 Nav2 active。
    # 现在：监督器独占 Nav2 组（navigation_base.launch.py：controller/planner/
    # behavior/bt/velocity + lifecycle_manager_navigation），底盘与定位保持不动。
    # 每次 attempt 等 is_active=True；失败 SIGINT 清理后重试；两次都失败则标记
    # failed，不启动后续模块、停在待命并保留日志。
    nav_marker = f'/tmp/nav2_group_state_{os.getpid()}'
    nav_supervisor_path = os.path.expanduser(
        '~/ros2_upgrade_ws/src/car1_brics_task_upgrade/scripts/nav2_supervisor.py')

    # 等监督器写 ready/failed（最多 360s）；退出码 0 才代表 Nav2 真 active。
    nav_ready_wait = ExecuteProcess(
        cmd=['bash', '-c',
             'M="$1"; for i in $(seq 1 720); do '
             'if [ -f "$M" ]; then s=$(cat "$M" 2>/dev/null); '
             '[ "$s" = ready ] && exit 0; [ "$s" = failed ] && exit 1; fi; '
             'sleep 0.5; done; exit 1', '_', nav_marker],
        output='screen',
    )

    def _on_nav_ready(event, context):
        if event.returncode != 0:
            return [LogInfo(msg='[chain] ✘ Nav2 未能激活（已重试 2 次），停止后续模块，'
                                '停在待命并保留日志')]
        return [LogInfo(msg=f'[chain] Nav2 active → {STAGE_GAP:g}s 后启动 arm_controller'),
                TimerAction(period=STAGE_GAP, actions=[arm_launch])]

    def _start_stage1(context):
        # 导航禁用（空转/调试）：不等 Nav2，间隔 STAGE_GAP 后直接拉 arm
        if not IfCondition(LaunchConfiguration('start_navigation')).evaluate(context):
            return [LogInfo(msg=f'[chain] 导航禁用 → {STAGE_GAP:g}s 后启动 arm_controller'),
                    TimerAction(period=STAGE_GAP, actions=[arm_launch])]
        managed = IfCondition(LaunchConfiguration('velocity_source_control')).evaluate(context)
        supervisor = ExecuteProcess(
            cmd=['python3', nav_supervisor_path, nav_marker],
            additional_env={'NAV_BEHAVIOR_VELOCITY_TOPIC':
                            'cmd_vel_nav' if managed else 'cmd_vel'},
            output='screen',
        )
        return [LogInfo(msg='[chain] 启动 Nav2 监督器：定位 active 后拉 Nav2，失败只重启 Nav2 组'),
                supervisor, nav_ready_wait]

    chain = [
        RegisterEventHandler(OnProcessExit(
            target_action=nav_ready_wait, on_exit=_on_nav_ready)),
        OpaqueFunction(function=_start_stage1),
    ]
    chain += _make_gate(
        'arm_controller', 'start_arm',
        [camera_launch],
        '[chain] arm_controller 已拉起 → 1s 后启动 camera')
    chain += _make_gate(
        'ascamera_node', 'start_camera',
        [speech_launch],
        '[chain] ascamera_node 已拉起 → 1s 后启动 speech')
    chain += _make_gate(
        'wake_word_node', 'start_speech',
        [ocr_launch],
        '[chain] wake_word_node 已拉起 → 1s 后启动 OCR')
    chain += _make_gate(
        'ocr_node', 'start_perception',
        [cube_launch],
        '[chain] ocr_node 已拉起 → 1s 后启动 CUBE（避 NPU 争抢）')
    chain += _make_gate(
        'cube_detector', 'start_perception',
        [task_node],
        '[chain] cube_detector 已拉起 → 1s 后启动 mission_orchestrator')

    # 关键进程拉起日志（启动完成）
    for _p in ['bt_navigator', 'arm_controller', 'ascamera_node', 'ocr_node',
               'cube_detector', 'tts_node', 'wake_word_node', 'mission_orchestrator']:
        chain.append(RegisterEventHandler(OnProcessStart(
            target_action=matches_executable(_p),
            on_start=lambda e, c, p=_p: [LogInfo(msg=f'[chain] 启动完成 {p} 进程已拉起')])))

    # ---- use_rviz 意图快照（必须在导航 include 执行前捕获）----
    # IncludeLaunchDescription 的 launch_arguments 会 SetLaunchConfiguration 写进共享
    # context 且不还原（launch 机制）：导航传 use_rviz:=false 会覆盖本 launch 同名参数。
    # 若在 Stage5 回调（晚约 60s 才触发）里再读 context.launch_configurations 只能拿到
    # false → RViz 永不启动。故用实体列表中第一个 OpaqueFunction 在导航 include 之前把
    # 用户意图快照进闭包，Stage5 以快照为准。
    rviz_launch = {'on': None}

    def _snapshot_rviz_use(context):
        rviz_launch['on'] = context.launch_configurations.get('use_rviz', 'true') != 'false'
        return []

    # ---- Stage5 RViz：等 mission_orchestrator 启动自检收尾(READY/FAILED)再拉起 ----
    # 目的：把 RViz 移出启动期关键路径——OCR/CUBE 加载 RKNN、Qwen LLM 加载时不再抢 CPU
    #       （arm 板软渲染很吃 CPU），避免拖慢/影响模块启动。
    # 语义（成功即起 + 失败兜底，便于现场排障）：自检 READY 立刻起；某模块失败自检超时
    #       FAILED(~62s) 也起，留地图/TF 画面看是哪块没起来；orchestrator 若异常未发信号，
    #       外层 timeout 80s 兜底仍起。use_rviz:=false 时不拉起 RViz（空转/无导航调试）。
    # 复用 navigation 的 rviz 配置（与导航 standalone 一致，含 map/TF/激光显示）。
    rviz_cfg = os.path.expanduser(
        '~/ros2_ws/src/xflz_eai_car1/navigation/car1_navigation/rviz/navigation.rviz')
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_cfg],
        output='screen',
    )
    startup_wait = ExecuteProcess(
        cmd=['bash', '-c',
             'timeout 80 bash -c "while ! timeout 1 ros2 topic echo --once '
             '/car1_brics_task/startup 2>/dev/null | grep -qE \'READY|FAILED\'; '
             'do sleep 0.5; done"; exit 0'],
        output='screen',
    )

    def _on_startup_done(event, context):
        if not rviz_launch['on']:
            return [LogInfo(msg='[chain] 自检收尾，use_rviz:=false 跳过 RViz')]
        return [LogInfo(msg='[chain] mission_orchestrator 自检收尾(READY/FAILED) → 启动 RViz'),
                rviz_node]

    chain += [
        RegisterEventHandler(OnProcessExit(
            target_action=startup_wait,
            on_exit=_on_startup_done)),
        OpaqueFunction(function=lambda _context: [startup_wait] if rviz_launch['on'] else []),
    ]

    return LaunchDescription(args + [
        OpaqueFunction(function=_snapshot_rviz_use),
        navigation_launch,
        OpaqueFunction(function=_pickup_spin_nodes),
    ] + chain)
