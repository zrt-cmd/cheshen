#!/usr/bin/env python3
"""BRICS-FS-57 完整任务编排主节点。

流程：
    IDLE -> INIT -> LEAVE_PARKING
    -> 循环 loops 次 { GOTO_PICKUP -> LOCATE_CUBE -> CLASSIFY_CUBE
                       -> TTS_CUBE -> GRASP_CUBE -> LIFT_CUBE -> SCAN_WAREHOUSES
                       -> GOTO_WAREHOUSE -> ALIGN_WAREHOUSE -> PLACE_CUBE }
    -> RETURN_PARKING -> PARKED -> IDLE

触发（service）：
    - 服务 /car1_brics_task/start (std_srvs/Trigger)（语音经 LLM 命中后调用）
停止/复位：/car1_brics_task/stop、/car1_brics_task/reset

用法：
    ros2 run car1_brics_task mission_orchestrator
"""
import enum
import time
import threading

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup, MutuallyExclusiveCallbackGroup
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from std_srvs.srv import Trigger
from car1_base_driver_msgs.srv import SetVelocitySource

from .mission_context import MissionContext
from .state_machine import (
    OUT_REDO,
    OUT_RUNNING,
    OUT_SUCCEEDED,
    StateMachine,
    StateSpec,
)
from .states.mission_states import MissionStates
from .skills.base_skill import MissionStopped
from .skills.nav_skill import NavSkill
from .skills.cube_skill import CubeClassifySkill, CubeLocateSkill
from .skills.warehouse_skill import WarehouseSkill
from .skills.arm_skill import ArmSkill
from .skills.tts_skill import TtsSkill
from .skills.velocity_control import VelocityControl
from .skills.warehouse_approach import WarehouseApproach
from .utils.yaml_loader import load_config


class State(enum.Enum):
    IDLE = 0
    INIT = 1
    LEAVE_PARKING = 2
    SCAN_WAREHOUSES = 3
    GOTO_PICKUP = 4
    LOCATE_CUBE = 5
    CLASSIFY_CUBE = 6
    TTS_CUBE = 7
    GRASP_CUBE = 8
    GOTO_WAREHOUSE = 9
    ALIGN_WAREHOUSE = 10
    PLACE_CUBE = 11
    RETURN_PARKING = 12
    PARKED = 13
    RETRY_STEP = 14
    LIFT_CUBE = 15
    SEARCH_PICKUP = 16
    VERIFY_PICKUP = 17
    DEFER_PICKUP = 18
    APPROACH_WAREHOUSE_SIGN = 19
    WAIT_ARM_STOW = 20


class MissionOrchestrator(Node):
    def __init__(self):
        super().__init__('mission_orchestrator')
        self._cbg = ReentrantCallbackGroup()
        # 不做阻塞式 graph 查询（会在 __init__ 主流程挂起构造，详见注释）：
        # 改为惰性定时器检查（见下），绝不阻塞 create_service/create_timer 等注册。

        # ---- 参数 ----
        # 注：rclpy 参数系统不支持 dict，嵌套配置（states 超时表等）从 mission.yaml
        # 文件直接读取；仅 auto_start/dry_run 保留为 ROS2 参数供 launch/命令行覆盖。
        self.declare_parameter('auto_start', False)
        self.declare_parameter('velocity_source_control', False)
        self.declare_parameter('dry_run', False)
        self.declare_parameter('nav_simulate', False)
        self.declare_parameter('cube_simulate', False)
        self.declare_parameter('cube_locate_backend', 'yolo')       # simulate|opencv|yolo
        self.declare_parameter('startup_check_delay', 2.0)          # 启动自检延迟(秒)
        self.declare_parameter('startup_check_timeout', 60.0)       # 自检探活超时(秒)；Nav2激活+语音链路(TTS/LLM慢加载)较慢，需较大窗口
        self.declare_parameter('llm_url', '')                       # LLM 服务 HTTP 地址(可选探活)
        self._auto_start = self.get_parameter('auto_start').value
        self._dry_run = self.get_parameter('dry_run').value
        self._nav_simulate = self.get_parameter('nav_simulate').value
        self._cube_simulate = self.get_parameter('cube_simulate').value
        self._cube_locate_backend = self.get_parameter('cube_locate_backend').value
        self._startup_check_delay = float(self.get_parameter('startup_check_delay').value)
        self._startup_check_timeout = float(self.get_parameter('startup_check_timeout').value)

        _mp = self._load_mission_params()
        self._loops = _mp.get('loops', 3)
        self._scan_order = list(_mp.get('warehouse_scan_order',
                                        ['warehouse_A', 'warehouse_B', 'warehouse_C']))
        self._grasp_offset = tuple(_mp.get('grasp_offset', [0.25, 0.0, 0.02, 3.14159]))
        self._place_offset = tuple(_mp.get('place_offset', [0.26, 0.0, 0.08, 3.14159]))
        self._states_cfg = _mp.get('states', {})
        self._waypoints_file = _mp.get('waypoints_file', 'waypoints.yaml')
        self._labels_file = _mp.get('labels_file', 'warehouse_labels.yaml')
        self._cube_labels_file = _mp.get('cube_labels_file', 'cube_labels.yaml')
        self._cube_locate_opencv = _mp.get('cube_locate_opencv', {})
        self._tts_topic = _mp.get('tts_topic', '/interaction/tts/speak')
        self._ocr_service = _mp.get('ocr_service', '/ocr_node/ocr')
        self._cube_locate_service = _mp.get('cube_locate_service', '/cube_detector/detect')
        self._cube_classify_service = _mp.get('cube_classify_service', '/cube_detector/detect')
        self._status_topic = _mp.get('status_topic', '/car1_brics_task/status')
        self._map_topic = _mp.get('warehouse_map_topic', '/brics/warehouse_map')
        self._nav_timeout = _mp.get('nav_timeout', 90.0)
        self._llm_url = self.get_parameter('llm_url').value

        # 标签配置（含 category_to_warehouse）
        labels_cfg = load_config(self._labels_file)
        self._cat2wh = labels_cfg.get('category_to_warehouse', {})

        # ---- MissionContext + skills ----
        self.ctx = MissionContext(dry_run=self._dry_run)
        managed_velocity = self.get_parameter('velocity_source_control').value
        if managed_velocity:
            self.ctx.velocity_control = VelocityControl(self)
        locate_config = dict(self._cube_locate_opencv)
        if managed_velocity:
            locate_config['cmd_vel_topic'] = '/brics/cmd_vel'
        self.ctx.nav = NavSkill(self, waypoints_file=self._waypoints_file,
                                nav_timeout=self._nav_timeout,
                                simulate=self._nav_simulate)
        self.ctx.cube_locate = CubeLocateSkill(self, service=self._cube_locate_service,
                                               backend=self._cube_locate_backend,
                                               **locate_config)
        self.ctx.cube_classify = CubeClassifySkill(self, service=self._cube_classify_service,
                                                   labels_file=self._cube_labels_file,
                                                   simulate=self._cube_simulate)
        # 仓库 OCR（建映射）。其余能力强制真实：导航、找方块
        # 定位、OCR 建映射均 `simulate=False`；仅 YOLO 分类随 cube_simulate 开关
        # （唯一允许模拟的能力）。非模拟能力拿不到真实结果一律 fail/running，不直接 succeeded。
        self.ctx.warehouse = WarehouseSkill(self, service=self._ocr_service,
                                            labels_file=self._labels_file,
                                            simulate=False, warehouse_names=self._scan_order)
        self.ctx.arm = ArmSkill(self, dry_run=self._dry_run)
        self.ctx.tts = TtsSkill(self, speak_topic=self._tts_topic)

        # ---- 状态机 ----
        self._states = MissionStates(
            self,
            grasp_offset=self._grasp_offset,
            place_offset=self._place_offset,
            category_to_warehouse=self._cat2wh,
            grasp_y_offset_m=float(_mp.get('grasp_y_offset_m', 0.0)),
            grasp_left_y_offset_m=_mp.get('grasp_left_y_offset_m'),
            grasp_right_y_offset_m=_mp.get('grasp_right_y_offset_m'),
            return_timeout=float(self._states_cfg.get('RETURN_PARKING', {})
                                 .get('timeout', self._nav_timeout)),
            search_timeout=float(_mp.get('pickup_search_timeout', 120.0)),
        )
        self.sm = StateMachine(log=self.get_logger().info)
        self.sm.set_abort_target(self._schedule_recovery)
        self._build_state_machine()
        self.sm.enter(State.IDLE, self.ctx)

        # ---- 话题 / 服务 ----
        self.status_pub = self.create_publisher(String, self._status_topic, 10)
        # 启动自检结果对外信号：自检线程收尾(成功 READY / 超时 FAILED)时发一次性话题，
        # 供 brics_mission.launch.py 轮询以决定何时拉起 RViz——把 RViz 移出启动期关键路径，
        # 避免其软渲染抢 CPU 拖慢 OCR/CUBE/LLM 等模型加载。话题名须与 launch 侧一致。
        self._startup_pub = self.create_publisher(String, '/car1_brics_task/startup', 10)
        stop_topic = '/brics/cmd_vel' if managed_velocity else '/cmd_vel'
        self._cmd_vel_pub = self.create_publisher(Twist, stop_topic, 10)
        self.ctx.warehouse_approach = WarehouseApproach(
            self, self._cmd_vel_pub, wall_distance=_mp.get('warehouse_wall_distance', 0.545))
        try:
            from car1_brics_msgs.msg import WarehouseMap
            self.warehouse_map_pub = self.create_publisher(WarehouseMap, self._map_topic, 10)
        except Exception as e:
            self.get_logger().warn(f'WarehouseMap 消息不可用（先 build car1_brics_msgs）: {e}')
            self.warehouse_map_pub = None
        try:
            from car1_brics_msgs.msg import MissionState
            self.mission_state_pub = self.create_publisher(
                MissionState, '/car1_brics_task/state', 10)
        except Exception as e:
            self.get_logger().warn(f'MissionState 消息不可用: {e}')
            self.mission_state_pub = None

        self.create_service(Trigger, '~/start', self._srv_start, callback_group=self._cbg)
        self.create_service(Trigger, '~/stop', self._srv_stop, callback_group=self._cbg)
        self.create_service(Trigger, '~/reset', self._srv_reset, callback_group=self._cbg)

        self.create_service(Trigger, '/pickup_upgrade/start', self._srv_start,
                            callback_group=self._cbg)
        self.create_service(Trigger, '/pickup_upgrade/stop', self._srv_stop,
                            callback_group=self._cbg)
        self.create_service(Trigger, '/pickup_upgrade/check', self._srv_upgrade_check,
                            callback_group=self._cbg)
        self._upgrade_status = self.create_publisher(
            String, '/pickup_upgrade/state',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

        # ---- tick 定时器 ----
        # tick 用 MutuallyExclusive group：保证同一时刻只有一个 _tick 在执行，
        # 状态机严格串行推进（配合 SingleThreadedExecutor，从根上杜绝并发 tick 竞态）。
        self._tick_group = MutuallyExclusiveCallbackGroup()
        self.create_timer(0.1, self._tick, callback_group=self._tick_group)
        # 单实例惰性检测：非阻塞定时器，多实例时每 5s 打一次告警（不退出、不阻塞）。
        self.create_timer(5.0, self._lazy_single_instance_check, callback_group=self._cbg)

        # ---- 启动自检（后台线程周期轮询）：探活核心模块直到就绪或超时 ----
        # 注：在后台线程跑。因为 handle_init 里的 nav.wait_until_ready() 会阻塞
        # SingleThreadedExecutor，若放定时器回调会因 executor 被占而永不触发。
        # 后台线程 + 轮询，绕开 executor 阻塞，也不影响状态机主循环。
        # 周期重查而非一次性快照：核心模块可能在首次探测后才就绪（错峰启动/
        # NPU 模型加载慢），避免把晚就绪的模块误判为启动失败。
        self._startup_report = None
        self._startup_ready = False
        self._startup_done = threading.Event()
        threading.Thread(
            target=self._startup_check_thread, daemon=True).start()

        self.get_logger().info(
            f'mission_orchestrator 就绪。dry_run={self._dry_run} auto_start={self._auto_start} '
            f'loops={self._loops}。启动: /{self.get_name()}/start (service)')

        if self._auto_start:
            self.get_logger().info('auto_start=true，自动开始任务')
            self.sm.enter(State.INIT, self.ctx)

    def _startup_check_thread(self):
        """后台线程：周期轮询探活核心模块，直到全部就绪或超时，输出诊断日志。

        结果存 self._startup_report + self._startup_ready，供 handle_init 门禁读取。
        周期重查避免"一次性快照"把晚就绪的模块误判为失败；线程不阻塞 executor 主循环。
        """
        import time as _t
        from .utils import readiness
        _t.sleep(self._startup_check_delay)
        deadline = _t.time() + self._startup_check_timeout
        results = None
        while rclpy.ok():
            try:
                results = readiness.check_everything(self, llm_url=self._llm_url)
                self._startup_report = results
                missing = [m for m in readiness.CORE_GATE
                           if m in results and not results[m][0]]
            except Exception as e:
                self.get_logger().error(f'[STARTUP] 自检失败: {e}')
                self._startup_report = None
                missing = list(readiness.CORE_GATE)
            if not missing:
                self._startup_ready = True
                readiness.print_startup_report(self, results)
                self._startup_pub.publish(String(data='READY'))
                self._startup_done.set()
                return
            if _t.time() >= deadline:
                self.get_logger().warn(f'[STARTUP] 模块尚未就绪，继续等待：{missing}')
                deadline = _t.time() + self._startup_check_timeout
            _t.sleep(1.0)

    def startup_complete(self) -> bool:
        """启动自检线程是否已结束（探活窗口已关闭）。"""
        return self._startup_done.is_set()

    def startup_ok(self) -> bool:
        """核心模块是否全部就绪（仅 startup_complete 后有意义）。"""
        return self._startup_ready

    def get_startup_report(self):
        """返回启动自检结果（{模块名: (就绪bool, 建议str)}），未跑/失败为 None。"""
        return getattr(self, '_startup_report', None)

    def _lazy_single_instance_check(self):
        """惰性检测同名节点数；>1 仅告警，绝不退出/阻塞启动。

        不做阻塞式 graph 查询的原因：`get_node_names_and_namespaces()` 在 __init__
        主流程、无 spin 的时机调用可能长时间不返回，导致 `__init__` 挂起，
        `/start` 等服务永远不注册（曾致 wake_word 报「启动 service 未就绪」）。
        多实例的强防护依赖 rmw 对同名 service 注册的拒绝告警（系统层面已有）。
        """
        try:
            pairs = self.get_node_names_and_namespaces()
            count = sum(1 for n, _ in pairs if n == self.get_name())
            if count > 1:
                self.get_logger().warn(
                    f'检测到 {count} 个同名节点 {self.get_name()}（多实例风险），'
                    f'状态机可能被多个 tick 源并发驱动。请用 brics/kill_all.sh 清理。')
        except Exception as e:
            self.get_logger().debug(f'单实例惰性检查失败（忽略）: {e}')


    @staticmethod
    def _load_mission_params() -> dict:
        """从 config/mission.yaml 读取任务参数（rclpy 不支持 dict 参数，故走文件）。"""
        data = load_config('mission.yaml')
        return data.get('mission_orchestrator', {}).get('ros__parameters', {})

    # ---------- 状态机装配 ----------

    def _build_state_machine(self):
        def spec(name):
            return StateSpec.from_dict(self._states_cfg.get(name, {}))

        self.sm.register(State.INIT, self._states.handle_init,
                         spec('INIT'), {OUT_SUCCEEDED: State.LEAVE_PARKING},
                         on_enter=self._prepare_pickups)
        self.sm.register(State.SCAN_WAREHOUSES, self._states.handle_scan_warehouses,
                         spec('SCAN_WAREHOUSES'), {OUT_SUCCEEDED: State.GOTO_WAREHOUSE},
                         on_enter=self._states.reset_warehouse_scan)
        self.sm.register(State.LEAVE_PARKING, self._states.handle_leave_parking,
                         spec('LEAVE_PARKING'), {OUT_SUCCEEDED: State.GOTO_PICKUP})
        self.sm.register(State.GOTO_PICKUP, self._states.handle_goto_pickup,
                         spec('GOTO_PICKUP'), {OUT_SUCCEEDED: State.LOCATE_CUBE})
        self.sm.register(State.LOCATE_CUBE, self._states.handle_locate_cube,
                         spec('LOCATE_CUBE'), {OUT_SUCCEEDED: State.CLASSIFY_CUBE,
                                               OUT_REDO: State.SEARCH_PICKUP},
                         on_enter=self._states.reset_locate)
        self.sm.register(State.SEARCH_PICKUP, self._states.handle_search_pickup,
                         spec('SEARCH_PICKUP'), {OUT_SUCCEEDED: State.VERIFY_PICKUP,
                                                 OUT_REDO: State.DEFER_PICKUP})
        self.sm.register(State.VERIFY_PICKUP, self._states.handle_verify_pickup,
                         spec('VERIFY_PICKUP'), {OUT_SUCCEEDED: State.CLASSIFY_CUBE,
                                                 OUT_REDO: State.SEARCH_PICKUP})
        self.sm.register(State.DEFER_PICKUP, self._states.handle_defer_pickup,
                         spec('DEFER_PICKUP'), {OUT_SUCCEEDED: self._retry_later})
        self.sm.register(State.WAIT_ARM_STOW, self._states.handle_recover_stow,
                         StateSpec(), {OUT_SUCCEEDED: self._retry_later})
        self.sm.register(State.CLASSIFY_CUBE, self._states.handle_classify_cube,
                         spec('CLASSIFY_CUBE'), {OUT_SUCCEEDED: State.TTS_CUBE,
                                                 OUT_REDO: self._retry_localization},
                         on_enter=self._reset_current_cube)
        self.sm.register(State.TTS_CUBE, self._states.handle_tts_cube,
                         spec('TTS_CUBE'), {OUT_SUCCEEDED: State.GRASP_CUBE})
        self.sm.register(State.GRASP_CUBE, self._states.handle_grasp_cube,
                         spec('GRASP_CUBE'), {OUT_SUCCEEDED: State.LIFT_CUBE,
                                              OUT_REDO: self._retry_localization},
                         on_enter=self._prepare_grasp)
        self.sm.register(State.LIFT_CUBE, self._states.handle_lift_cube,
                         spec('LIFT_CUBE'), {OUT_SUCCEEDED: self._next_after_lift,
                                             OUT_REDO: self._retry_localization})
        self.sm.register(State.GOTO_WAREHOUSE, self._states.handle_goto_warehouse,
                         spec('GOTO_WAREHOUSE'), {OUT_SUCCEEDED: State.APPROACH_WAREHOUSE_SIGN})
        self.sm.register(State.APPROACH_WAREHOUSE_SIGN, self._states.handle_approach_warehouse_sign,
                         spec('APPROACH_WAREHOUSE_SIGN'), {OUT_SUCCEEDED: State.ALIGN_WAREHOUSE},
                         on_enter=self._states.reset_warehouse_alignment)
        self.sm.register(State.ALIGN_WAREHOUSE, self._states.handle_align_warehouse,
                         spec('ALIGN_WAREHOUSE'), {OUT_SUCCEEDED: State.PLACE_CUBE},
                         on_enter=self._states.reset_align)
        self.sm.register(State.PLACE_CUBE, self._states.handle_place_cube,
                         spec('PLACE_CUBE'), {OUT_SUCCEEDED: self._next_after_place})
        self.sm.register(State.RETURN_PARKING, self._states.handle_return_parking,
                         spec('RETURN_PARKING'), {OUT_SUCCEEDED: State.PARKED})
        self.sm.register(State.PARKED, self._states.handle_parked,
                         spec('PARKED'), {OUT_SUCCEEDED: State.IDLE})
        self.sm.register(State.RETRY_STEP, self._handle_retry_step, StateSpec(),
                         {OUT_SUCCEEDED: self._resume_step})

    @staticmethod
    def _prepare_grasp(ctx):
        ctx.grasp_feedback_pending = False
        ctx.lift_step = 0
        if ctx.arm is not None:
            ctx.arm.grasp_closure_sent = False

    def _prepare_pickups(self, ctx):
        if ctx.pending_pickups is None:
            ctx.pending_pickups = list(range(1, self._loops))

    def _retry_later(self, ctx):
        idx = ctx.cube_idx
        if idx in ctx.deferred_pickups:
            ctx.missed_pickups[idx] = ctx.last_error
            self.get_logger().warn(f'[RETRY_PICKUP] pickup_{idx + 1} 回访仍未完成：{ctx.last_error}')
        else:
            ctx.deferred_pickups.add(idx)
            ctx.pending_pickups.append(idx)
            self.get_logger().warn(f'[RETRY_PICKUP] pickup_{idx + 1} 排队回访一次：{ctx.last_error}')
        return self._next_after_place(ctx)

    def _retry_localization(self, ctx):
        ctx.pickup_retries += 1
        ctx.pickup_search = None
        if ctx.pickup_retries >= 3:
            return State.DEFER_PICKUP
        return State.LOCATE_CUBE

    def _schedule_recovery(self, ctx):
        """Cancel the previous motion, keep mission progress, and retry a usable state."""
        state = self.sm.state
        if state is State.RETRY_STEP:
            state = ctx.retry_state or State.INIT
        detail = ctx.last_error or 'step did not complete'
        self._stop_actions(ctx)
        if state is State.SEARCH_PICKUP and ctx.pickup_search is not None:
            sweep = ctx.pickup_search.sweep
            if sweep is not None:
                sweep.after_cancel()
        retry = state
        if state is State.GRASP_CUBE and getattr(ctx.arm, 'grasp_closure_sent', False):
            ctx.grasp_feedback_pending = True
            retry = State.LIFT_CUBE
        elif state in (State.CLASSIFY_CUBE, State.GRASP_CUBE):
            retry = self._retry_localization(ctx)
        elif state is State.DEFER_PICKUP:
            retry = State.WAIT_ARM_STOW
        elif state is State.LOCATE_CUBE:
            if 'unavailable' in detail:
                retry = self._retry_localization(ctx)
            else:
                ctx.pickup_search = None
                retry = State.SEARCH_PICKUP
        elif state in (State.LEAVE_PARKING, State.GOTO_PICKUP,
                       State.SEARCH_PICKUP, State.VERIFY_PICKUP):
            ctx.pickup_retries += 1
            if ctx.pickup_retries >= 3:
                retry = State.DEFER_PICKUP
        elif state is State.PARKED:
            retry = State.RETURN_PARKING
        elif state is State.GOTO_WAREHOUSE and not ctx.target_warehouse:
            retry = State.SCAN_WAREHOUSES
        elif state is State.APPROACH_WAREHOUSE_SIGN:
            ctx.warehouse_sign_retries += 1
            if ctx.warehouse_alignment is None and ctx.warehouse_sign_retries >= 2:
                retry = State.ALIGN_WAREHOUSE
        elif state is State.ALIGN_WAREHOUSE:
            retry = State.APPROACH_WAREHOUSE_SIGN

        ctx.retry_state = retry
        ctx.retry_after = time.monotonic() + 1.0
        ctx.last_error = detail
        self.get_logger().warn(f'[RETRY] {state.name}：{detail}，继续 {retry.name}')
        return State.RETRY_STEP

    def _handle_retry_step(self, ctx):
        if ctx.nav.is_active():
            ctx.nav.recover_cancel()
            return OUT_RUNNING
        if time.monotonic() < ctx.retry_after:
            return OUT_RUNNING
        return OUT_SUCCEEDED

    @staticmethod
    def _resume_step(ctx):
        state = ctx.retry_state
        ctx.retry_state = None
        return state

    def _next_after_lift(self, ctx):
        if ctx.warehouse.mapping_complete(ctx):
            return State.GOTO_WAREHOUSE
        return State.SCAN_WAREHOUSES

    def _next_after_place(self, ctx):
        if not ctx.pending_pickups:
            return State.RETURN_PARKING
        ctx.cube_idx = ctx.pending_pickups.pop(0)
        ctx.pickup_arrived = False
        ctx.pickup_search = None
        ctx.pickup_retries = 0
        ctx.warehouse_sign_retries = 0
        ctx.verified_pickup = None
        ctx._grasp_empty_retries = 0
        self.get_logger().info(f'--- 取物点 {ctx.cube_idx + 1}/{self._loops} ---')
        return State.GOTO_PICKUP

    def _reset_current_cube(self, ctx):
        """每次进入分类前丢弃上一块识别结果，避免识别失败时误播旧类别。"""
        ctx.reset_current_cube()
        if getattr(ctx.cube_classify, 'reset_sampling', None):
            ctx.cube_classify.reset_sampling()
        self.get_logger().info(
            f'[CLASSIFY_CUBE] 第{ctx.cube_idx + 1}块上下文已重置')

    # ---------- 触发 / 复位 ----------

    def _srv_upgrade_check(self, _req, res):
        state = self.sm.state.name
        res.success = self.startup_ok() and state == 'IDLE'
        res.message = state
        if not self.startup_ok():
            report = self.get_startup_report() or {}
            missing = [name for name, (ready, _) in report.items() if not ready]
            res.message += '，等待就绪' + ('：' + ', '.join(missing) if missing else '')
        return res

    def _srv_start(self, req, res):
        if getattr(self, '_tick_in_progress', False):
            res.success = False
            res.message = 'previous tick is still finishing'
            return res
        if self.sm.state is None or self.sm.state is State.IDLE:
            if self.ctx.nav.is_active():
                res.success = False
                res.message = 'waiting for previous navigation to finish'
                return res
            try:
                self.ctx.nav.reload_waypoints()
            except (ValueError, OSError) as exc:
                res.success = False
                res.message = f'读取航点失败：{exc}'
                return res
            self.ctx.reset_mission()
            self.sm.enter(State.INIT, self.ctx)
            res.success = True
            res.message = 'mission started'
        else:
            res.success = False
            res.message = f'already running in {self.sm.state.name}'
        return res

    def _stop_actions(self, ctx):
        """Lock the chassis, cancel navigation, and zero the velocity command."""
        if ctx.velocity_control is not None:
            try:
                ctx.velocity_control.select(SetVelocitySource.Request.STOP)
            except Exception as exc:
                self.get_logger().error(f'停止底盘速度源失败: {exc}')
        try:
            if ctx.nav is not None:
                ctx.nav.cancel_async()
        except Exception as exc:
            self.get_logger().error(f'取消导航失败: {exc}')
        finally:
            try:
                self._cmd_vel_pub.publish(Twist())
            except Exception as exc:
                self.get_logger().warn(f'发送零速度失败，底盘看门狗继续生效: {exc}')

    def _srv_stop(self, req, res):
        self._stop_actions(self.ctx)
        self.sm.reset(self.ctx, to_state=State.IDLE)
        self.ctx.reset_mission()
        res.success = True
        res.message = 'mission stop requested'
        return res

    def _srv_reset(self, req, res):
        self._stop_actions(self.ctx)
        self.ctx.reset_mission()
        self.sm.reset(self.ctx, to_state=State.IDLE)
        res.success = True
        res.message = 'mission reset'
        return res

    @property
    def mission_interrupted(self):
        return getattr(self, '_tick_in_progress', False) and self.sm.state is State.IDLE

    # ---------- tick ----------

    def _prepare_velocity_source(self):
        control = self.ctx.velocity_control
        if control is None:
            return True
        state = self.sm.state
        modes = SetVelocitySource.Request
        if state in (State.LEAVE_PARKING, State.GOTO_PICKUP, State.SCAN_WAREHOUSES,
                     State.SEARCH_PICKUP, State.GOTO_WAREHOUSE,
                     State.APPROACH_WAREHOUSE_SIGN, State.RETURN_PARKING):
            source = modes.NAVIGATION
        elif state in (State.LOCATE_CUBE, State.VERIFY_PICKUP, State.CLASSIFY_CUBE,
                       State.ALIGN_WAREHOUSE):
            if self.ctx.nav.is_active():
                self.ctx.last_error = 'previous navigation still active during visual handoff'
                self._enter_recovery()
                return False
            source = modes.VISION
        else:
            source = modes.STOP

        result = control.select(source)
        if result.success:
            return True
        if result.message != 'running' and state not in (State.IDLE, State.RETRY_STEP):
            self.ctx.last_error = f'{state.name}: {result.message}'
            self.get_logger().error(self.ctx.last_error)
            self._enter_recovery()
        return False

    def _tick(self):
        if self.sm.state is None or getattr(self, '_tick_in_progress', False):
            return
        self._tick_in_progress = True
        try:
            if self._prepare_velocity_source():
                if self.sm.state is State.IDLE and self.ctx.nav.is_active():
                    self.ctx.nav.recover_cancel()
                else:
                    self.sm.tick(self.ctx)
        except MissionStopped:
            pass
        except Exception as e:
            self.ctx.last_error = f'{self.sm.state.name}: {e}'
            self.get_logger().error(f'tick 异常: {e}')
            import traceback
            traceback.print_exc()
            self._enter_recovery()
        finally:
            self._tick_in_progress = False
        try:
            self._publish_status()
        except Exception as exc:
            self.get_logger().warn(f'发布任务状态失败，下个周期重试: {exc}')

    def _enter_recovery(self):
        if self.sm.state is not State.IDLE:
            self.sm.enter(self._schedule_recovery(self.ctx), self.ctx)

    def _publish_status(self):
        if self.sm.state is None:
            return
        msg = String()
        msg.data = self.sm.state.name
        self.status_pub.publish(msg)
        self._upgrade_status.publish(msg)

        if self.mission_state_pub is not None:
            try:
                from car1_brics_msgs.msg import MissionState
                ms = MissionState()
                ms.state = self.sm.state.name
                ms.cube_idx = self.ctx.cube_idx + 1
                ms.last_error = self.ctx.last_error
                ms.running = self.sm.state is not State.IDLE
                ms.stamp = self.get_clock().now().to_msg()
                self.mission_state_pub.publish(ms)
            except Exception:
                pass


def main(args=None):
    rclpy.init(args=args)
    node = MissionOrchestrator()
    # 状态机必须严格串行推进：用 SingleThreadedExecutor，严禁多线程并发 drive _tick
    # （此前 MultiThreadedExecutor + ReentrantCallbackGroup 会让 0.1s tick 被多线程重入，
    #   同一状态机被并发 sm.tick() 驱动 → 状态乱跳/不等待/初始化多次。所有异步等待
    #   靠 wait_future / service future 在 spin 内推进，不依赖多线程）。
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        while rclpy.ok():
            try:
                executor.spin_once(timeout_sec=1.0)
            except (KeyboardInterrupt, ExternalShutdownException):
                break
            except Exception as exc:
                node.get_logger().error(f'ROS 回调出错，保留任务进程并重试: {exc}')
                node.ctx.last_error = str(exc)
                try:
                    node._enter_recovery()
                except Exception as recovery_error:
                    node.get_logger().error(f'恢复回调出错，下个周期重试: {recovery_error}')
                time.sleep(.25)
    finally:
        try:
            node._stop_actions(node.ctx)
        except Exception:
            pass
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
