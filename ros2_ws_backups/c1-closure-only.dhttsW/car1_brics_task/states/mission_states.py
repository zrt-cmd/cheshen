"""比赛任务状态 handler。

每个 handler 签名: fn(ctx) -> outcome
outcome ∈ {OUT_RUNNING, OUT_SUCCEEDED, OUT_RETRY, OUT_ABORTED}（来自 state_machine）。

约定：
- 异步 skill 返回 SkillResult(False, 'running') 时 -> OUT_RUNNING（下 tick 继续）
- skill 明确失败 -> OUT_RETRY（状态机重试，耗尽转 abort）
"""
import math
import time

from car1_base_driver_msgs.srv import SetVelocitySource

from ..skills.base_skill import check_mission_stop
from ..state_machine import OUT_ABORTED, OUT_REDO, OUT_RETRY, OUT_RUNNING, OUT_SUCCEEDED
from ..utils.search_geometry import compute_sweep_plan
from ..utils.yaml_loader import load_config

_SEARCH_CFG_FILE = 'locate_search.yaml'   # LOCATE 搜索框架配置（单一真相源）


class MissionStates:
    _MIN_GRASP_HEIGHT = 0.015
    _MAX_GRASP_HEIGHT = 0.10
    _GRASP_BELOW_TOP_M = .018
    _MIN_GRASP_TCP_HEIGHT_M = .003

    def __init__(self, node, scan_order=None, grasp_offset=None, place_offset=None,
                 category_to_warehouse=None, return_timeout=90.0):
        self._node = node
        self._scan_order = scan_order or ['warehouse_A', 'warehouse_B', 'warehouse_C']
        self._grasp_offset = grasp_offset or (0.25, 0.0, 0.02, 3.14159)
        self._place_offset = place_offset or (0.26, 0.0, 0.08, 3.14159)
        self._cat2wh = category_to_warehouse or {}
        self._return_timeout = float(return_timeout)

    # ---------- 启动 / 离开 ----------

    def handle_init(self, ctx):
        """加载/等待能力就绪：导航就绪 + 机械臂摆默认姿态 navigation。

        机械臂默认姿态 = config/arm_poses.yaml 的 navigation（导航行驶收起），
        不再用外部 go_home 归零（arm_pose 配置统一管理姿态）。

        启动门禁：核心模块（NAV/CAMERA/OCR/CUBE）未就绪时先等待一小段时间
        兼容错峰启动，超过 _READY_WAIT_TICKS 仍缺则 OUT_ABORTED 转 FAILED，
        并把未就绪模块 + 排查建议写进 ctx.last_error，避免在缺失服务上无限重试。
        """
        # ---- 启动就绪门禁（仅 dry_run 空转时跳过）----
        # 自检由后台线程周期轮询（mission_orchestrator._startup_check_thread），
        # 窗口 = startup_check_timeout（默认 60s，覆盖语音链路慢加载），晚就绪不误判。
        # 启动成功 = CORE_GATE 全部就绪 = 核心5模块 + 语音链路(KWS/ASR/TTS/LLM)。
        if not ctx.dry_run:
            sc = getattr(self._node, 'startup_complete', None)
            if sc is not None and not sc():
                return OUT_RUNNING  # 自检探活窗口未关闭，等下 tick
            if sc is not None and not self._node.startup_ok():
                report = self._node.get_startup_report() or {}
                from ..utils import readiness
                missing = [m for m in readiness.CORE_GATE
                           if m in report and not report[m][0]]
                helps = '; '.join(f'{m}: {report[m][1]}' for m in missing)
                ctx.last_error = f'启动失败，模块未就绪: {", ".join(missing)}。排查建议: {helps}'
                self._node.get_logger().error(
                    f'[INIT] {ctx.last_error} → 转 FAILED')
                return OUT_ABORTED

        if ctx.nav is None:
            ctx.last_error = 'INIT: navigation unavailable'
            return OUT_ABORTED
        if not ctx.nav.is_server_ready():
            return OUT_RUNNING
        return self._arm_pose(ctx, 'navigation')

    def _arm_pose(self, ctx, pose, *, pan_deg=0.0):
        """Send a preset and confirm it before the following stage uses it."""
        if ctx.dry_run:
            return OUT_SUCCEEDED
        if ctx.arm is None:
            ctx.last_error = f'{pose}: arm unavailable'
            return OUT_ABORTED
        offset = {'pan_deg': pan_deg} if pan_deg else {}
        res = ctx.arm.set_pose(pose, **offset)
        if not res.success:
            ctx.last_error = f'{pose}: {res.message}'
            return OUT_ABORTED
        if not ctx.arm.wait_pose_done(pose, require_feedback=True, **offset):
            ctx.last_error = f'{pose}: arm pose unconfirmed'
            return OUT_ABORTED
        return OUT_SUCCEEDED

    def _navigate(self, ctx, waypoint):
        check_mission_stop(self._node)
        res = ctx.nav.go_to(waypoint)
        if res.success:
            return OUT_SUCCEEDED
        if res.message == 'running':
            return OUT_RUNNING
        ctx.last_error = f'{waypoint}: {res.message}'
        return OUT_ABORTED

    def handle_leave_parking(self, ctx):
        """Advance to the first pickup with the arm still stowed from INIT."""
        result = self._navigate(ctx, 'pickup_1')
        ctx.pickup_arrived = result == OUT_SUCCEEDED
        return result

    # ---------- 仓库扫描 ----------

    _SCAN_MAX_RETRIES = 3
    _SCAN_SETTLE_S = 0.6

    def reset_warehouse_scan(self, ctx):
        ctx.warehouse_map.clear()
        ctx.warehouse_scan_arrived = False
        ctx.warehouse_scan_next = 0.0
        ctx.scan_index = 0

    def handle_scan_warehouses(self, ctx):
        """Navigate to the observation point and read all signs while stopped."""
        if not ctx.warehouse_scan_arrived:
            outcome = self._navigate(ctx, 'warehouse_scan')
            if outcome != OUT_SUCCEEDED:
                return outcome
            ctx.warehouse_scan_arrived = True
            ctx.warehouse_scan_next = time.monotonic() + self._SCAN_SETTLE_S
            return OUT_RUNNING

        if time.monotonic() < ctx.warehouse_scan_next:
            return OUT_RUNNING
        ctx.scan_index += 1
        self._node.get_logger().info(
            f'[SCAN_WAREHOUSES] 近距离 OCR 第 {ctx.scan_index}/{self._SCAN_MAX_RETRIES} 次')
        ctx.warehouse.build_map_from_left_to_right(ctx)
        self._publish_warehouse_map(ctx)
        if ctx.warehouse.mapping_complete(ctx):
            ctx.last_error = ''
            self._node.get_logger().info(
                f'[SCAN_WAREHOUSES] 映射完成: {ctx.warehouse_map}')
            return OUT_SUCCEEDED
        if ctx.scan_index >= self._SCAN_MAX_RETRIES:
            ctx.last_error = 'warehouse_scan: OCR did not identify all three signs'
            return OUT_ABORTED
        ctx.warehouse_scan_next = time.monotonic() + self._SCAN_SETTLE_S
        return OUT_RUNNING

    def _publish_warehouse_map(self, ctx):
        try:
            from car1_brics_msgs.msg import WarehouseMap
            msg = WarehouseMap()
            msg.warehouse_ids = [ctx.warehouse_map[l] for l in self._wh_canonicals(ctx)]
            msg.categories = self._wh_canonicals(ctx)
            msg.valid = ctx.warehouse.mapping_complete(ctx)
            self._node.warehouse_map_pub.publish(msg)
        except Exception as e:
            self._node.get_logger().warn(f'[SCAN_WAREHOUSES] publish map failed: {e}')

    def _wh_canonicals(self, ctx):
        return [c for c in ctx.warehouse_map.keys()]

    # ---------- 抓取循环 ----------

    def handle_goto_pickup(self, ctx):
        """Reuse the first arrival and settle the arm before detecting a cube."""
        name = f'pickup_{ctx.cube_idx + 1}'
        if not ctx.pickup_arrived:
            outcome = self._navigate(ctx, name)
            if outcome != OUT_SUCCEEDED:
                return outcome
            ctx.pickup_arrived = True

        ctx.last_error = ''
        ctx._classify_redos = 0
        return self._arm_pose(ctx, 'located_item')

    _EDGE_PAN_STEP_DEG = 12.0
    _EDGE_PAN_LIMIT_DEG = 24.0
    _EDGE_PAN_ATTEMPTS = 2

    _SETTLE_S = 0.10     # 停稳静置，确保检测时车完全静止
    _CMD_PERIOD_S = 0.05 # 移动期间重发 cmd_vel 周期(20Hz)：连续喂命令，防 0.5s 看门狗掐停

    # 径向逼近/后退（臂可达判据：臂够得着就直接抓，够不着才让底盘沿径向小步直行缩短 radial）
    _RADIAL_SPEED = 0.1    # 直行速度 m/s（用户暂定值；可靠区间待现场标定）
    _RADIAL_STEP_M = 0.05  # 每次逼近/后退的距离(m) → dur≈0.5s @0.1m/s

    # LOCATE 搜索：档位(横向 arm_joint1 × 纵向 arm_joint4)由 compute_sweep_plan 据 locate_search.yaml
    # 离线 FK 动态算；搜不到 → 后退兜底（量 = backup_m 理论量；为 0 时退 drive_step_m 一格）。
    _SEARCH_BACKUP_MAX = 3   # 全档扫完仍无 → 最多后退重扫轮数
    # 逼近中丢失目标 → 反向退回上一"看得到"位置：最多反向 N 次，再丢转整段搜索
    _REVERSE_MAX = 2

    def _drive_step(self, skill, cmd, dur):
        """执行一条短脉冲：dur 期间以 20Hz 持续重发 cmd，结束后发 stop + 静置。

        必须持续重发（不能只发一次）——odom_publisher 有 0.5s 看门狗，单发命令
        会被掐停，车实际转不到 dur 时长。发完 stop 后静置，确保停稳再检测。
        """
        import time as _t
        if dur <= 0 or cmd is None:
            skill.publish_cmd(skill.stop_cmd())
            _t.sleep(self._SETTLE_S)
            return
        end = _t.monotonic() + dur
        try:
            while _t.monotonic() < end:
                check_mission_stop(self._node)
                skill.publish_cmd(cmd)
                executor = getattr(self._node, 'executor', None)
                if executor is None:
                    _t.sleep(self._CMD_PERIOD_S)
                else:
                    # Process stop requests and sensor feedback without raising cmd rate.
                    remaining = self._CMD_PERIOD_S
                    deadline = _t.monotonic() + remaining
                    while remaining > 0:
                        executor.spin_once(timeout_sec=remaining)
                        check_mission_stop(self._node)
                        remaining = deadline - _t.monotonic()
        finally:
            skill.publish_cmd(skill.stop_cmd())
        _t.sleep(self._SETTLE_S)

    def _grasp_tcp_height(self, top_height):
        return max(self._MIN_GRASP_TCP_HEIGHT_M, top_height - self._GRASP_BELOW_TOP_M)

    def _arm_reach_pitch(self, ctx, forward, lateral, height):
        """用真 IK 判断当前 (forward,lateral,height) 臂能否抓到：能→返回可抓 pitch；不能→None。

        用检测高度判定可达性。无臂/dry_run 时由调用方使用距离判据。
        """
        if ctx.arm is None or ctx.dry_run or not hasattr(ctx.arm, 'grasp_pitch'):
            return None
        try:
            return ctx.arm.grasp_pitch(forward, lateral, self._grasp_tcp_height(height),
                                       require_approach=True)
        except Exception as e:
            self._node.get_logger().warn(f'[LOCATE_CUBE] IK 可达探针异常: {e}')
            return None

    def reset_locate(self, ctx):
        """每次进入 LOCATE 重置搜索/逼近状态（on_enter 调）。

        据 locate_search.yaml 用离线 FK 算搜索档位序列与后退量，存 ctx：
          _search_combos: [(j1偏移°, j4偏移°), ...]（(0,0) 观察位已由进入时试过，故不含）
          _search_backup_m: 后退理论量（可能 0）
        """
        ctx.cube_locate.reset_sampling()
        ctx.cube_pose = None
        ctx._tried_wide_view = False
        ctx._pickup_view = 'located_item'
        ctx._pickup_pan_deg = 0.0
        ctx._edge_pan_attempts = 0
        ctx._locate_phase = 'normal'      # normal | search
        ctx._search_combos = []
        ctx._search_i = 0
        ctx._search_backups = 0
        ctx._search_backup_m = 0.0
        ctx._approach_fwd = 0             # 已连续前向逼近步数（丢失时据此反向退回）
        ctx._reverse_left = self._REVERSE_MAX
        try:
            cfg = load_config(_SEARCH_CFG_FILE)
            plan = compute_sweep_plan(cfg)
            lateral = plan.get('lateral_sweeps_deg', [0.0])
            tilt = plan.get('tilt_sweeps_deg', [0.0])
            combos = [(j1, 0.0) for j1 in lateral if abs(j1) > 1e-6] + \
                     [(0.0, j4) for j4 in tilt if abs(j4) > 1e-6]
            ctx._search_combos = combos
            ctx._search_backup_m = float(plan.get('backup_m', 0.0))
            self._node.get_logger().info(
                f'[LOCATE_CUBE] 搜索档位(j1横向×j4纵向)={combos} '
                f'backup={ctx._search_backup_m:.3f}m 工作带x={plan.get("x_range")}')
        except Exception as e:
            self._node.get_logger().warn(f'[LOCATE_CUBE] 计算搜索档位失败，无档仅后退兜底: {e}')

    def handle_locate_cube(self, ctx):
        """找方块 + 粗定位。到点没看到→搜索（底盘±10cm×臂±15°扫视角）；看到→臂够得着直接抓，
        够不着→径向小步逼近；逼近中丢目标→反向退回上一"看得到"位置，再丢→整段搜索。
        """
        if getattr(ctx.cube_locate, '_simulate', False):
            self._node.get_logger().warn(
                f'[LOCATE_CUBE] ★cube_locate 处于 simulate 假数据模式（自训模型未接入）')
        res = ctx.cube_locate.detect()
        det = res.data if res.success else None
        if det is not None:
            return self._locate_on_seen(ctx, det)
        if getattr(res, 'message', '') == 'running':
            # yolo 异步等结果期间：车保持静止，不算丢失
            ctx.cube_locate.publish_cmd(ctx.cube_locate.stop_cmd())
            return OUT_RUNNING
        # 无有效检测：搜索中→推进到下一站；主流程→逼近中丢失则反向退回，否则进入搜索
        if ctx._locate_phase == 'search':
            return self._locate_search_tick(ctx)
        return self._locate_on_missing(ctx)

    def _locate_on_seen(self, ctx, det):
        """看到目标：清逼近/丢失态，回主流程（臂可达→停手抓；不可达→rot 居中或径向逼近）。"""
        ctx._locate_phase = 'normal'
        ctx._approach_fwd = 0
        ctx._reverse_left = self._REVERSE_MAX

        forward = float(det.get('forward', det.get('z', 0.0)))
        lateral = float(det.get('lateral', det.get('x', 0.0)))
        height = float(det.get('height', det.get('y', 0.0)))
        if det.get('clipped'):
            if det.get('clipped_x') and not ctx.dry_run:
                return self._pan_to_clipped_cube(ctx, det['clipped_x'])
            return self._locate_on_missing(ctx)

        reach_pitch = self._arm_reach_pitch(ctx, forward, lateral, height)
        if reach_pitch is not None:
            ctx.cube_locate.publish_cmd(ctx.cube_locate.stop_cmd())
            ctx.cube_pose = (forward, lateral, height)
            ctx._locate_settle_until = time.time() + 0.5
            self._node.get_logger().info(
                f'[LOCATE_CUBE] 第{ctx.cube_idx+1}块到位: {ctx.cube_pose} '
                f'(dist={forward:.3f} lateral={lateral:.3f} height={height:.3f} '
                f'pitch={math.degrees(reach_pitch):.0f}° 可抓)')
            return OUT_SUCCEEDED

        plan = ctx.cube_locate.plan_step(det, pan_deg=getattr(ctx, '_pickup_pan_deg', 0.0))
        mode = plan.get('mode', 'done')
        px = plan.get('px_offset')
        px_s = f'{px:+.0f}px' if px is not None else 'px=--'
        # 无臂（dry_run/无 IK）：回退旧的 0.285 带判据
        if mode == 'done' and (ctx.arm is None or ctx.dry_run):
            ctx.cube_locate.publish_cmd(ctx.cube_locate.stop_cmd())
            ctx.cube_pose = (forward, lateral, height)
            ctx._locate_settle_until = time.time() + 0.5
            self._node.get_logger().info(
                f'[LOCATE_CUBE] 第{ctx.cube_idx+1}块到位(dry): {ctx.cube_pose}')
            return OUT_SUCCEEDED
        # 已在 0.285 带内仍不可达 → 太近，后退一步
        if mode == 'done':
            self._node.get_logger().warn(
                f'[LOCATE_CUBE] 带内({forward:.3f})仍不可达，后退一步修正')
            self._drive_chassis(ctx, -self._RADIAL_STEP_M)
            ctx.cube_locate.reset_sampling()
            return OUT_RUNNING

        self._node.get_logger().info(
            f'[LOCATE_CUBE] 第{ctx.cube_idx+1}块 目标偏移: '
            f'横向={lateral:+.3f}m 前方={forward:.3f}m 高度={height:.3f}m {px_s} '
            f'→ {mode}步进({plan.get("info", "")})')
        if mode == 'rot':
            return self._turn_to_cube(ctx, plan)
        ctx._approach_fwd += 1
        self._drive_step(ctx.cube_locate, plan['cmd'], plan['dur'])
        ctx.cube_locate.reset_sampling()
        return OUT_RUNNING

    def _pan_to_clipped_cube(self, ctx, side):
        """Recover a complete top-face view while keeping the base stopped."""
        ctx.cube_locate.publish_cmd(ctx.cube_locate.stop_cmd())
        target = ctx._pickup_pan_deg - side * self._EDGE_PAN_STEP_DEG
        if (ctx._edge_pan_attempts >= self._EDGE_PAN_ATTEMPTS
                or abs(target) > self._EDGE_PAN_LIMIT_DEG):
            ctx.last_error = 'LOCATE_CUBE: cube top still clipped after arm sweep'
            return OUT_ABORTED
        self._node.get_logger().info(
            f'[LOCATE_CUBE] 方块贴画面边缘，底盘保持停止，机械臂摆至 {target:+.0f}° 补拍')
        outcome = self._arm_pose(ctx, ctx._pickup_view, pan_deg=target)
        if outcome != OUT_SUCCEEDED:
            return outcome
        ctx._pickup_pan_deg = target
        ctx._edge_pan_attempts += 1
        ctx.cube_locate.reset_sampling()
        return OUT_RUNNING

    def _turn_to_cube(self, ctx, plan):
        result = ctx.cube_locate.turn_step(plan['cmd'], plan['turn_rad'])
        if not result.success:
            ctx.last_error = f'LOCATE_CUBE: {result.message}'
            return OUT_ABORTED
        time.sleep(self._SETTLE_S)
        ctx.cube_locate.reset_sampling()
        return OUT_RUNNING

    def _locate_on_missing(self, ctx):
        """主流程 detect 无结果：若在逼近中 → 反向退回一步（回到上一"看得到"位置附近）；否则进搜索。"""
        if ctx._approach_fwd > 0 and ctx._reverse_left > 0:
            ctx._reverse_left -= 1
            ctx._approach_fwd = 0
            self._node.get_logger().warn(
                f'[LOCATE_CUBE] 逼近中丢失目标，反向退回 {self._RADIAL_STEP_M*100:.0f}cm')
            self._drive_chassis(ctx, -self._RADIAL_STEP_M)
            ctx.cube_locate.reset_sampling()
            return OUT_RUNNING
        # 无逼近历史/反向耗尽 → 进入搜索（档位由 reset_locate 的 compute_sweep_plan 动态算出）
        ctx._locate_phase = 'search'
        ctx._search_i = 0
        combos = ctx._search_combos or []
        n_combos = len(combos)
        self._node.get_logger().warn(
            f'[LOCATE_CUBE] 看不到目标，进入搜索：{n_combos} 个臂档 + 后退兜底'
            f'（backup={ctx._search_backup_m:.3f}m）')
        return self._locate_search_tick(ctx)

    def _locate_search_tick(self, ctx):
        """搜索中：当前视角 detect 已失败 → 摆到下一组合档位（阻塞等稳定），下 tick 重测。"""
        if not ctx._tried_wide_view:
            ctx._tried_wide_view = True
            ctx._pickup_view = 'located_cube'
            ctx._pickup_pan_deg = 0.0
            outcome = self._arm_pose(ctx, ctx._pickup_view)
            if outcome != OUT_SUCCEEDED:
                return outcome
            ctx.cube_locate.reset_sampling()
            self._node.get_logger().info('[LOCATE_CUBE] 切换斜视位重新采样')
            return OUT_RUNNING

        combos = ctx._search_combos or []
        if ctx._search_i >= len(combos):
            # 全档扫完仍无 → 后退一轮重新扫
            return self._locate_backup_tick(ctx)
        if ctx._search_i == 0:
            ctx._pickup_view = 'located_item'
            ctx._pickup_pan_deg = 0.0
            outcome = self._arm_pose(ctx, ctx._pickup_view)
            if outcome != OUT_SUCCEEDED:
                return outcome
        j1, j4 = combos[ctx._search_i]
        ctx._search_i += 1
        self._arm_pan_to(ctx, 'arm_joint1', j1)
        ctx._pickup_pan_deg = j1
        if abs(j4) > 1e-6:
            self._arm_pan_to(ctx, 'arm_joint4', j4)
        ctx.cube_locate.reset_sampling()
        self._node.get_logger().info(
            f'[LOCATE_CUBE] 搜索摆位 {ctx._search_i}/{len(combos)}: joint1={j1:+.0f}° joint4={j4:+.0f}°')
        return OUT_RUNNING

    def _locate_backup_tick(self, ctx):
        """搜索无果 → 后退一轮重扫。后退量由建模层 compute_search_range 给出（_search_backup_m）。

        执行层尊重建模结论：backup_m≈0 表示"工作带最近点已 ≥ 盲区边界，无需后退"，此时
        不得用兜底步长硬退车——否则会出现"找不到就反复后退 10cm"的失控行为。
        backup_m>0 则按理论量退；后退耗尽仍找不到 → 臂回观察位 RETRY（人工兜底）。
        """
        if ctx._search_backup_m <= 1e-4:
            self._node.get_logger().warn(
                f'[LOCATE_CUBE] 档位扫完无果，但建模层判定无需后退（backup={ctx._search_backup_m:.3f}m，'
                f'工作带最近点≥盲区），不撤车，臂回观察位重试（第{ctx.cube_idx+1}块）')
            ctx.last_error = 'LOCATE_CUBE: no object found after visual search'
            outcome = self._arm_pose(ctx, 'located_item')
            return OUT_RETRY if outcome == OUT_SUCCEEDED else outcome
        if ctx._search_backups >= self._SEARCH_BACKUP_MAX:
            # 后退耗尽仍找不到 → 臂回观察位，RETRY（人工兜底）
            self._node.get_logger().warn(
                f'[LOCATE_CUBE] 搜索+后退 {self._SEARCH_BACKUP_MAX} 轮仍无果，臂回观察位重试'
                f'（第{ctx.cube_idx+1}块）')
            ctx.last_error = 'LOCATE_CUBE: no object found after visual search'
            outcome = self._arm_pose(ctx, 'located_item')
            return OUT_RETRY if outcome == OUT_SUCCEEDED else outcome
        ctx._search_backups += 1
        ctx._pickup_view = 'located_item'
        ctx._pickup_pan_deg = 0.0
        ctx._search_i = 0
        dist = ctx._search_backup_m
        self._node.get_logger().warn(
            f'[LOCATE_CUBE] 档位扫完无果，后退 {dist*100:.0f}cm 重扫（{ctx._search_backups}/'
            f'{self._SEARCH_BACKUP_MAX}）')
        outcome = self._arm_pose(ctx, 'located_item')
        if outcome != OUT_SUCCEEDED:
            return outcome
        self._drive_chassis(ctx, -dist)
        ctx.cube_locate.reset_sampling()
        return OUT_RUNNING

    def _arm_pan_to(self, ctx, joint, deg):
        """机械臂关节(joint)在 located_item 观察位上偏置 deg°（横向 joint1 / 纵向 joint4）。"""
        if ctx.arm is None or ctx.dry_run or not hasattr(ctx.arm, 'observe_pan'):
            self._node.get_logger().info(f'[LOCATE_CUBE] (跳过摆 {joint} {deg:+.0f}°：无臂/dry)')
            return
        ctx.arm.observe_pan(joint, float(deg))

    def _drive_chassis(self, ctx, distance_m):
        """沿当前朝向直行/后退 distance_m（>0 前），_RADIAL_SPEED，走完停稳。"""
        if distance_m is None or abs(distance_m) < 1e-6:
            return
        cmd = ctx.cube_locate.stop_cmd()
        cmd.linear.x = self._RADIAL_SPEED if distance_m > 0 else -self._RADIAL_SPEED
        self._drive_step(ctx.cube_locate, cmd,
                         abs(distance_m) / self._RADIAL_SPEED)

    def handle_classify_cube(self, ctx):
        """Recognize the localized cube in multiple frames with valid depth."""
        if getattr(ctx.cube_classify, '_simulate', False):
            self._node.get_logger().warn(
                f'[CLASSIFY_CUBE] ★cube_classify 处于 simulate 假数据模式')
            res = ctx.cube_classify.classify()
            if not res.success:
                return OUT_RUNNING if res.message == 'running' else OUT_RETRY
            ctx.cube_item = res.data.get('item_name', '')
            ctx.cube_vlm_index = res.data.get('index', 0)
            ctx.cube_class = res.data.get('category', '')
            ctx.cube_yaw = res.data.get('angle')
            ctx.cube_grasp_pose = None
            self._node.get_logger().info(
                f'[CLASSIFY_CUBE] 第{ctx.cube_idx+1}块 = {ctx.cube_item} ({ctx.cube_class})')
            return OUT_SUCCEEDED

        if time.time() < getattr(ctx, '_locate_settle_until', 0.0):
            return OUT_RUNNING

        status, data = ctx.cube_classify.classify_continuous_tick(ctx.cube_pose)
        if status == 'running':
            return OUT_RUNNING
        if status == 'ok':
            ctx.cube_item = data.get('item_name', '')
            ctx.cube_vlm_index = data.get('index', 0)
            ctx.cube_class = data.get('category', '')
            ctx.cube_yaw = data['angle']
            ctx.cube_grasp_pose = data['pose']
            self._node.get_logger().info(
                f'[CLASSIFY_CUBE] 第{ctx.cube_idx+1}块识别 = {ctx.cube_item} '
                f'({ctx.cube_class}) conf={data.get("confidence", 0):.3f} '
                f'一致帧数={data["frames"]} bbox={data["bbox"]} 抓取点={ctx.cube_grasp_pose} '
                f'顶面角={math.degrees(ctx.cube_yaw):.1f}°')
            return OUT_SUCCEEDED

        if getattr(ctx, '_classify_redos', 0) < 1:
            ctx._classify_redos = 1
            self._node.get_logger().warn('[CLASSIFY_CUBE] 类别未确认，换回观察位重新找一次')
            outcome = self._arm_pose(ctx, 'located_item')
            return OUT_REDO if outcome == OUT_SUCCEEDED else outcome
        ctx.last_error = f'CLASSIFY_CUBE: block {ctx.cube_idx+1} class not confirmed after reacquiring'
        return OUT_ABORTED

    def handle_tts_cube(self, ctx):
        """播报「xx 物品属于 xx 大类」（失败不影响抓取）。"""
        if ctx.cube_class:
            item = ctx.cube_item or '该'
            text = f'{item}属于{ctx.cube_class}'
        else:
            text = '无法识别物品类别'
        ctx.tts.speak(text)
        return OUT_SUCCEEDED

    def handle_grasp_cube(self, ctx):
        """抓取当前块：路线 B——brics 侧自己 IK 解算（垂直向下）+ 分步抓取。

        步骤：
        1. solve_analytical_ik(cube_pose, pitch=π)  解出关节角 q1..q5
        2. angle2pulse 转 PWM
        3. set_gripper(open)   打开夹爪
        4. 发 PWM 到 /servo_controller  运动到位
        5. set_gripper(close)  闭合抓取
        （夹持确认后进入 LIFT_CUBE，抬臂再复查夹持状态）

        抓取 pitch 由 arm_skill 内部扫描（180°→145°，近物垂直、远物自动下倾）。
        """
        if ctx.dry_run:
            self._node.get_logger().info(f'[GRASP_CUBE] dry-run，跳过抓取（block {ctx.cube_idx+1}）')
            return OUT_SUCCEEDED
        if ctx.arm is None:
            ctx.last_error = 'GRASP_CUBE: arm unavailable'
            return OUT_ABORTED

        if ctx.cube_grasp_pose is None:
            ctx.last_error = 'GRASP_CUBE: no confirmed 3D target'
            return OUT_ABORTED
        x, y, z = ctx.cube_grasp_pose
        if (not all(map(math.isfinite, (x, y, z))) or x <= 0
                or not self._MIN_GRASP_HEIGHT <= z <= self._MAX_GRASP_HEIGHT):
            ctx.last_error = f'GRASP_CUBE: invalid 3D target {ctx.cube_grasp_pose}'
            return OUT_ABORTED

        # 1) IK 解算 + 分步抓取（pitch 由 arm_skill 145°→180° 扫描：近物垂直、远物下倾）
        if ctx.cube_yaw is None:
            ctx.last_error = 'GRASP_CUBE: cube top orientation unavailable'
            return OUT_ABORTED
        target_z = self._grasp_tcp_height(z)
        self._node.get_logger().info(f'[GRASP_CUBE] 抓点在方块顶面下 {(z-target_z)*1000:.0f} mm')
        res = ctx.arm.ik_grasp(x, y, target_z, wrist_yaw=ctx.cube_yaw,
                               alternate_edge=bool(getattr(ctx, '_grasp_empty_retries', 0) % 2))
        if not res.success:
            if res.message == 'running':
                return OUT_RUNNING
            ctx.last_error = f'GRASP_CUBE: {res.message}'
            return OUT_ABORTED if res.message.startswith('gripper ') else OUT_RETRY
        # 抓后校验：ik_grasp 判定夹爪完全闭合=疑似空抓(没夹到)。物品位置可能已变，
        # 需整段重做 LOCATE/CLASSIFY/GRASP 重新识别抓取。用 OUT_REDO 跳回 LOCATE（见状态机）。
        gripped = (res.data or {}).get('gripped')
        if gripped is None:
            ctx.last_error = 'GRASP_CUBE: grasp feedback unavailable'
            return OUT_ABORTED
        if not gripped:
            return self._redo_empty_grasp(ctx, 'GRASP_CUBE: gripper open or closed empty')
        ctx._lift_check_started = False
        ctx._lift_floor_retried = False
        self._node.get_logger().info(
            f'[GRASP_CUBE] block {ctx.cube_idx+1} 夹爪有接触反馈，进入抬臂复查')
        return OUT_SUCCEEDED

    def _redo_empty_grasp(self, ctx, reason):
        ctx._grasp_empty_retries = getattr(ctx, '_grasp_empty_retries', 0) + 1
        self._node.get_logger().warn(
            f'[{reason}] 第 {ctx._grasp_empty_retries} 次重新定位并换边抓取')
        outcome = self._arm_pose(ctx, 'located_item')
        return OUT_REDO if outcome == OUT_SUCCEEDED else outcome

    def _begin_lift_floor_check(self, ctx, view, pan_deg):
        outcome = self._arm_pose(ctx, view, pan_deg=pan_deg)
        if outcome != OUT_SUCCEEDED:
            return outcome
        retained = ctx.arm.wait_grasp_retained()
        if retained is None:
            ctx.last_error = 'LIFT_CUBE: gripper retention could not be confirmed'
            return OUT_ABORTED
        if not retained:
            return self._redo_empty_grasp(ctx, 'LIFT_CUBE: gripper opened or closed empty')
        ctx.cube_classify.start_floor_check()
        ctx._lift_check_started = True
        return OUT_RUNNING

    def handle_lift_cube(self, ctx):
        """Confirm jaw feedback and clear pickup depth before driving."""
        if ctx.dry_run:
            return OUT_SUCCEEDED
        view = getattr(ctx, '_pickup_view', 'located_item')
        if not getattr(ctx, '_lift_check_started', False):
            return self._begin_lift_floor_check(ctx, view, getattr(ctx, '_pickup_pan_deg', 0.0))

        floor = ctx.cube_classify.check_pickup_floor(ctx.cube_grasp_pose)
        if floor == 'running':
            return OUT_RUNNING
        if floor == 'occupied':
            return self._redo_empty_grasp(ctx, 'LIFT_CUBE: depth still sees a block in pickup area')
        if floor != 'clear':
            if floor != 'unconfirmed' or getattr(ctx, '_lift_floor_retried', False):
                ctx.last_error = 'LIFT_CUBE: pickup surface not observed after lifting'
                return OUT_ABORTED
            if ctx.cube_grasp_pose is None:
                ctx.last_error = 'LIFT_CUBE: pickup position unavailable for the alternate view'
                return OUT_ABORTED
            x, y, _ = ctx.cube_grasp_pose
            pan = math.degrees(math.atan2(y, x))
            limit = self._EDGE_PAN_STEP_DEG
            pan = max(-limit, min(limit, pan))
            alternate = 'located_item' if view == 'located_cube' else 'located_cube'
            self._node.get_logger().info(
                f'[LIFT_CUBE] 地面覆盖不足，停车保持夹持，切换 {alternate} '
                f'({pan:+.1f}°) 补拍一次')
            ctx._lift_floor_retried = True
            return self._begin_lift_floor_check(ctx, alternate, pan)
        self._node.get_logger().info('[LIFT_CUBE] 两帧深度确认取物区域地面已清空')
        outcome = self._arm_pose(ctx, 'navigation')
        if outcome != OUT_SUCCEEDED:
            return outcome
        retained = ctx.arm.wait_grasp_retained()
        if retained is False:
            return self._redo_empty_grasp(ctx, 'LIFT_CUBE: lost grip in travel pose')
        if retained is None:
            ctx.last_error = 'LIFT_CUBE: gripper feedback unavailable in travel pose'
            return OUT_ABORTED
        return OUT_SUCCEEDED

    def handle_goto_warehouse(self, ctx):
        """Carry the lifted cube to its OCR-mapped warehouse."""
        wh_label = self._cat2wh.get(ctx.cube_class)
        name = ctx.warehouse.lookup_waypoint(ctx, wh_label)
        if not name:
            ctx.last_error = f'GOTO_WAREHOUSE: no warehouse mapping for {ctx.cube_class}'
            return OUT_ABORTED
        ctx.target_warehouse = name
        waypoint = 'warehouse_B_observe' if name == 'warehouse_B' else name
        return self._navigate(ctx, waypoint)

    def reset_align(self, ctx):
        if ctx.frame_align is not None:
            ctx.frame_align.reset()
        if ctx.box_two is not None:
            ctx.box_two.reset()

    def handle_align_warehouse(self, ctx):
        """分段接近并验证当前仓库2号白框的投放位置。"""
        if ctx.dry_run:
            return OUT_SUCCEEDED
        if ctx.arm is None or ctx.frame_align is None:
            ctx.last_error = 'ALIGN_WAREHOUSE: arm or frame alignment unavailable'
            return OUT_ABORTED
        if ctx.box_two is None:
            ctx.last_error = 'ALIGN_WAREHOUSE: 2号框对位能力不可用'
            return OUT_ABORTED

        res = ctx.box_two.tick(ctx.arm)
        if res.success:
            return OUT_SUCCEEDED
        if res.message == 'running':
            return OUT_RUNNING
        ctx.last_error = f'ALIGN_WAREHOUSE: {res.message}'
        return OUT_ABORTED

    def handle_place_cube(self, ctx):
        """Confirm the drop pose, open the gripper, and stow before driving."""
        if ctx.dry_run:
            return OUT_SUCCEEDED

        if ctx.box_two is None:
            ctx.last_error = 'PLACE_CUBE: 2号框落点复核不可用'
            return OUT_ABORTED
        outcome = self._arm_pose(ctx, 'drop')
        if outcome != OUT_SUCCEEDED:
            return outcome
        if ctx.arm.wait_grasp_retained() is not True:
            ctx.last_error = 'PLACE_CUBE: 无法确认仍夹住方块'
            return OUT_ABORTED
        check = ctx.box_two.check_drop()
        if not check.success:
            ctx.last_error = f'PLACE_CUBE: {check.message}'
            return OUT_ABORTED

        gres = ctx.arm.set_gripper(open=True)
        if not gres.success:
            ctx.last_error = f'PLACE_CUBE: {gres.message}'
            return OUT_ABORTED
        if not ctx.arm.wait_release_done():
            ctx.last_error = 'PLACE_CUBE: gripper did not confirm release'
            return OUT_ABORTED
        outcome = self._arm_pose(ctx, 'box_2_raise')
        if outcome != OUT_SUCCEEDED:
            return outcome
        return self._arm_pose(ctx, 'navigation')

    # ---------- 收尾 ----------

    def handle_return_parking(self, ctx):
        """返航停车区。导航前摆 navigation 姿态（收起）。"""
        if self._node.sm.elapsed() >= self._return_timeout:
            self._node.get_logger().warn(
                f'[RETURN_PARKING] 导航超时（{self._return_timeout:.1f}s），'
                '取消导航并按任务收尾处理')
            ctx.last_error = f'RETURN_PARKING timeout ({self._return_timeout:.1f}s)'
            self._stop_base(ctx, 'RETURN_PARKING 超时收尾')
            ctx.nav.cancel_async()
            ctx.parking_confirmed = False
            return OUT_ABORTED
        # Previous PLACE_CUBE already confirmed the stowed navigation pose.
        res = ctx.nav.go_to('parking')
        if not res.success:
            if res.message == 'running':
                return OUT_RUNNING
            ctx.last_error = f'RETURN_PARKING: {res.message}'
            self._stop_base(ctx, ctx.last_error)
            ctx.nav.cancel_async()
            return OUT_ABORTED
        # 到达 parking：显式把底盘刹停，不依赖 Nav2 隐式停（Nav2 到位后可能残留
        # RotateToGoal/朝向对准旋转，表现为到达后原地打转）。
        ctx.nav.cancel()
        self._stop_base(ctx, 'RETURN_PARKING 到位')
        ctx.parking_confirmed = True
        return OUT_SUCCEEDED

    def _stop_base(self, ctx, why):
        """Lock the managed chassis or stop a standalone chassis with Twist."""
        if ctx.velocity_control is not None:
            ctx.velocity_control.select(SetVelocitySource.Request.STOP)
            return
        try:
            from geometry_msgs.msg import Twist
            pub = self._node._cmd_vel_pub
            self._node.get_logger().info(f'[RETURN_PARKING] 刹停底盘（{why}）')
            for _ in range(5):
                pub.publish(Twist())
                time.sleep(0.1)
        except Exception as e:
            self._node.get_logger().warn(f'[RETURN_PARKING] 刹停失败: {e}')

    def handle_parked(self, ctx):
        """停车确认，回 IDLE。"""
        if not ctx.parking_confirmed and not ctx.dry_run:
            ctx.last_error = 'PARKED: return to parking was not confirmed'
            self._stop_base(ctx, ctx.last_error)
            return OUT_ABORTED
        self._node.get_logger().info('[PARKED] 任务完成')
        if ctx.tts is not None:
            ctx.tts.speak('任务结束')
        return OUT_SUCCEEDED

    def handle_failed(self, ctx):
        """失败态：停留等待外部 reset。"""
        return OUT_RUNNING
