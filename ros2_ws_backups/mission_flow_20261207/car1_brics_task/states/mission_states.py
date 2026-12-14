"""13 个任务状态 handler。

每个 handler 签名: fn(ctx) -> outcome
outcome ∈ {OUT_RUNNING, OUT_SUCCEEDED, OUT_RETRY, OUT_ABORTED}（来自 state_machine）。

约定：
- 异步 skill 返回 SkillResult(False, 'running') 时 -> OUT_RUNNING（下 tick 继续）
- skill 明确失败 -> OUT_RETRY（状态机重试，耗尽转 abort）
"""
import math
import time

from ..state_machine import OUT_ABORTED, OUT_REDO, OUT_RETRY, OUT_RUNNING, OUT_SUCCEEDED
from ..utils.search_geometry import compute_sweep_plan
from ..utils.yaml_loader import load_config

_SEARCH_CFG_FILE = 'locate_search.yaml'   # LOCATE 搜索框架配置（单一真相源）


class MissionStates:
    _MAX_GRASP_HEIGHT = 0.10
    # 空抓重做次数上限；耗尽后任务失败，不能空手进入投放。
    _GRASP_EMPTY_MAX = 2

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

        self._node.get_logger().info('[INIT] 初始化')
        if ctx.nav is not None and hasattr(ctx.nav, 'wait_until_ready'):
            try:
                ctx.nav.wait_until_ready()
            except Exception as e:
                ctx.last_error = f'nav not ready: {e}'
                return OUT_RETRY
        # 机械臂摆默认姿态 navigation（走 arm_poses.yaml PWM，不发外部 go_home）
        if ctx.arm is not None and not ctx.dry_run and not ctx.nav.is_active():
            pres = ctx.arm.set_navigation()
            if not pres.success:
                return OUT_RUNNING if pres.message == 'running' else OUT_RETRY
            # set_navigation 只发 PWM 指令不等待；OCR 建映射要求臂已到位（收起态），
            # 按姿态 duration 等运动完成（如 1.5s）。
            ctx.arm.wait_pose_done('navigation')
        return OUT_SUCCEEDED

    def handle_leave_parking(self, ctx):
        """驶出停车区（导航到 pickup_1 或首个任务点）。

        先摆导航收起姿态（navigation，避免行驶碰撞），再导航。
        """
        if ctx.arm is not None and not ctx.dry_run and not ctx.nav.is_active():
            pres = ctx.arm.set_navigation()
            if not pres.success:
                return OUT_RUNNING if pres.message == 'running' else OUT_RETRY
        res = ctx.nav.go_to('pickup_1') if ctx.nav else None
        if res is None:
            return OUT_SUCCEEDED
        if not res.success:
            return OUT_RUNNING if res.message == 'running' else OUT_RETRY
        return OUT_SUCCEEDED

    # ---------- 仓库扫描 ----------

    # SCAN_WAREHOUSES 起点 OCR 重试次数
    _SCAN_MAX_RETRIES = 3

    def handle_scan_warehouses(self, ctx):
        """起点原位扫 3 仓建映射：OCR 重试最多 3 次，识别到 2 个即可（缺 1 自动填充=C）。

        - 每次 OCR 一帧 -> 从左到右 -> A/B/C；有效标签 <2 本次失败，重试取下一张图。
        - 集齐 2 类即视为成功（auto_fill 补第 3 类=C），发布映射放行。
        - 3 次都 <2 则本次扫描失败，不阻塞任务，标记待 pickup_1 兜底补扫。
        """
        if getattr(ctx, '_scan_attempts', 0) < self._SCAN_MAX_RETRIES:
            ctx._scan_attempts = getattr(ctx, '_scan_attempts', 0) + 1
            self._node.get_logger().info(
                f'[SCAN_WAREHOUSES] OCR 第 {ctx._scan_attempts}/{self._SCAN_MAX_RETRIES} 次')
            ctx.warehouse.build_map_from_left_to_right(ctx)
            self._publish_warehouse_map(ctx)
            if ctx.warehouse.mapping_complete(ctx):
                self._node.get_logger().info(
                    f'[SCAN_WAREHOUSES] 映射完成: {ctx.warehouse_map}')
                return OUT_SUCCEEDED
            self._node.get_logger().warn(
                f'[SCAN_WAREHOUSES] 本次未集齐（{len(ctx.warehouse_map)}/3）: '
                f'{ctx.warehouse_map}，重试')
            return OUT_RUNNING  # 下 tick 重试（错峰窗口内），直到次数耗尽
        # 3 次都用尽仍未集齐：不阻塞任务，标记待 pickup_1 兜底补扫
        self._node.get_logger().warn(
            f'[SCAN_WAREHOUSES] OCR 3 次未集齐（{len(ctx.warehouse_map)}/3）: '
            f'{ctx.warehouse_map}，继续任务，到达 pickup_1 再补扫')
        ctx._warehouse_pending = True
        return OUT_SUCCEEDED

    def _publish_warehouse_map(self, ctx):
        try:
            from car1_brics_msgs.msg import WarehouseMap
            msg = WarehouseMap()
            msg.warehouse_ids = [ctx.warehouse_map[l] for l in self._wh_canonicals(ctx)]
            msg.categories = self._wh_canonicals(ctx)
            msg.valid = True
            self._node.warehouse_map_pub.publish(msg)
        except Exception as e:
            self._node.get_logger().warn(f'[SCAN_WAREHOUSES] publish map failed: {e}')

    def _wh_canonicals(self, ctx):
        return [c for c in ctx.warehouse_map.keys()]

    # ---------- 抓取循环 ----------

    def handle_goto_pickup(self, ctx):
        """进入 pickup：导航到位 →（首块映射未集齐则 OCR 兜底）→ 摆识别姿态并等臂到位。

        顺序（依赖驱动）：
          1. 导航到 pickup_{idx+1}（机械臂保持 navigation 收起姿态行驶）
          2. 首块且仓库映射未集齐 → OCR 兜底补扫（navigation 姿态下拍得到仓库标识牌）
          3. set_observe(located_item) 摆识别姿态
          4. wait_pose_done 等机械臂运动到位（相机在臂上，到位后才看得到物块）
        到点后 LOCATE 直接用 located_item 姿态找方块。
        """
        name = f'pickup_{ctx.cube_idx + 1}'

        # 1) 先导航（机械臂保持 navigation 收起姿态）
        res = ctx.nav.go_to(name)
        if not res.success:
            return OUT_RUNNING if res.message == 'running' else OUT_RETRY

        # 2) 首块兜底：起点 OCR 未集齐，到 pickup_1 后补扫一次（navigation 姿态下）
        if ctx.cube_idx == 0 and getattr(ctx, '_warehouse_pending', False) \
                and not ctx.warehouse.mapping_complete(ctx):
            self._node.get_logger().info('[GOTO_PICKUP] pickup_1 兜底补扫 OCR（navigation 姿态）')
            ctx.warehouse.build_map_from_left_to_right(ctx)
            self._publish_warehouse_map(ctx)
            if ctx.warehouse.mapping_complete(ctx):
                self._node.get_logger().info(
                    f'[GOTO_PICKUP] 兜底映射完成: {ctx.warehouse_map}')
            else:
                self._node.get_logger().warn(
                    f'[GOTO_PICKUP] 兜底仍未集齐（{len(ctx.warehouse_map)}/3）: '
                    f'{ctx.warehouse_map}，任务继续，投放走兜底')
            ctx._warehouse_pending = False

        # 3) 摆识别姿态（located_item）
        if ctx.arm is not None and not ctx.dry_run:
            pres = ctx.arm.set_observe()
            if not pres.success:
                return OUT_RUNNING if pres.message == 'running' else OUT_RETRY
            # 4) 等机械臂运动到位（读回 + 容差判定，相机在臂上必须到位）
            ctx.arm.wait_pose_done('located_item')
        return OUT_SUCCEEDED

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
        end = _t.time() + dur
        while _t.time() < end:
            skill.publish_cmd(cmd)
            _t.sleep(self._CMD_PERIOD_S)
        skill.publish_cmd(skill.stop_cmd())
        _t.sleep(self._SETTLE_S)

    def _arm_reach_pitch(self, ctx, forward, lateral, height):
        """用真 IK 判断当前 (forward,lateral,height) 臂能否抓到：能→返回可抓 pitch；不能→None。

        z 与 GRASP 同规则钳制（视觉高度 >0.10 视为异常，回落抓取高度），保证 LOCATE 判据
        与 GRASP 实际抓取一致。无臂/dry_run 时返回 None（由调用方回退旧 0.285 带判据）。
        """
        if ctx.arm is None or ctx.dry_run or not hasattr(ctx.arm, 'grasp_pitch'):
            return None
        z_eff = height if height <= self._MAX_GRASP_HEIGHT else self._grasp_offset[2]
        try:
            return ctx.arm.grasp_pitch(float(forward), float(lateral), float(z_eff))
        except Exception as e:
            self._node.get_logger().warn(f'[LOCATE_CUBE] IK 可达探针异常: {e}')
            return None

    def reset_locate(self, ctx):
        """每次进入 LOCATE 重置搜索/逼近状态（on_enter 调）。

        据 locate_search.yaml 用离线 FK 算搜索档位序列与后退量，存 ctx：
          _search_combos: [(j1偏移°, j4偏移°), ...]（(0,0) 观察位已由进入时试过，故不含）
          _search_backup_m: 后退理论量（可能 0）
        """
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

        plan = ctx.cube_locate.plan_step(det)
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
            return OUT_RUNNING

        self._node.get_logger().info(
            f'[LOCATE_CUBE] 第{ctx.cube_idx+1}块 目标偏移: '
            f'横向={lateral:+.3f}m 前方={forward:.3f}m 高度={height:.3f}m {px_s} '
            f'→ {mode}步进({plan.get("info", "")}) dur={plan["dur"]:.2f}s')
        if mode == 'rot':
            # 横向偏离过大才原地旋转居中
            self._drive_step(ctx.cube_locate, plan['cmd'], plan['dur'])
        else:
            # 径向逼近：记一步，丢失时据此反向退回
            ctx._approach_fwd += 1
            self._drive_step(ctx.cube_locate, plan['cmd'], plan['dur'])
        return OUT_RUNNING

    def _locate_on_missing(self, ctx):
        """主流程 detect 无结果：若在逼近中 → 反向退回一步（回到上一"看得到"位置附近）；否则进搜索。"""
        if ctx._approach_fwd > 0 and ctx._reverse_left > 0:
            ctx._reverse_left -= 1
            ctx._approach_fwd = 0
            self._node.get_logger().warn(
                f'[LOCATE_CUBE] 逼近中丢失目标，反向退回 {self._RADIAL_STEP_M*100:.0f}cm')
            self._drive_chassis(ctx, -self._RADIAL_STEP_M)
            return OUT_RUNNING
        # 无逼近历史/反向耗尽 → 进入搜索（档位由 reset_locate 的 compute_sweep_plan 动态算出）
        ctx._locate_phase = 'search'
        ctx._search_i = 0
        combos = ctx._search_combos or []
        n_combos = len(combos)
        self._node.get_logger().warn(
            f'[LOCATE_CUBE] 看不到目标，进入搜索：{n_combos} 个臂档 + 后退兜底'
            f'（backup={ctx._search_backup_m:.3f}m）')
        if n_combos == 0:
            # 无臂档（默认观察位已覆盖全带）→ 直接后退一轮重看
            return self._locate_backup_tick(ctx)
        return self._locate_search_tick(ctx)

    def _locate_search_tick(self, ctx):
        """搜索中：当前视角 detect 已失败 → 摆到下一组合档位（阻塞等稳定），下 tick 重测。"""
        combos = ctx._search_combos or []
        if ctx._search_i >= len(combos):
            # 全档扫完仍无 → 后退一轮重新扫
            return self._locate_backup_tick(ctx)
        j1, j4 = combos[ctx._search_i]
        ctx._search_i += 1
        self._arm_pan_to(ctx, 'arm_joint1', j1)
        if abs(j4) > 1e-6:
            self._arm_pan_to(ctx, 'arm_joint4', j4)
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
            self._arm_pose_nominal(ctx)
            return OUT_RETRY
        if ctx._search_backups >= self._SEARCH_BACKUP_MAX:
            # 后退耗尽仍找不到 → 臂回观察位，RETRY（人工兜底）
            self._node.get_logger().warn(
                f'[LOCATE_CUBE] 搜索+后退 {self._SEARCH_BACKUP_MAX} 轮仍无果，臂回观察位重试'
                f'（第{ctx.cube_idx+1}块）')
            self._arm_pose_nominal(ctx)
            return OUT_RETRY
        ctx._search_backups += 1
        ctx._search_i = 0
        dist = ctx._search_backup_m
        self._node.get_logger().warn(
            f'[LOCATE_CUBE] 档位扫完无果，后退 {dist*100:.0f}cm 重扫（{ctx._search_backups}/'
            f'{self._SEARCH_BACKUP_MAX}）')
        self._arm_pose_nominal(ctx)         # 摆回观察位再后退
        self._drive_chassis(ctx, -dist)
        return OUT_RUNNING

    def _arm_pose_nominal(self, ctx):
        """把臂摆回 located_item 观察位（搜索无果/重新开始时居中视野）。"""
        if ctx.arm is None or ctx.dry_run:
            return
        try:
            ctx.arm.set_observe()
            ctx.arm.wait_pose_done('located_item')
        except Exception as e:
            self._node.get_logger().warn(f'[LOCATE_CUBE] 摆回观察位失败: {e}')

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
        """在 located_item 姿态下分类：跨帧聚合连续采样，选最靠上目标。

        3 秒窗口内每 tick 调 cube_detector(item_detect.rknn 自训 18 类经典 YOLO)，
        收集全部检测框；窗口结束统一决策选"出现过的最靠上目标"（y1 最小，不逐帧
        锁死，避免漏检帧误锁下方物品）。识别到 → 用真实类别 + bbox 反投影抓取点；
        3 秒无任何检测 → OUT_ABORTED 转 FAILED（真实失败，禁止假分类兜底）。
        """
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

        status, data = ctx.cube_classify.classify_continuous_tick()
        if status == 'running':
            return OUT_RUNNING
        if status == 'ok':
            ctx.cube_item = data.get('item_name', '')
            ctx.cube_vlm_index = data.get('index', 0)
            ctx.cube_class = data.get('category', '')
            ctx.cube_yaw = data.get('angle', 0.0)
            # 分类框反投影抓取点（base_link）；bbox 中心深度失败则为 None，GRASP 回退
            x, y, z = data.get('x'), data.get('y'), data.get('z')
            ctx.cube_grasp_pose = (x, y, z) if all(v is not None for v in (x, y, z)) else None
            self._node.get_logger().info(
                f'[CLASSIFY_CUBE] 第{ctx.cube_idx+1}块识别 = {ctx.cube_item} '
                f'({ctx.cube_class}) conf={data.get("confidence", 0):.3f} '
                f'bbox={data.get("bbox")} 抓取点={ctx.cube_grasp_pose}')
            return OUT_SUCCEEDED

        # status == 'fail'：3 秒无任何检测 → 真实失败，转 FAILED
        ctx.last_error = f'CLASSIFY_CUBE 第{ctx.cube_idx+1}块 3 秒未识别到物品'
        self._node.get_logger().error(
            f'[CLASSIFY_CUBE] {ctx.last_error} → 转 FAILED（禁止假分类兜底）')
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
        （收回 navigation 由 GRASP 成功后进入 GOTO_WAREHOUSE 负责）

        抓取 pitch 由 arm_skill 内部扫描（180°→145°，近物垂直、远物自动下倾）。
        """
        if ctx.dry_run:
            self._node.get_logger().info(f'[GRASP_CUBE] dry-run，跳过抓取（block {ctx.cube_idx+1}）')
            return OUT_SUCCEEDED
        if ctx.arm is None:
            ctx.last_error = 'GRASP_CUBE: arm unavailable'
            return OUT_ABORTED

        # 抓取点优先级：分类框反投影(cube_grasp_pose) → opencv定位(cube_pose) → preset
        if ctx.cube_grasp_pose is not None:
            x, y, z = ctx.cube_grasp_pose
        elif ctx.cube_pose is not None:
            x, y, z = ctx.cube_pose
        else:
            x, y, z, _ = self._grasp_offset
            self._node.get_logger().warn(
                f'[GRASP_CUBE] ★无抓取点，回退 preset 位置抓取（block {ctx.cube_idx+1}）')

        if z > self._MAX_GRASP_HEIGHT:
            fixed_z = self._grasp_offset[2]
            self._node.get_logger().warn(
                f'[GRASP_CUBE] 视觉高度异常 z={z:.3f}m > {self._MAX_GRASP_HEIGHT:.3f}m，'
                f'使用已知抓取高度 {fixed_z:.3f}m')
            z = fixed_z

        # 1) IK 解算 + 分步抓取（pitch 由 arm_skill 145°→180° 扫描：近物垂直、远物下倾）
        res = ctx.arm.ik_grasp(x, y, z)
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
            retries = getattr(ctx, '_grasp_empty_retries', 0) + 1
            ctx._grasp_empty_retries = retries
            if retries <= self._GRASP_EMPTY_MAX:
                self._node.get_logger().warn(
                    f'[GRASP_CUBE] block {ctx.cube_idx+1} 疑似空抓（夹爪完全闭合），'
                    f'重做识别抓取（{retries}/{self._GRASP_EMPTY_MAX}）')
                return OUT_REDO
            ctx.last_error = f'GRASP_CUBE: empty grasp retries exhausted ({retries})'
            self._node.get_logger().error(ctx.last_error)
            return OUT_ABORTED
        self._node.get_logger().info(
            f'[GRASP_CUBE] block {ctx.cube_idx+1} IK到位+夹爪闭合（x={x:.3f} y={y:.3f} z={z:.3f}）')
        return OUT_SUCCEEDED

    def handle_goto_warehouse(self, ctx):
        """根据方块类别查映射表，导航到目标仓库。

        映射缺失时先补扫一次仓库 OCR 建映射，仍缺才 OUT_ABORTED 转 FAILED
        （真实失败，禁止"跳过投放还报成功"）。
        """
        wh_label = self._cat2wh.get(ctx.cube_class)
        if not wh_label:
            ctx.last_error = f'GOTO_WAREHOUSE 类别 {ctx.cube_class} 无对应仓库标签'
            self._node.get_logger().error(f'[GOTO_WAREHOUSE] {ctx.last_error} → 转 FAILED')
            return OUT_ABORTED
        name = ctx.warehouse.lookup_waypoint(ctx, wh_label)
        if not name:
            # 映射缺失：先补扫一次仓库 OCR，仍缺才判失败
            self._node.get_logger().warn(
                f'[GOTO_WAREHOUSE] 映射缺失 {wh_label}，补扫仓库 OCR 一次')
            ctx.warehouse.build_map_from_left_to_right(ctx)
            self._publish_warehouse_map(ctx)
            name = ctx.warehouse.lookup_waypoint(ctx, wh_label)
            if not name:
                ctx.last_error = (f'GOTO_WAREHOUSE 补扫后仍缺 {wh_label} 的仓库映射，'
                                  f'当前映射 {ctx.warehouse_map}')
                self._node.get_logger().error(f'[GOTO_WAREHOUSE] {ctx.last_error} → 转 FAILED')
                return OUT_ABORTED
        self._node.get_logger().info(f'[GOTO_WAREHOUSE] {ctx.cube_class} -> {name}')
        # 收回：夹爪已闭合抓着方块，摆 navigation 姿态（收起）再导航免碰撞
        if ctx.arm is not None and not ctx.dry_run and not ctx.nav.is_active():
            pres = ctx.arm.set_navigation()
            if not pres.success:
                return OUT_RUNNING if pres.message == 'running' else OUT_RETRY
            ctx.arm.wait_pose_done('navigation')
            self._node.get_logger().info('[GOTO_WAREHOUSE] 导航姿态到位，开始运送')
        res = ctx.nav.go_to(name)
        if not res.success:
            return OUT_RUNNING if res.message == 'running' else OUT_RETRY
        return OUT_SUCCEEDED

    def reset_align(self, ctx):
        ctx._align_observe_ready = False
        if ctx.frame_align is not None:
            ctx.frame_align.reset()

    def handle_align_warehouse(self, ctx):
        """观察姿态确认到位后，视觉横向对齐；完成判据由新鲜观测给出。"""
        if ctx.dry_run:
            return OUT_SUCCEEDED
        if ctx.arm is None or ctx.frame_align is None:
            ctx.last_error = 'ALIGN_WAREHOUSE: arm or frame alignment unavailable'
            return OUT_ABORTED
        if not getattr(ctx, '_align_observe_ready', False):
            pres = ctx.arm.set_located_white_box()
            if not pres.success:
                if pres.message == 'running':
                    return OUT_RUNNING
                ctx.last_error = f'ALIGN_WAREHOUSE: {pres.message}'
                return OUT_ABORTED
            if not ctx.arm.wait_pose_done('located_white_box', require_feedback=True):
                ctx.last_error = 'ALIGN_WAREHOUSE: observation arm pose unconfirmed'
                return OUT_ABORTED
            ctx._align_observe_ready = True
        res = ctx.frame_align.tick()
        if res.success:
            return OUT_SUCCEEDED
        if res.message == 'running':
            return OUT_RUNNING
        ctx.last_error = f'ALIGN_WAREHOUSE: {res.message}'
        return OUT_ABORTED

    def handle_place_cube(self, ctx):
        """投放到仓库线框内。

        投放固定：先摆 drop 姿态（PWM，把方块伸进线框），再夹爪松开。
        线框对准靠 GOTO_WAREHOUSE/ALIGN 调节小车位置（轮子微调），不用 IK 动态投放。
        """
        if ctx.dry_run:
            self._node.get_logger().info('[PLACE_CUBE] dry-run，跳过投放')
            return OUT_SUCCEEDED
        # 1) 摆 drop 姿态（放下）
        pres = ctx.arm.set_drop_pose()
        if not pres.success:
            return OUT_RUNNING if pres.message == 'running' else OUT_RETRY
        ctx.arm.wait_pose_done('drop')

        # 2) 夹爪松开（投放）
        gres = ctx.arm.set_gripper(open=True)
        if not gres.success:
            self._node.get_logger().warn(f'[PLACE_CUBE] 松开夹爪失败: {gres.message}')
            return OUT_RETRY
        time.sleep(1.2)
        self._node.get_logger().info(f'[PLACE_CUBE] block {ctx.cube_idx+1} drop 姿态 + 松开')

        # 投放后必须收臂，避免放置姿态遮挡激光雷达影响下一轮导航。
        pres = ctx.arm.set_navigation()
        if not pres.success:
            return OUT_RUNNING if pres.message == 'running' else OUT_RETRY
        ctx.arm.wait_pose_done('navigation')
        self._node.get_logger().info('[PLACE_CUBE] 投放完成，已恢复 navigation 姿态')
        return OUT_SUCCEEDED

    # ---------- 收尾 ----------

    def handle_return_parking(self, ctx):
        """返航停车区。导航前摆 navigation 姿态（收起）。"""
        if self._node.sm.elapsed() >= self._return_timeout:
            self._node.get_logger().warn(
                f'[RETURN_PARKING] 导航超时（{self._return_timeout:.1f}s），'
                '取消导航并按任务收尾处理')
            ctx.last_error = f'RETURN_PARKING timeout ({self._return_timeout:.1f}s)'
            ctx.nav.cancel_async()
            self._stop_base(ctx, 'RETURN_PARKING 超时收尾')
            ctx.parking_confirmed = False
            return OUT_ABORTED
        # 只在启动导航前摆一次 navigation 臂姿（nav 未激活 = 准备发新 goal）。
        # 原实现在每 tick 都 set_navigation（阻塞 0.5s 重发 5 次），导航全程空转重摆臂，
        # 拖慢 tick、延误对 Nav2 到位结果的响应。
        if ctx.arm is not None and not ctx.dry_run and not ctx.nav.is_active():
            pres = ctx.arm.set_navigation()
            if not pres.success:
                return OUT_RUNNING if pres.message == 'running' else OUT_RETRY
        res = ctx.nav.go_to('parking')
        if not res.success:
            if res.message == 'running':
                return OUT_RUNNING
            ctx.last_error = f'RETURN_PARKING: {res.message}'
            ctx.nav.cancel_async()
            self._stop_base(ctx, ctx.last_error)
            return OUT_ABORTED
        # 到达 parking：显式把底盘刹停，不依赖 Nav2 隐式停（Nav2 到位后可能残留
        # RotateToGoal/朝向对准旋转，表现为到达后原地打转）。
        ctx.nav.cancel()
        self._stop_base(ctx, 'RETURN_PARKING 到位')
        ctx.parking_confirmed = True
        return OUT_SUCCEEDED

    def _stop_base(self, ctx, why):
        """发几次零速 Twist 刹停底盘（/cmd_vel 走 app 通道 ±0.2/±0.3 钳制，零速不受影响）。"""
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
