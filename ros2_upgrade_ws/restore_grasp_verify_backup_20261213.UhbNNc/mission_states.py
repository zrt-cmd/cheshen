"""比赛任务状态 handler。

每个 handler 签名: fn(ctx) -> outcome
outcome ∈ {OUT_RUNNING, OUT_SUCCEEDED, OUT_RETRY, OUT_ABORTED}（来自 state_machine）。

约定：
- 异步 skill 返回 SkillResult(False, 'running') 时 -> OUT_RUNNING（下 tick 继续）
- skill 明确失败 -> OUT_RETRY（状态机重试，耗尽转 abort）
"""
import math
import time
from pathlib import Path

from ament_index_python.packages import get_package_share_directory

from car1_base_driver_msgs.srv import SetVelocitySource
from tf2_ros import TransformException

from ..mission_context import PickupSearch
from ..skills.base_skill import check_mission_stop
from ..skills.cube_skill import CubeTopSampler
from ..state_machine import OUT_ABORTED, OUT_REDO, OUT_RETRY, OUT_RUNNING, OUT_SUCCEEDED
from ..skills.pickup_sweep import PickupSweep
from ..utils.pickup_geometry import pickup_waypoint
from ..utils.yaml_loader import load_config


def _navigation_tree(stage):
    path = Path(get_package_share_directory('car1_navigation')) / 'config' / 'behavior_trees'
    return str(path / f'navigate_to_{stage}.xml')


class MissionStates:
    _MIN_GRASP_HEIGHT = 0.008
    _MAX_GRASP_HEIGHT = 0.10
    _GRASP_BELOW_TOP_M = .018
    _MIN_GRASP_TCP_HEIGHT_M = .003
    _DEPTH_GRASP_MAX_Z = .065   # 深度目标高度受相机标定影响，抓取前夹到方块常见顶面高度

    def __init__(self, node, grasp_offset=None, place_offset=None,
                 category_to_warehouse=None, return_timeout=90.0, search_timeout=120.0,
                 grasp_y_offset_m=0.0, grasp_left_y_offset_m=None, grasp_right_y_offset_m=None):
        self._node = node
        self._grasp_offset = grasp_offset or (0.25, 0.0, 0.02, 3.14159)
        self._place_offset = place_offset or (0.26, 0.0, 0.08, 3.14159)
        self._cat2wh = category_to_warehouse or {}
        self._return_timeout = float(return_timeout)
        self._search_timeout = float(search_timeout)
        self._grasp_y_offset_m = grasp_y_offset_m
        self._grasp_left_y_offset_m = (
            grasp_y_offset_m if grasp_left_y_offset_m is None else float(grasp_left_y_offset_m))
        self._grasp_right_y_offset_m = (
            grasp_y_offset_m if grasp_right_y_offset_m is None else float(grasp_right_y_offset_m))

    # ---------- 启动 / 离开 ----------

    def handle_init(self, ctx):
        """Wait for the motion and perception stack before stowing the arm."""
        if not ctx.dry_run:
            startup_complete = getattr(self._node, 'startup_complete', None)
            if startup_complete is not None and not startup_complete():
                return OUT_RUNNING

        if ctx.nav is None:
            ctx.last_error = 'INIT: navigation unavailable'
            return OUT_ABORTED
        if not ctx.nav.is_server_ready():
            return OUT_RUNNING
        return self._arm_pose(ctx, 'navigation')

    def _arm_pose(self, ctx, pose, *, pan_deg=0.0, tilt_deg=0.0, feedback_first=False):
        """Send a preset and confirm it before the following stage uses it."""
        if ctx.dry_run:
            return OUT_SUCCEEDED
        if ctx.arm is None:
            ctx.last_error = f'{pose}: arm unavailable'
            return OUT_ABORTED
        offset = {'pan_deg': pan_deg} if pan_deg else {}
        if tilt_deg:
            offset['tilt_deg'] = tilt_deg
        res = ctx.arm.set_pose(pose, **offset)
        if not res.success:
            ctx.last_error = f'{pose}: {res.message}'
            return OUT_ABORTED
        if feedback_first:
            offset['feedback_first'] = True
        if not ctx.arm.wait_pose_done(pose, require_feedback=True, **offset):
            ctx.last_error = f'{pose}: arm pose unconfirmed'
            return OUT_ABORTED
        return OUT_SUCCEEDED

    def _navigate(self, ctx, waypoint, *, stage):
        check_mission_stop(self._node)
        res = ctx.nav.go_to(waypoint, behavior_tree=_navigation_tree(stage))
        if res.success:
            return OUT_SUCCEEDED
        if res.message == 'running':
            return OUT_RUNNING
        ctx.last_error = f'{waypoint}: {res.message}'
        return OUT_ABORTED

    def handle_leave_parking(self, ctx):
        """Advance to the first pickup with the arm still stowed from INIT."""
        result = self._navigate(ctx, 'pickup_1', stage='pickup')
        ctx.pickup_arrived = result == OUT_SUCCEEDED
        return result

    # ---------- 仓库扫描 ----------

    _SCAN_SETTLE_S = 0.6
    _SIGN_VIEW_ATTEMPTS = 4

    def reset_warehouse_scan(self, ctx):
        ctx.warehouse_map.clear()
        ctx.warehouse_scan_arrived = False
        ctx.warehouse_scan_next = 0.0
        ctx.scan_index = 0

    def handle_scan_warehouses(self, ctx):
        """Navigate to the observation point and read all signs while stopped."""
        if not ctx.warehouse_scan_arrived:
            outcome = self._navigate(ctx, 'warehouse_scan', stage='warehouse_scan')
            if outcome != OUT_SUCCEEDED:
                return outcome
            ctx.warehouse_scan_arrived = True
            ctx.warehouse_scan_next = time.monotonic() + self._SCAN_SETTLE_S
            return OUT_RUNNING

        if time.monotonic() < ctx.warehouse_scan_next:
            return OUT_RUNNING
        ctx.scan_index += 1
        self._node.get_logger().info(
            f'[SCAN_WAREHOUSES] 近距离 OCR 第 {ctx.scan_index} 次')
        ctx.warehouse.build_map_from_left_to_right(ctx)
        self._publish_warehouse_map(ctx)
        if ctx.warehouse.mapping_complete(ctx):
            ctx.last_error = ''
            self._node.get_logger().info(
                f'[SCAN_WAREHOUSES] 映射完成: {ctx.warehouse_map}')
            return OUT_SUCCEEDED
        ctx.last_error = 'warehouse_scan: OCR did not identify all three signs'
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
            outcome = self._navigate(ctx, name, stage='pickup')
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

    # 离线 FK 动态算；搜不到 → 后退兜底（量 = backup_m 理论量；为 0 时退 drive_step_m 一格）。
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
        ctx.cube_locate.reset_sampling()
        ctx.cube_pose = None
        ctx.verified_pickup = None
        ctx._depth_grasp = False
        ctx._depth_grasp_attempts = 0
        ctx._depth_grasp_z_shift = 0.0
        ctx._pickup_view = 'located_item'
        ctx._pickup_pan_deg = 0.0
        ctx._edge_pan_attempts = 0
        ctx._approach_fwd = 0
        ctx._reverse_left = self._REVERSE_MAX

    def handle_locate_cube(self, ctx):
        """固定航点先正常找块，有效画面里没找到再进入底盘补搜。"""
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
        if 'unavailable' in res.message:
            ctx.last_error = f'LOCATE_CUBE: {res.message}'
            return OUT_REDO
        # 有效视野内无目标时才推进搜索。
        return self._locate_on_missing(ctx)

    def _locate_on_seen(self, ctx, det):
        """看到目标：清逼近/丢失态，回主流程（臂可达→停手抓；不可达→rot 居中或径向逼近）。"""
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
        ctx.last_error = 'LOCATE_CUBE: 正常视角未发现方块，开始机械臂扫描补搜'
        return OUT_REDO

    _PICKUP_STANDOFFS = (.285, .30, .27)

    def handle_search_pickup(self, ctx):
        if ctx.dry_run or ctx.cube_locate.camera is None:
            ctx.last_error = 'SEARCH_PICKUP: 等待实际 RGB-D 数据'
            return OUT_ABORTED
        search = ctx.pickup_search
        if search is None:
            search = ctx.pickup_search = PickupSearch(time.monotonic() + self._search_timeout)
            self._node.get_logger().info(f'[SEARCH_PICKUP] pickup_{ctx.cube_idx + 1} 开始补搜')
        if time.monotonic() >= search.deadline:
            ctx.last_error = 'SEARCH_PICKUP: 本轮超时，稍后重试'
            return OUT_REDO
        if search.target is not None:
            return self._approach_search_target(ctx, search)
        if search.sweep is None:
            outcome = self._arm_pose(ctx, 'located_item')
            if outcome != OUT_SUCCEEDED:
                return outcome
            origin = ctx.nav.read_pose('odom')
            if origin is None:
                ctx.last_error = 'SEARCH_PICKUP: 等待车身里程计'
                return OUT_ABORTED
            search.sweep = PickupSweep(self._node, origin)
        sweep = search.sweep
        result = sweep.tick(
            ctx,
            lambda pose, pan_deg=0.0, tilt_deg=0.0: self._arm_pose(
                ctx, pose, pan_deg=pan_deg, tilt_deg=tilt_deg) == OUT_SUCCEEDED,
            search.attempted_targets)
        if result.success:
            return self._plan_search_target(ctx, search, result.data)
        if result.message == 'running':
            return OUT_RUNNING
        ctx.last_error = f'SEARCH_PICKUP: {result.message}'
        if sweep.scan_exhausted:
            return OUT_REDO
        return OUT_ABORTED

    def _plan_search_target(self, ctx, search, cubes):
        pose = ctx.nav.read_pose()
        if pose is None:
            ctx.last_error = 'SEARCH_PICKUP: 等待地图定位以规划抓取'
            return OUT_ABORTED
        targets = sorted(cubes, key=lambda target: math.dist(target[:2], pose[:2]))
        c, s = math.cos(pose[2]), math.sin(pose[2])
        for index, target in enumerate(targets):
            dx, dy = target[0] - pose[0], target[1] - pose[1]
            front, side = dx*c + dy*s, dy*c - dx*s
            if front > 0 and self._arm_reach_pitch(ctx, front, side, target[2]) is not None:
                search.target = target
                search.attempted_targets.append(target)
                search.verification_started = False
                self._node.get_logger().info('[SEARCH_PICKUP] 原地可达，进入近景复核')
                return OUT_SUCCEEDED
            others = [point[:2] for i, point in enumerate(targets) if i != index]
            for distance in self._PICKUP_STANDOFFS:
                if self._arm_reach_pitch(ctx, distance, 0.0, target[2]) is not None:
                    goal = pickup_waypoint(pose, target, distance)
                    search.stations.append((target, goal, others))
        search.attempted_targets.extend(target for target in targets
                                        if target not in search.attempted_targets)
        if not search.stations:
            # 继续机械臂扫描；已尝试的候选由 attempted_targets 过滤。
            return OUT_RUNNING
        search.target = search.stations[0][0]
        self._node.get_logger().info(f'[SEARCH_PICKUP] 深度确认 {len(targets)} 个候选')
        outcome = self._arm_pose(ctx, 'navigation')
        if outcome == OUT_SUCCEEDED:
            return OUT_RUNNING
        search.target = None
        search.stations.clear()
        search.sweep = None
        return outcome

    def _approach_search_target(self, ctx, search):
        if search.station is None:
            if not search.stations:
                ctx.last_error = 'SEARCH_PICKUP: no reachable verified station'
                search.target = None
                search.sweep = None
                return OUT_RUNNING
            target, goal, others = search.stations.pop(0)
            result = ctx.nav.check_pickup_path(goal, others)
            if not result.success:
                self._node.get_logger().warn(f'[SEARCH_PICKUP] {result.message}')
                return OUT_RUNNING
            search.target, search.station = target, goal
        result = ctx.nav.go_to_pose(
            search.station, timeout=22.0, behavior_tree=_navigation_tree('pickup'))
        if result.message == 'running':
            return OUT_RUNNING
        search.station = None
        if not result.success:
            if ctx.nav.is_active():
                ctx.last_error = f'SEARCH_PICKUP: {result.message}'
                return OUT_ABORTED
            return OUT_RUNNING
        search.verification_started = False
        return OUT_SUCCEEDED

    def handle_verify_pickup(self, ctx):
        """Use the depth search target directly; no YOLO re-measurement."""
        search = ctx.pickup_search
        if search is None or search.target is None:
            ctx.last_error = 'VERIFY_PICKUP: 深度目标缺失'
            return OUT_ABORTED
        if time.monotonic() >= search.deadline:
            ctx.last_error = 'VERIFY_PICKUP: 进入下一轮取物重试'
            return OUT_REDO
        pose = ctx.nav.read_pose()
        if pose is None:
            ctx.last_error = 'VERIFY_PICKUP: 等待新定位'
            return OUT_ABORTED
        x, y, z = search.target
        dx, dy = x - pose[0], y - pose[1]
        c, s = math.cos(pose[2]), math.sin(pose[2])
        anchor = (dx * c + dy * s, dy * c - dx * s, z)
        if not search.verification_started:
            pan = max(-30.0, min(30.0, math.degrees(math.atan2(anchor[1], anchor[0]))))
            outcome = self._arm_pose(ctx, 'located_item', pan_deg=pan)
            if outcome != OUT_SUCCEEDED:
                return outcome
            ctx._pickup_view = 'located_item'
            ctx._pickup_pan_deg = pan
            ctx.cube_locate.reset_sampling()
            search.verification_started = True
            ctx._locate_settle_until = time.time() + 0.4
            return OUT_RUNNING
        # 只做坐标换算：深度搜索目标 → 当前车位下的 base 坐标。
        # 不再调用 YOLO 顶面复核；抓取点直接采用深度目标。
        ctx.cube_pose = anchor
        ctx.cube_grasp_pose = anchor
        ctx.cube_yaw = 0.0
        ctx.verified_pickup = None
        ctx._depth_grasp = True
        ctx._depth_grasp_attempts = 0
        ctx._depth_grasp_z_shift = 0.0
        ctx._locate_settle_until = time.time() + 0.5
        if not self._MIN_GRASP_HEIGHT <= anchor[2] <= self._MAX_GRASP_HEIGHT:
            self._node.get_logger().warn(
                f'[VERIFY_PICKUP] 深度目标高度 {anchor[2]:.3f} 超出抓取范围，仍按目标尝试')
        self._node.get_logger().info(
            f'[VERIFY_PICKUP] 跳过 YOLO 复核，深度目标直接抓取 '
            f'base=({anchor[0]:.3f},{anchor[1]:+.3f},{anchor[2]:.3f})')
        return OUT_SUCCEEDED

    def _refine_pickup_station(self, ctx, search, pose, measured):
        xy, height = measured[:2], measured[2]
        c, s = math.cos(pose[2]), math.sin(pose[2])
        target = (pose[0] + c * xy[0] - s * xy[1],
                  pose[1] + s * xy[0] + c * xy[1], height)
        if any(math.dist(target[:2], old[:2]) < .08 for old in search.refined_targets):
            return
        search.refined_targets.append(target)
        others = [point[:2] for point in search.attempted_targets
                  if math.dist(point[:2], search.target[:2]) > .10]
        for distance in (.26, .285, .31):
            if self._arm_reach_pitch(ctx, distance, 0.0, height) is None:
                continue
            station = pickup_waypoint(pose, target, distance)
            if math.dist(station[:2], pose[:2]) >= .04:
                search.stations.insert(0, (target, station, others))
                break

    def handle_defer_pickup(self, ctx):
        """Leave an empty pickup site with the arm stowed."""
        ctx.nav.cancel_async()
        if ctx.nav.is_active():
            return OUT_RUNNING
        return self._arm_pose(ctx, 'navigation')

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

        if getattr(ctx, '_depth_grasp', False):
            # CLASSIFY 的 on_enter 会 reset 当前块上下文（含 cube_grasp_pose），
            # 深度直达路径在这里用 VERIFY 留下的 cube_pose 补回抓取点。
            if ctx.cube_grasp_pose is None and ctx.cube_pose is not None:
                ctx.cube_grasp_pose = tuple(ctx.cube_pose)
            if ctx.cube_yaw is None:
                ctx.cube_yaw = 0.0
            # 搜索直达路径：YOLO 只识别类别；识别不到也不阻塞，抓取点仍用深度目标。
            res = ctx.cube_classify.classify()
            if res.message == 'running':
                return OUT_RUNNING
            if res.success:
                data = res.data or {}
                ctx.cube_item = data.get('item_name', '')
                ctx.cube_vlm_index = data.get('index', 0)
                ctx.cube_class = data.get('category', '')
                if ctx.cube_yaw is None:
                    ctx.cube_yaw = 0.0
                self._node.get_logger().info(
                    f'[CLASSIFY_CUBE] 第{ctx.cube_idx+1}块识别 = {ctx.cube_item} '
                    f'({ctx.cube_class}) conf={data.get("confidence", 0):.3f}')
                return OUT_SUCCEEDED
            ctx.cube_item = ''
            if not ctx.cube_class:
                ctx.cube_class = next(iter(self._cat2wh), '')
            if ctx.cube_yaw is None:
                ctx.cube_yaw = 0.0
            self._node.get_logger().warn(
                f'[CLASSIFY_CUBE] YOLO 未识别到类别（{res.message}），'
                f'按深度目标继续抓取，类别={ctx.cube_class or "未知"}')
            return OUT_SUCCEEDED

        data = None
        if ctx.verified_pickup is not None:
            if ctx.cube_locate.detection_service == ctx.cube_classify.detection_service:
                data = ctx.cube_classify.describe_sample(ctx.verified_pickup)
            ctx.verified_pickup = None
        if data is None:
            status, data = ctx.cube_classify.classify_continuous_tick(ctx.cube_pose)
        else:
            status = 'ok'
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

        if (ctx.cube_grasp_pose is None and getattr(ctx, '_depth_grasp', False)
                and ctx.cube_pose is not None):
            ctx.cube_grasp_pose = tuple(ctx.cube_pose)
        if ctx.cube_grasp_pose is None:
            ctx.last_error = 'GRASP_CUBE: no confirmed 3D target'
            return OUT_ABORTED
        x, y, z = ctx.cube_grasp_pose
        side = self._grasp_left_y_offset_m if y >= 0.0 else self._grasp_right_y_offset_m
        weight = min(1.0, max(0.0, (abs(y) - .015) / .015))
        y += self._grasp_y_offset_m + weight * (side - self._grasp_y_offset_m)
        if getattr(ctx, '_depth_grasp', False):
            # 深度目标的高度带相机标定偏差；先夹到方块顶面的常见范围，再叠加重试偏移。
            z = min(z, self._DEPTH_GRASP_MAX_Z)
            z = max(z + getattr(ctx, '_depth_grasp_z_shift', 0.0),
                    self._MIN_GRASP_HEIGHT)
        if (not all(map(math.isfinite, (x, y, z))) or x <= 0
                or not self._MIN_GRASP_HEIGHT <= z <= self._MAX_GRASP_HEIGHT):
            ctx.last_error = f'GRASP_CUBE: invalid 3D target {ctx.cube_grasp_pose}'
            return OUT_ABORTED

        # 1) IK 解算 + 分步抓取（pitch 由 arm_skill 145°→180° 扫描：近物垂直、远物下倾）
        if ctx.cube_yaw is None:
            if getattr(ctx, '_depth_grasp', False):
                ctx.cube_yaw = 0.0
            else:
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
            if ctx.arm.grasp_closure_sent:
                # Closure might have succeeded. Check retention before opening again.
                ctx.grasp_feedback_pending = True
                return OUT_SUCCEEDED
            if getattr(ctx, '_depth_grasp', False):
                return self._retry_depth_grasp(ctx, ctx.last_error)
            if res.message == 'arm approach position unconfirmed':
                return self._redo_grasp(ctx, ctx.last_error)
            return self._redo_grasp(ctx, ctx.last_error)
        # 抓后校验：ik_grasp 判定夹爪完全闭合=疑似空抓(没夹到)。物品位置可能已变，
        # 需整段重做 LOCATE/CLASSIFY/GRASP 重新识别抓取。用 OUT_REDO 跳回 LOCATE（见状态机）。
        gripped = (res.data or {}).get('gripped')
        if gripped is None:
            ctx.last_error = 'GRASP_CUBE: grasp feedback unavailable; retry retention check'
            ctx.grasp_feedback_pending = True
            return OUT_SUCCEEDED
        if not gripped:
            if getattr(ctx, '_depth_grasp', False):
                return self._retry_depth_grasp(
                    ctx, 'GRASP_CUBE: gripper open or closed empty')
            return self._redo_grasp(ctx, 'GRASP_CUBE: gripper open or closed empty')
        self._node.get_logger().info(
            f'[GRASP_CUBE] block {ctx.cube_idx+1} 夹爪有接触反馈，进入抬臂复查')
        return OUT_SUCCEEDED

    def _redo_grasp(self, ctx, reason):
        ctx._grasp_empty_retries = getattr(ctx, '_grasp_empty_retries', 0) + 1
        self._node.get_logger().warn(
            f'[{reason}] 第 {ctx._grasp_empty_retries} 次重新定位并换边抓取')
        outcome = self._arm_pose(ctx, 'located_item')
        return OUT_REDO if outcome == OUT_SUCCEEDED else outcome

    def _retry_depth_grasp(self, ctx, reason):
        """已经扫到的深度目标：原地换边/调高度重试，不回 LOCATE 跳过它。"""
        ctx._depth_grasp_attempts = getattr(ctx, '_depth_grasp_attempts', 0) + 1
        ctx._depth_grasp_z_shift = getattr(ctx, '_depth_grasp_z_shift', 0.0) - 0.008
        ctx._grasp_empty_retries = getattr(ctx, '_grasp_empty_retries', 0) + 1
        if ctx.arm is not None:
            ctx.arm.grasp_closure_sent = False
        self._node.get_logger().warn(
            f'[{reason}] 深度目标抓取失败，第 {ctx._depth_grasp_attempts} 次原地重试'
            f'（高度偏移 {ctx._depth_grasp_z_shift:+.3f} m，换边）')
        outcome = self._arm_pose(ctx, 'located_item')
        return OUT_RUNNING if outcome == OUT_SUCCEEDED else outcome

    def handle_lift_cube(self, ctx):
        """Lift and check retention without replaying confirmed arm moves."""
        if ctx.dry_run:
            return OUT_SUCCEEDED
        if ctx.grasp_feedback_pending or ctx.lift_step in (1, 3):
            retained = ctx.arm.wait_grasp_retained()
            if retained is None:
                ctx.last_error = 'LIFT_CUBE: 等待夹爪反馈'
                return OUT_RETRY
            if not retained:
                return self._redo_grasp(ctx, 'LIFT_CUBE: no contact during lift')
            if ctx.lift_step == 3:
                return OUT_SUCCEEDED
            if ctx.lift_step == 1:
                ctx.lift_step = 2
            ctx.grasp_feedback_pending = False

        if ctx.lift_step == 0:
            pose = getattr(ctx, '_pickup_view', 'located_item')
            pan = getattr(ctx, '_pickup_pan_deg', 0.0)
        else:
            pose, pan = 'navigation', 0.0
        outcome = self._arm_pose(ctx, pose, pan_deg=pan)
        if outcome != OUT_SUCCEEDED:
            return outcome
        ctx.lift_step += 1
        return OUT_RUNNING

    def handle_goto_warehouse(self, ctx):
        """Carry the lifted cube to its OCR-mapped warehouse."""
        wh_label = self._cat2wh.get(ctx.cube_class)
        name = ctx.warehouse.lookup_waypoint(ctx, wh_label)
        if not name:
            ctx.last_error = f'GOTO_WAREHOUSE: no warehouse mapping for {ctx.cube_class}'
            return OUT_ABORTED
        ctx.target_warehouse = name
        outcome = self._navigate(ctx, name, stage='warehouse')
        return OUT_RETRY if outcome == OUT_ABORTED else outcome

    def reset_warehouse_alignment(self, ctx):
        ctx.warehouse_alignment = None
        ctx.sign_after_ns = None
        ctx.warehouse_sign_samples = 0

    def handle_approach_warehouse_sign(self, ctx):
        """Compute a board-normal approach only at the selected warehouse."""
        if ctx.dry_run:
            return OUT_SUCCEEDED
        if ctx.nav.is_active() and ctx.warehouse_alignment is None:
            return OUT_RUNNING
        if ctx.warehouse_alignment is not None:
            result = ctx.nav.go_to_pose(ctx.warehouse_alignment, timeout=16.0)
            if result.success:
                return OUT_SUCCEEDED
            if result.message == 'running':
                return OUT_RUNNING
            ctx.last_error = f'APPROACH_WAREHOUSE_SIGN: {result.message}'
            return OUT_RETRY
        camera = ctx.cube_locate.camera
        if camera is None or ctx.warehouse_approach is None:
            ctx.last_error = 'APPROACH_WAREHOUSE_SIGN: RGB-D or lidar unavailable'
            return OUT_ABORTED
        if ctx.sign_after_ns is None:
            # The lift state already set navigation pose and confirmed the arm is stowed.
            ctx.sign_after_ns = self._node.get_clock().now().nanoseconds
            return OUT_RUNNING
        view = camera.fresh_view(ctx.sign_after_ns)
        pose = ctx.nav.read_pose()
        if view is None or pose is None:
            return OUT_RUNNING
        rgb, depth_msg, _ = view
        ctx.sign_after_ns = CubeTopSampler._stamp(rgb)
        if ctx.warehouse_sign_samples >= self._SIGN_VIEW_ATTEMPTS:
            return OUT_RETRY
        ctx.warehouse_sign_samples += 1
        label = self._cat2wh.get(ctx.cube_class)
        box = ctx.warehouse.sign_box(rgb, label)
        if box is None:
            ctx.last_error = f'APPROACH_WAREHOUSE_SIGN: 等待看清 {label} 标识'
            return OUT_RUNNING
        _, depth = camera._frames(rgb, depth_msg)
        if depth is None or depth.ndim != 2 or depth_msg.encoding not in ('16UC1', 'mono16'):
            return OUT_RUNNING
        sign = camera._bbox_to_base(box, depth, rgb=rgb)
        if (sign is None or not sign.get('tf_valid')
                or not all(math.isfinite(sign[key]) for key in ('forward', 'lateral'))):
            return OUT_RUNNING
        try:
            ctx.warehouse_alignment = ctx.warehouse_approach.alignment_pose(
                (sign['forward'], sign['lateral']), pose)
        except (ValueError, TransformException) as exc:
            ctx.last_error = f'APPROACH_WAREHOUSE_SIGN: {exc}'
            return OUT_RUNNING
        self._node.get_logger().info(
            f'[APPROACH_WAREHOUSE_SIGN] {label} 墙线对齐点 {ctx.warehouse_alignment}')
        return OUT_RUNNING

    def reset_align(self, ctx):
        ctx.place_step = 0
        if ctx.warehouse_approach is not None and not ctx.dry_run:
            ctx.warehouse_approach.reset()

    def handle_align_warehouse(self, ctx):
        """Move the final few centimetres along the fitted wall normal."""
        if ctx.dry_run:
            return OUT_SUCCEEDED
        if ctx.warehouse_approach is None:
            ctx.last_error = 'ALIGN_WAREHOUSE: lidar approach unavailable'
            return OUT_ABORTED

        result = ctx.warehouse_approach.tick()
        if result.success:
            return OUT_SUCCEEDED
        if result.message == 'running':
            return OUT_RUNNING
        ctx.last_error = f'ALIGN_WAREHOUSE: {result.message}'
        return OUT_RETRY

    def handle_place_cube(self, ctx):
        """Resume the current motion or gripper step on a retry."""
        if ctx.dry_run:
            return OUT_SUCCEEDED
        if ctx.arm is None:
            ctx.last_error = 'PLACE_CUBE: arm unavailable'
            return OUT_ABORTED

        poses = {0: 'drop', 2: 'box_2_raise', 3: 'navigation'}
        if ctx.place_step == 1:
            # The arm stays down while we retry opening or wait for feedback.
            result = ctx.arm.set_gripper(open=True)
            if not ctx.arm.wait_release_done():
                ctx.last_error = (f'PLACE_CUBE: {result.message}' if not result.success
                                  else 'PLACE_CUBE: gripper opening unconfirmed')
                return OUT_RETRY
        else:
            outcome = self._arm_pose(ctx, poses[ctx.place_step], feedback_first=True)
            if outcome != OUT_SUCCEEDED:
                return OUT_RETRY

        ctx.place_step += 1
        return OUT_SUCCEEDED if ctx.place_step == 4 else OUT_RUNNING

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
        res = ctx.nav.go_to('parking', behavior_tree=_navigation_tree('parking'))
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
        message = '任务结束'
        self._node.get_logger().info(f'[PARKED] {message}')
        if ctx.missed_pickups:
            points = '、'.join(str(idx + 1) for idx in sorted(ctx.missed_pickups))
            self._node.get_logger().warn(f'[PARKED] 未完成取物点 {points}')
        if ctx.tts is not None:
            ctx.tts.speak(message)
        return OUT_SUCCEEDED
