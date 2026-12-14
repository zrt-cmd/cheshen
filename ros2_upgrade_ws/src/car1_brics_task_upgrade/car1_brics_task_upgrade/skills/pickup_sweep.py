"""Clearance observation followed by an arm-only pan/tilt depth scan for pickup."""

from collections import deque
from enum import Enum, auto
import math
import time

import numpy as np

from .base_skill import SkillResult
from .cube_skill import CubeTopSampler
from ..utils.pickup_geometry import depth_observation, stable_cubes


class Phase(Enum):
    CLEARANCE = auto()
    ARM_SCAN = auto()


class ExtensionClearance:
    """Accumulate low obstacle and visible floor evidence around the arm's reach.

    Coordinates are relative to the base at the start of the sweep. The tested
    corridor covers the recorded extended wrist/front fingers outside the chassis.
    """

    FLOOR_Z_M = -.029
    _X_CELLS = (.23, .27, .31, .35, .39)
    _Y_CELLS = (-.045, 0., .045)

    # 净空判据：单帧不再直接判死，连续帧确认，并按几何来源分类，避免把
    # 目标方块、地面标定偏差或机械臂自身判成障碍。
    _ABOVE_MIN_POINTS = 4
    _CONFIRM_FRAMES = 2
    _MIN_CAM_DIST_M = .18        # 距相机更近的点视为自车/机械臂
    _TARGET_FRONT = (.22, .38)   # 取物框内的目标方块
    _TARGET_SIDE_M = .09
    _TARGET_Z = (.005, .07)
    _TARGET_SPAN_FRONT_M = .12
    _TARGET_SPAN_SIDE_M = .10
    _FLOOR_SPAN_FRONT_M = .06    # 横跨一段走廊、z 随 front 线性变化 → 地面/标定偏差
    _FLOOR_FIT_RESID_M = .006
    _FLOOR_MAX_SLOPE = .30

    def __init__(self, origin):
        self.origin = origin
        self.floor = set()
        self.blocked = False
        self.target_present = False
        self.floor_like = False
        self.near_arm_last = 0
        self.near_arm_total = 0
        self.last_report = 'no depth evidence yet'
        self._blocked_frames = 0
        self._target_frames = 0
        self._floor_frames = 0

    def observe(self, points, odom_pose, camera_origin=None):
        if len(points) == 0:
            return
        ox, oy, yaw = self.origin
        cx, cy, cyaw = odom_pose
        h = cyaw - yaw
        c, s = math.cos(h), math.sin(h)
        u, v = math.cos(yaw), math.sin(yaw)
        x, y, z = points.T
        front = x * c - y * s + (cx - ox) * u + (cy - oy) * v
        side = x * s + y * c - (cx - ox) * v + (cy - oy) * u
        corridor = (front >= .205) & (front <= .425) & (np.abs(side) <= .08)

        near_arm = np.zeros(len(points), dtype=bool)
        if camera_origin is not None:
            cam = np.asarray(camera_origin, dtype=float)
            near_arm = np.linalg.norm(points - cam, axis=1) < self._MIN_CAM_DIST_M
            self.near_arm_last = int(np.count_nonzero(near_arm & corridor))
            self.near_arm_total += self.near_arm_last
        else:
            self.near_arm_last = 0

        usable = corridor & ~near_arm
        above = usable & (z >= self.FLOOR_Z_M + .018) & (z <= .19)
        ground = usable & (np.abs(z - self.FLOOR_Z_M) <= .013)
        for xi in self._X_CELLS:
            for yi in self._Y_CELLS:
                if np.count_nonzero(ground & (np.abs(front - xi) <= .024)
                                    & (np.abs(side - yi) <= .026)) >= 2:
                    self.floor.add((xi, yi))

        n_above = int(np.count_nonzero(above))
        if n_above < self._ABOVE_MIN_POINTS:
            self._blocked_frames = self._target_frames = self._floor_frames = 0
            self.last_report = (
                f'above={n_above} near_arm={self.near_arm_last}/{self.near_arm_total} '
                f'floor_cells={len(self.floor)}/{len(self._X_CELLS) * len(self._Y_CELLS)}')
            return

        fp, sp, zp = front[above], side[above], z[above]
        front_span = float(np.percentile(fp, 95) - np.percentile(fp, 5))
        side_span = float(np.percentile(sp, 95) - np.percentile(sp, 5))
        target = ((fp >= self._TARGET_FRONT[0]) & (fp <= self._TARGET_FRONT[1])
                  & (np.abs(sp) <= self._TARGET_SIDE_M)
                  & (zp >= self._TARGET_Z[0]) & (zp <= self._TARGET_Z[1]))
        n_target = int(np.count_nonzero(target))
        target_like = (n_target >= self._ABOVE_MIN_POINTS
                       and n_target >= .6 * n_above
                       and front_span <= self._TARGET_SPAN_FRONT_M
                       and side_span <= self._TARGET_SPAN_SIDE_M)

        floor_like_frame = False
        if not target_like and n_above >= 8 and front_span >= self._FLOOR_SPAN_FRONT_M:
            try:
                slope, offset = np.polyfit(fp, zp, 1)
                residual = np.abs(zp - (slope * fp + offset))
                floor_like_frame = (abs(float(slope)) <= self._FLOOR_MAX_SLOPE
                                    and float(np.median(residual)) <= self._FLOOR_FIT_RESID_M
                                    and float(zp.max() - zp.min()) <= .04)
            except Exception:
                floor_like_frame = False

        # 连续帧确认；最后一类确认结果为准（机器人静止，分类应稳定）。
        if target_like:
            self._target_frames += 1
            self._blocked_frames = 0
            self._floor_frames = 0
            if self._target_frames >= self._CONFIRM_FRAMES:
                self.target_present = True
                self.blocked = False
                self.floor_like = False
        elif floor_like_frame:
            self._floor_frames += 1
            self._blocked_frames = 0
            self._target_frames = 0
            if self._floor_frames >= self._CONFIRM_FRAMES:
                self.floor_like = True
                self.blocked = False
                self.target_present = False
        else:
            self._blocked_frames += 1
            self._target_frames = 0
            self._floor_frames = 0
            if self._blocked_frames >= self._CONFIRM_FRAMES:
                self.blocked = True
                self.target_present = False
                self.floor_like = False

        self.last_report = (
            f'above={n_above} target={n_target}/{n_above} '
            f'front=[{float(fp.min()):.3f},{float(np.median(fp)):.3f},{float(fp.max()):.3f}] '
            f'side=[{float(sp.min()):+.3f},{float(sp.max()):+.3f}] '
            f'z=[{float(zp.min()):+.3f},{float(np.median(zp)):+.3f},{float(zp.max()):+.3f}] '
            f'span=({front_span:.3f},{side_span:.3f}) '
            f'floor_cells={len(self.floor)}/{len(self._X_CELLS) * len(self._Y_CELLS)} '
            f'near_arm={self.near_arm_last}/{self.near_arm_total} '
            f'class={"target" if target_like else ("floor" if floor_like_frame else "obstacle")}')

    def report(self):
        return self.last_report

    @property
    def clear(self):
        return not self.blocked and len(self.floor) == len(self._X_CELLS) * len(self._Y_CELLS)


class PickupSweep:
    """Hold the chassis still: check clearance, then scan the front with the arm."""

    # 现场采集验证过的网格：先正前方一列（6 个俯仰），再左右交替展开。
    # 相机 H-FOV≈56°、V-FOV≈44°，15° pan / 15~25° tilt 已有足够重叠。
    SCAN_PANS = (0., 15., -15., 30., -30., 45., -45., 60., -60.)
    SCAN_TILTS = (-5., 10., -20., 25., -35., -50.)
    SCAN_SETTLE_S = .4
    SCAN_VIEW_TIMEOUT_S = 3.0
    VIEW_RETRY_S = 5.0

    def __init__(self, node, origin):
        self.node = node
        self.origin = origin
        self.clearance = ExtensionClearance(origin)
        self.phase = Phase.CLEARANCE
        self.arm_ready = False
        self.view_started = False
        self.frames = deque(maxlen=6)
        self.frames_seen = 0
        self.last_stamp = 0
        self.not_before = 0.
        self.wait_until = 0.
        self._clearance_log_at = 0.0

        # ARM_SCAN 状态
        self.scan_views = [(pan, tilt) for pan in self.SCAN_PANS
                           for tilt in self.SCAN_TILTS]
        self.scan_index = 0
        self.scan_frames = []
        self.scan_moved = False
        self.scan_observed = False
        self.scan_exhausted = False

    def after_cancel(self):
        self.view_started = False
        self.scan_moved = False
        self.scan_observed = False
        self._clearance_log_at = 0.0

    def _begin_view(self, dwell=0.):
        now = time.monotonic()
        self.not_before = now + dwell
        self.wait_until = now + self.VIEW_RETRY_S
        self.last_stamp = self.node.get_clock().now().nanoseconds
        self.frames.clear()
        self.frames_seen = 0
        self.view_started = True

    def _observe(self, ctx, *, find_cubes, check_clearance):
        camera = ctx.cube_locate.camera
        view = camera.fresh_view(self.last_stamp + 85_000_000)
        if view is None or camera.intrinsics is None:
            return
        rgb, depth_msg, transform = view
        stamp = CubeTopSampler._stamp(rgb)
        nav_frame = 'map' if find_cubes else 'odom'
        pose = ctx.nav.read_pose(nav_frame, stamp_ns=stamp)
        odom = ctx.nav.read_pose('odom', stamp_ns=stamp) if check_clearance else None
        if pose is None or (check_clearance and odom is None):
            return
        self.last_stamp = stamp
        if depth_msg.encoding not in ('16UC1', 'mono16'):
            return
        _, depth = camera._frames(rgb, depth_msg)
        if depth is None or depth.ndim != 2:
            return
        if check_clearance:
            points = camera.points_in_base(depth, transform, stride=4)
            t = transform.translation
            self.clearance.observe(points, odom,
                                   camera_origin=(t.x, t.y, t.z))
            if not find_cubes and len(points):
                self.frames_seen += 1
        if not find_cubes:
            return
        candidates = depth_observation(depth, camera.intrinsics, transform)
        if candidates is None:
            return
        c, s = math.cos(pose[2]), math.sin(pose[2])
        self.frames.append([
            (float(pose[0] + x*c - y*s), float(pose[1] + x*s + y*c), float(z))
            for x, y, z in candidates
        ])
        self.frames_seen += 1

    def _observe_scan(self, ctx):
        """Capture one depth frame for the current arm view and record candidates."""
        camera = ctx.cube_locate.camera
        view = camera.fresh_view(self.last_stamp + 85_000_000)
        if view is None or camera.intrinsics is None:
            return False
        rgb, depth_msg, transform = view
        stamp = CubeTopSampler._stamp(rgb)
        pose = ctx.nav.read_pose('map', stamp_ns=stamp)
        if pose is None:
            return False
        if depth_msg.encoding not in ('16UC1', 'mono16'):
            return False
        _, depth = camera._frames(rgb, depth_msg)
        if depth is None or depth.ndim != 2:
            return False
        self.last_stamp = stamp
        candidates = depth_observation(depth, camera.intrinsics, transform)
        points = []
        if candidates is not None:
            c, s = math.cos(pose[2]), math.sin(pose[2])
            points = [(float(pose[0] + x*c - y*s), float(pose[1] + x*s + y*c), float(z))
                      for x, y, z in candidates]
        self.scan_frames.append(points)
        self.scan_observed = True
        self.node.get_logger().info(
            f'[SEARCH_PICKUP] ARM_SCAN 视角 {self.scan_index + 1} 深度候选 {len(points)}')
        return True

    def _candidates(self, excluded, frames=None):
        frames = self.frames if frames is None else frames
        return [tuple(point) for point in stable_cubes(frames)
                if all(math.dist(point[:2], old[:2]) >= .08 for old in excluded)]

    def _scan_candidates(self, excluded):
        """Use the depth position from the current view directly (one hit is enough)."""
        if not self.scan_frames:
            return []
        return [tuple(point) for point in self.scan_frames[-1]
                if all(math.dist(point[:2], old[:2]) >= .08 for old in excluded)]

    def _start_phase(self, phase):
        self.phase = phase
        self.arm_ready = False
        self.view_started = False
        self._clearance_log_at = 0.0
        if phase is Phase.ARM_SCAN:
            self.scan_index = 0
            self.scan_frames = []
            self.scan_moved = False
            self.scan_observed = False
            self.scan_exhausted = False
        self.node.get_logger().info(f'[SEARCH_PICKUP] {phase.name}')
        return SkillResult.running()

    def _log_clearance(self):
        """Throttled diagnostic so a failed clearance is explainable after the run."""
        now = time.monotonic()
        if now - self._clearance_log_at < 1.0:
            return
        self._clearance_log_at = now
        self.node.get_logger().info(
            f'[SEARCH_PICKUP] CLEARANCE {self.clearance.report()}')

    def _retry_view(self):
        self.wait_until = time.monotonic() + self.VIEW_RETRY_S
        return SkillResult.fail('等待当前角度的新 RGB-D 和对应 TF，重试同一角度')

    def _clearance_tick(self, ctx, move_arm, excluded):
        if not self.arm_ready:
            if not move_arm('located_item'):
                return SkillResult.fail('净空观察姿态未到位，重试摆臂')
            self.arm_ready = True
        if not self.view_started:
            self._begin_view()
        self._observe(ctx, find_cubes=True, check_clearance=True)
        self._log_clearance()
        candidates = self._candidates(excluded)
        if candidates:
            self.node.get_logger().info('[SEARCH_PICKUP] 净空观察发现方块，进入抓取复核')
            return SkillResult.ok(candidates)
        if self.clearance.target_present:
            self.node.get_logger().info(
                '[SEARCH_PICKUP] 净空观测：疑似目标方块，开始机械臂扫描 '
                + self.clearance.report())
            return self._start_phase(Phase.ARM_SCAN)
        if self.clearance.floor_like:
            self.node.get_logger().info(
                '[SEARCH_PICKUP] 净空观测：疑似地面/标定偏差，开始机械臂扫描 '
                + self.clearance.report())
            return self._start_phase(Phase.ARM_SCAN)
        if self.clearance.clear:
            return self._start_phase(Phase.ARM_SCAN)
        if time.monotonic() >= self.wait_until:
            report = self.clearance.report()
            if self.clearance.blocked:
                self.clearance = ExtensionClearance(self.origin)
                return SkillResult.fail(
                    f'机械臂前伸区域有物体，稍后重新确认净空（{report}）')
            return SkillResult.fail(
                f'无法确认伸臂路径净空，重新采集观察数据（{report}）')
        return SkillResult.running()

    def _scan_advance(self):
        self.scan_index += 1
        self.scan_moved = False
        self.scan_observed = False
        if self.scan_index >= len(self.scan_views):
            self.scan_exhausted = True
            return SkillResult.fail('机械臂前场扫描已覆盖全部角度，本轮无方块')
        return SkillResult.running()

    def _scan_tick(self, ctx, move_arm, excluded):
        if not self.scan_moved:
            pan, tilt = self.scan_views[self.scan_index]
            if not move_arm('pickup_search_final', pan_deg=pan, tilt_deg=tilt):
                return SkillResult.fail('搜索姿态未到位，重试摆臂')
            self.scan_moved = True
            self.scan_observed = False
            self._begin_view(self.SCAN_SETTLE_S)
            self.wait_until = time.monotonic() + self.SCAN_VIEW_TIMEOUT_S
            self.node.get_logger().info(
                f'[SEARCH_PICKUP] ARM_SCAN {self.scan_index + 1}/{len(self.scan_views)} '
                f'pan={pan:+.0f}° tilt={tilt:+.0f}°')
        if not self.scan_observed:
            if time.monotonic() < self.not_before:
                return SkillResult.running()
            if not self._observe_scan(ctx):
                if time.monotonic() >= self.wait_until:
                    pan, tilt = self.scan_views[self.scan_index]
                    self.node.get_logger().warn(
                        f'[SEARCH_PICKUP] ARM_SCAN 视角超时跳过 '
                        f'pan={pan:+.0f}° tilt={tilt:+.0f}°')
                    return self._scan_advance()
                return SkillResult.running()
        candidates = self._scan_candidates(excluded)
        if candidates:
            return SkillResult.ok(candidates)
        return self._scan_advance()

    def tick(self, ctx, move_arm, excluded):
        if self.phase is Phase.CLEARANCE:
            return self._clearance_tick(ctx, move_arm, excluded)
        if self.phase is Phase.ARM_SCAN:
            return self._scan_tick(ctx, move_arm, excluded)
        return SkillResult.fail(f'未知搜索阶段 {self.phase}')
