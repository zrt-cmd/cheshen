"""Normal-height clearance observation followed by the two pickup sweeps."""

from collections import deque
from enum import Enum, auto
import math
import time

import numpy as np

from .base_skill import SkillResult
from .cube_skill import CubeTopSampler
from ..utils.geo_utils import wrap_pi
from ..utils.pickup_geometry import depth_observation, stable_cubes


class Phase(Enum):
    NORMAL_VIEW = auto()
    CHECK_360 = auto()
    CLEARANCE = auto()
    FINAL_SWEEP = auto()


class ExtensionClearance:
    """Accumulate low obstacle and visible floor evidence around the arm's reach.

    Coordinates are relative to the base at the start of the sweep. The tested
    corridor covers the recorded extended wrist/front fingers outside the chassis.
    """

    FLOOR_Z_M = -.029
    _X_CELLS = (.23, .27, .31, .35, .39)
    _Y_CELLS = (-.045, 0., .045)

    def __init__(self, origin):
        self.origin = origin
        self.floor = set()
        self.blocked = False

    def observe(self, points, odom_pose):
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
        above = corridor & (z >= self.FLOOR_Z_M + .018) & (z <= .19)
        if np.count_nonzero(above) >= 4:
            self.blocked = True
        ground = corridor & (np.abs(z - self.FLOOR_Z_M) <= .013)
        for xi in self._X_CELLS:
            for yi in self._Y_CELLS:
                if np.count_nonzero(ground & (np.abs(front - xi) <= .024)
                                    & (np.abs(side - yi) <= .026)) >= 2:
                    self.floor.add((xi, yi))

    @property
    def clear(self):
        return not self.blocked and len(self.floor) == len(self._X_CELLS) * len(self._Y_CELLS)


class PickupSweep:
    """Hold the arm fixed for each sweep and advance only after valid observations."""

    CHECK_TURN_RAD = math.tau
    CHECK_TIMEOUT_S = 18.
    CHECK_SETTLE_S = .6
    FINAL_HEADINGS = (0, 30, 60, 90, 60, 30, 0, -30, -60, -90)
    HEADING_TOL_RAD = math.radians(2.5)
    FINAL_DWELL_S = 1.5
    VIEW_RETRY_S = 5.0

    def __init__(self, node, origin):
        self.node = node
        self.origin = origin
        self.clearance = ExtensionClearance(origin)
        self.phase = Phase.NORMAL_VIEW
        self.headings = deque()
        self.arm_ready = False
        self.check_turn_done = False
        self.spin_angle = None
        self.pending_cubes = None
        self.view_started = False
        self.settling_turn = False
        self.frames = deque(maxlen=6)
        self.frames_seen = 0

    def after_cancel(self):
        self.spin_angle = None
        self.view_started = False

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
            self.clearance.observe(points, odom)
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

    def _candidates(self, excluded):
        return [tuple(point) for point in stable_cubes(self.frames)
                if all(math.dist(point[:2], old[:2]) >= .08 for old in excluded)]

    def _start_phase(self, phase, headings=()):
        self.phase = phase
        self.headings = deque(headings)
        self.arm_ready = False
        self.spin_angle = None
        self.view_started = False
        self.settling_turn = False
        self.node.get_logger().info(f'[SEARCH_PICKUP] {phase.name}')
        return SkillResult.running()

    def _retry_view(self):
        self.wait_until = time.monotonic() + self.VIEW_RETRY_S
        return SkillResult.fail('等待当前角度的新 RGB-D 和对应 TF，重试同一角度')

    def _check_circle(self, ctx, excluded):
        self._observe(ctx, find_cubes=True, check_clearance=True)
        if self.check_turn_done and time.monotonic() < self.not_before:
            return SkillResult.running()
        candidates = self._candidates(excluded)
        if candidates:
            if not ctx.nav.is_active():
                return SkillResult.ok(candidates)
            self.pending_cubes = candidates
            ctx.nav.cancel_async()
            return SkillResult.running()

        if not self.check_turn_done:
            result = ctx.nav.spin(self.CHECK_TURN_RAD, timeout=self.CHECK_TIMEOUT_S)
            if result.message == 'running':
                return result
            if not result.success:
                return result
            self.check_turn_done = True
            self._begin_view(self.CHECK_SETTLE_S)
            self.node.get_logger().info('[SEARCH_PICKUP] 360° 已扫完，等待车身停稳')
            return SkillResult.running()

        center = ctx.nav.read_pose('odom')
        if center is None or self.frames_seen < 3:
            if time.monotonic() >= self.wait_until:
                return self._retry_view()
            return SkillResult.running()
        # Clearance evidence applies to the footprint where it was collected.
        if (math.dist(center[:2], self.origin[:2]) > .015
                or abs(wrap_pi(center[2] - self.origin[2])) > self.HEADING_TOL_RAD):
            self.clearance = ExtensionClearance(center)
        self.origin = center
        return self._start_phase(Phase.CLEARANCE)

    def tick(self, ctx, move_arm, excluded):
        if self.pending_cubes is not None:
            if ctx.nav.is_active():
                ctx.nav.cancel_async()
                return SkillResult.running()
            return SkillResult.ok(self.pending_cubes)

        if self.phase is Phase.NORMAL_VIEW:
            if not self.view_started:
                self._begin_view()
            self._observe(ctx, find_cubes=False, check_clearance=True)
            if self.frames_seen >= 2:
                return self._start_phase(Phase.CHECK_360)
            if time.monotonic() >= self.wait_until:
                return self._retry_view()
            return SkillResult.running()

        if self.phase is Phase.CLEARANCE:
            if not self.arm_ready:
                if not move_arm('located_item'):
                    return SkillResult.fail('净空观察姿态未到位，重试摆臂')
                self.arm_ready = True
            if not self.view_started:
                self._begin_view()
            self._observe(ctx, find_cubes=False, check_clearance=True)
            if self.clearance.blocked:
                self.clearance = ExtensionClearance(self.origin)
                return SkillResult.fail('机械臂前伸区域有物体，稍后重新确认净空')
            if self.clearance.clear:
                return self._start_phase(Phase.FINAL_SWEEP, self.FINAL_HEADINGS)
            if time.monotonic() >= self.wait_until:
                return SkillResult.fail('无法确认伸臂路径净空，重新采集观察数据')
            return SkillResult.running()

        is_check = self.phase is Phase.CHECK_360
        dwell = self.CHECK_SETTLE_S if is_check and self.check_turn_done else 0.
        if not is_check:
            dwell = self.FINAL_DWELL_S
        if not self.arm_ready:
            if not move_arm('pickup_search_check' if is_check else 'pickup_search_final'):
                return SkillResult.fail('搜索姿态未到位，重试摆臂')
            self.arm_ready = True

        if not self.view_started:
            self._begin_view(dwell)

        if is_check:
            return self._check_circle(ctx, excluded)

        if not self.headings:
            return SkillResult.fail('搜索角度已扫完，本轮无方块')

        if self.spin_angle is not None:
            result = ctx.nav.spin(self.spin_angle, timeout=9.)
            if result.message == 'running':
                return SkillResult.running()
            self.spin_angle = None
            self.settling_turn = True
            self._begin_view(self.FINAL_DWELL_S)
            if not result.success:
                self.settling_turn = False
                return SkillResult.fail(result.message)
            return SkillResult.running()

        if self.settling_turn:
            self._observe(ctx, find_cubes=True, check_clearance=False)
            if time.monotonic() < self.not_before:
                return SkillResult.running()
            if self.frames_seen < 3:
                if time.monotonic() >= self.wait_until:
                    return self._retry_view()
                return SkillResult.running()
            candidates = self._candidates(excluded)
            if candidates:
                return SkillResult.ok(candidates)
            # Each planned heading gets one commanded move and one observation.
            # Use the measured heading to calculate the next increment after settling.
            self.headings.popleft()
            self.settling_turn = False
            self._begin_view(self.FINAL_DWELL_S)
            return SkillResult.running()

        pose = ctx.nav.read_pose('odom')
        if pose is None:
            if time.monotonic() >= self.wait_until:
                return self._retry_view()
            return SkillResult.running()
        target_yaw = self.origin[2] + math.radians(self.headings[0])
        error = wrap_pi(target_yaw - pose[2])
        if abs(error) > self.HEADING_TOL_RAD:
            limit = math.pi / 6
            self.spin_angle = max(-limit, min(limit, error))
            self.node.get_logger().info(
                f'[SEARCH_PICKUP] {self.phase.name}：转 {math.degrees(self.spin_angle):+.1f}°，'
                f'目标相对方向 {self.headings[0]:+d}°')
            return SkillResult.running()

        self._observe(ctx, find_cubes=True, check_clearance=False)
        if time.monotonic() < self.not_before:
            return SkillResult.running()
        candidates = self._candidates(excluded)
        if candidates:
            return SkillResult.ok(candidates)
        if self.frames_seen >= 3:
            self.headings.popleft()
            self._begin_view(self.FINAL_DWELL_S)
        elif time.monotonic() >= self.wait_until:
            return self._retry_view()
        return SkillResult.running()
