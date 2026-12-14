"""Tick-driven lateral alignment of the warehouse white frame in base_link.

Navigation supplies forward position and heading. Only fresh RGB/depth data
transformed by TF may command motion. Limits still require field calibration.
"""
import math
import time

from geometry_msgs.msg import Twist

from .base_skill import SkillResult
from .cube_skill import OpenCVColorLocator


class FrameAlignSkill:
    def __init__(self, node, backend='opencv', cmd_vel_topic='/cmd_vel',
                 target_cx=0.0, tol=0.03, linear_speed=0.08,
                 timeout=10.0, max_travel=0.10, max_frame_age=0.3,
                 stable_frames=3, **loc_kwargs):
        self._node = node
        self._backend = backend
        self._target_cx = float(target_cx)
        self._tol = float(tol)
        self._linear_speed = float(linear_speed)
        self._timeout = float(timeout)
        self._max_travel = float(max_travel)
        self._max_frame_age = float(max_frame_age)
        self._stable_frames = int(stable_frames)
        if not all(math.isfinite(v) and v > 0 for v in (
                self._tol, self._linear_speed, self._timeout,
                self._max_travel, self._max_frame_age)):
            raise ValueError('frame alignment limits must be finite and positive')
        if not math.isfinite(self._target_cx) or self._stable_frames < 1:
            raise ValueError('invalid alignment target or stable_frames')
        self._loc = (OpenCVColorLocator(node, require_tf=True, **loc_kwargs)
                     if backend == 'opencv' else None)
        self._cmd_pub = node.create_publisher(Twist, cmd_vel_topic, 10)
        self._started = self._last_tick = None
        self._last_vy = self._travel = 0.0
        self._stable = 0
        self._last_sample = None
        self._last_error = ''

    def stop(self):
        self._cmd_pub.publish(Twist())
        self._last_vy = 0.0

    def reset(self):
        self.stop()
        self._started = self._last_tick = None
        self._travel = 0.0
        self._stable = 0
        self._last_sample = None
        self._last_error = ''

    def align_once(self):
        if self._loc is None:
            return SkillResult.fail(f'unsupported alignment backend: {self._backend}')
        rgb, depth = self._loc._rgb, self._loc._depth
        if rgb is None or depth is None:
            return SkillResult.fail('white frame camera data unavailable')
        now_ns = self._node.get_clock().now().nanoseconds
        stamps = [m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec
                  for m in (rgb, depth)]
        ages = [(now_ns - stamp) / 1e9 for stamp in stamps]
        if any(stamp <= 0 for stamp in stamps) or any(
                age < -0.05 or age > self._max_frame_age for age in ages):
            return SkillResult.fail('stale or invalid white frame camera timestamps')
        if abs(stamps[0] - stamps[1]) / 1e9 > 0.10:
            return SkillResult.fail('RGB/depth timestamps are not synchronized')
        det = self._loc.detect()
        if det is None or det.get('tf_valid') is not True:
            return SkillResult.fail('white frame not detected with valid base_link TF')
        lateral, forward = det.get('lateral'), det.get('forward')
        if not all(isinstance(v, (float, int)) and math.isfinite(v)
                   for v in (lateral, forward)) or forward <= 0:
            return SkillResult.fail('invalid white frame base_link position')
        return SkillResult.ok({'lateral': lateral, 'forward': forward,
                               'sample': tuple(stamps)})

    def guide_cmd(self, det):
        # base_link y points left: a target to the left requires positive vy.
        error = det['lateral'] - self._target_cx
        cmd = Twist()
        if abs(error) > self._tol:
            cmd.linear.y = math.copysign(self._linear_speed, error)
        return cmd

    def tick(self):
        now = time.monotonic()
        if self._started is None:
            self._started = self._last_tick = now
        self._travel += abs(self._last_vy) * max(0.0, now - self._last_tick)
        self._last_tick = now
        if now - self._started >= self._timeout:
            self.stop()
            return SkillResult.fail('white frame alignment timeout: ' + self._last_error)
        if self._travel >= self._max_travel:
            self.stop()
            return SkillResult.fail('white frame lateral command travel limit reached')
        try:
            observation = self.align_once()
            if not observation.success:
                self._last_error = observation.message
                self._stable = 0
                self.stop()
                return SkillResult.running()
            data = observation.data
            cmd = self.guide_cmd(data)
            if cmd.linear.y == 0.0:
                self.stop()
                if data['sample'] != self._last_sample:
                    self._stable += 1
                self._last_sample = data['sample']
                if self._stable >= self._stable_frames:
                    return SkillResult.ok(data)
                return SkillResult.running()
            self._stable = 0
            self._last_sample = data['sample']
            self._cmd_pub.publish(cmd)
            self._last_vy = cmd.linear.y
            return SkillResult.running()
        except Exception:
            self.stop()
            raise
