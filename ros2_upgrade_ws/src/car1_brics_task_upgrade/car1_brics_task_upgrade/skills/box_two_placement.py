"""Lock a warehouse box before approaching, then track it with lidar and odometry."""

from concurrent.futures import ThreadPoolExecutor
import math
from statistics import median
import time

from geometry_msgs.msg import Twist
from rclpy.time import Time

from .base_skill import SkillResult, check_mission_stop
from .warehouse_box import BoxBounds, find_box
from ..utils.geo_utils import quat_to_yaw


class StaleFeedback(ValueError):
    """A new scan or odometry message is required before continuing."""


class BoxTwoPlacement:
    _TCP_X = .271
    _DROP_MARGIN = .065
    _MIN_CLEARANCE = .36
    _MIN_DROP_WALL = .390
    _MAX_APPROACH = .53
    _FRONT_X = .18  # Forward edge of the configured Nav2 footprint in base_link.
    _FRONT_LINE_MARGIN = .010
    _STOP_MARGIN = .008
    _MAX_COARSE_STEP = .22
    _MAX_FINE_STEP = .03
    _MIN_STEP = .008
    _STOP_SETTLE_S = .25
    _FEEDBACK_RECOVERY_S = .8

    def __init__(self, node, frame_align):
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import LaserScan
        from rclpy.qos import QoSProfile, ReliabilityPolicy

        self._node = node
        self._alignment = frame_align
        self._loc = frame_align._loc
        self._scan = None
        self._odom = None
        self._vision = ThreadPoolExecutor(max_workers=1, thread_name_prefix='box2-vision')
        self._vision_job = None
        latest = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self._scan_sub = node.create_subscription(
            LaserScan, '/scan', self._on_scan, latest)
        self._odom_sub = node.create_subscription(
            Odometry, '/odom_raw', self._on_odom, latest)
        self.reset()

    def _on_scan(self, msg):
        self._scan = (time.monotonic(), msg)

    def _on_odom(self, msg):
        self._odom = (time.monotonic(), msg)

    def reset(self):
        self._view_ready = False
        self._view_since = 0
        self._view_deadline = 0.0
        self._last_image = 0
        self._track = []
        self._discard_observations()
        self._travel = None
        self._locked_frame = None
        self._settle_until = 0.0
        self._verified = None
        self._last_error = ''
        self._feedback_paused_at = None

    def _discard_observations(self):
        self._pending = None
        self._track.clear()
        self._observation_token = object()

    def close(self):
        self._vision.shutdown(wait=False, cancel_futures=True)

    def _fresh(self, sample, topic):
        if sample is None or time.monotonic() - sample[0] > .25:
            raise StaleFeedback(f'{topic} callback feedback unavailable')
        if not self._stamp_fresh(sample[1].header.stamp, .35):
            stamp = Time.from_msg(sample[1].header.stamp).nanoseconds
            age_ms = (self._node.get_clock().now().nanoseconds - stamp) / 1e6
            raise StaleFeedback(f'{topic} timestamp outside freshness limit ({age_ms:.0f} ms)')
        return sample[1]

    def _stamp_fresh(self, stamp, limit):
        ns = Time.from_msg(stamp).nanoseconds
        age = (self._node.get_clock().now().nanoseconds - ns) * 1e-9
        return ns > 0 and -.05 <= age <= limit

    def _odom_pose(self, stopped=False):
        msg = self._fresh(self._odom, "/odom_raw")
        twist = msg.twist.twist
        if stopped and max(abs(twist.linear.x), abs(twist.linear.y),
                           abs(twist.angular.z)) > .005:
            raise ValueError('base is not stationary')
        p = msg.pose.pose.position
        angles = quat_to_yaw(msg.pose.pose.orientation)
        return p.x, p.y, angles

    def _front_wall(self):
        scan = self._fresh(self._scan, "/scan")
        tr = self._loc._tf_buffer.lookup_transform('base_link', scan.header.frame_id, Time()).transform
        x0, y0 = tr.translation.x, tr.translation.y
        rotation = tr.rotation
        if abs(rotation.x) + abs(rotation.y) + abs(rotation.z) > .012:
            raise ValueError('unexpected laser mounting orientation')
        center = []
        corridor = []
        for i, distance in enumerate(scan.ranges):
            if not math.isfinite(distance) or not scan.range_min < distance < scan.range_max:
                continue
            bearing = scan.angle_min + i*scan.angle_increment
            x = x0 + distance*math.cos(bearing)
            y = y0 + distance*math.sin(bearing)
            if x <= x0+.035:
                continue
            if abs(y) < .23:
                corridor.append(x)
            if abs(y) < .12:
                center.append(x)
        if len(center) < 12 or len(corridor) < 25:
            raise ValueError('insufficient forward lidar coverage')
        wall, nearest = median(center), min(corridor)
        if nearest < self._MIN_CLEARANCE or wall-nearest > .065:
            raise ValueError('object in the forward approach corridor')
        return wall

    def _observe(self, wall, pose):
        if self._vision_job is not None:
            job, token, original_wall, original_pose, stamp = self._vision_job
            if not job.done():
                return None
            self._vision_job = None
            if (token is not self._observation_token or abs(wall-original_wall) > .025
                    or math.dist(pose[:2], original_pose[:2]) > .010
                    or abs(math.remainder(pose[2]-original_pose[2], 2*math.pi)) > .035
                    or not self._stamp_fresh(stamp, 1.30)):
                self._track.clear()
                return None
            return self._record_box(job.result())

        loc = self._loc
        if self._pending is None:
            rgb, dep = loc._rgb, loc._depth
            if rgb is None or dep is None or loc._cam_info is None:
                return None
            stamp = Time.from_msg(rgb.header.stamp)
            dep_ns = Time.from_msg(dep.header.stamp).nanoseconds
            if (stamp.nanoseconds <= max(self._view_since, self._last_image)
                    or abs(stamp.nanoseconds - dep_ns) > 85_000_000
                    or not self._stamp_fresh(rgb.header.stamp, .35)
                    or not self._stamp_fresh(dep.header.stamp, .35)):
                return None
            self._last_image = stamp.nanoseconds
            self._pending = (rgb, dep, stamp, time.monotonic() + .55)
        rgb, dep, stamp, deadline = self._pending
        if not loc._tf_buffer.can_transform(loc._base_frame, loc._cam_frame, stamp):
            if time.monotonic() > deadline:
                self._pending = None
                self._track.clear()
                self._last_error = 'camera transform missing at RGB timestamp'
            return None
        self._pending = None
        if not self._stamp_fresh(rgb.header.stamp, .90):
            self._track.clear()
            return None
        frame, depth = loc._frames(rgb, dep)
        if frame is None or depth is None:
            self._track.clear()
            return None
        tr = loc._tf_buffer.lookup_transform(loc._base_frame, loc._cam_frame, stamp).transform
        t, q = tr.translation, tr.rotation
        job = self._vision.submit(find_box, frame, depth, dict(loc._cam_info),
                                  (t.x,t.y,t.z), (q.x,q.y,q.z,q.w), wall, "wide")
        self._vision_job = (job, self._observation_token, wall, pose, rgb.header.stamp)
        return None

    def _record_box(self, box):
        if box is None:
            self._track.clear()
            self._last_error = '未能在观察位连续确认白框四条边'
            return None
        if self._track and math.dist(self._track[0].center, box.center) > .023:
            self._track.clear()
        self._track.append(box)
        if len(self._track) < 3:
            return None
        return BoxBounds(*(median(getattr(item, key) for item in self._track)
                           for key in ('near','far','right','left')))

    def _lock_frame(self, box, pose, wall):
        if abs(box.center[1]) > .065 or not box.right + self._DROP_MARGIN <= 0 <= box.left - self._DROP_MARGIN:
            raise ValueError('夹爪预计落点超出白框横向安全内区')
        self._locked_frame = (box, pose, wall)
        self._node.get_logger().info(
            f'[box 2] locked four edges: near={box.near:.3f}, far={box.far:.3f}, '
            f'right={box.right:.3f}, left={box.left:.3f}, wall={wall:.3f}')

    @staticmethod
    def _project_point(x, y, relative_pose):
        forward, lateral, yaw = relative_pose
        c, s = math.cos(yaw), math.sin(yaw)
        return forward + c*x - s*y, lateral + s*x + c*y

    def _relative_pose(self, pose, wall):
        _, (x0, y0, yaw0), wall0 = self._locked_frame
        x, y, yaw = pose
        dx, dy = x-x0, y-y0
        c, s = math.cos(yaw0), math.sin(yaw0)
        lateral = -s*dx + c*dy
        turn = math.remainder(yaw-yaw0, 2*math.pi)
        advance = wall0-wall
        # Raw odometry integrates the requested velocity. Use the wall
        # distance for forward travel and odometry for lateral offset and yaw.
        if not -.025 <= advance <= self._MAX_APPROACH:
            raise ValueError(f'雷达累计前进距离超限: {advance:.3f} m')
        if abs(lateral) > .035 or abs(turn) > .07:
            raise ValueError(f'白框定位偏离: 横移 {lateral:.3f} m, 转角 {math.degrees(turn):.1f}°')
        return advance, lateral, turn

    def _nose_limit(self, relative_pose):
        _, _, yaw = relative_pose
        # Furthest forward corner of the configured rectangular footprint.
        return self._FRONT_X*math.cos(yaw) + .135*abs(math.sin(yaw))

    def _drive(self, wall):
        start_wall, travel, (x0, y0, _), start = self._travel
        pose = self._odom_pose()
        relative = self._relative_pose(pose, wall)
        box = self._locked_frame[0]
        measured = start_wall - wall
        odom_distance = math.dist(pose[:2], (x0, y0))
        if (wall < self._MIN_DROP_WALL
                or measured > travel + .025 or odom_distance > travel + .045):
            raise ValueError('超过白框前进限位')
        at_line_limit = (
            box.near - relative[0] - self._nose_limit(relative)
            <= self._FRONT_LINE_MARGIN + self._STOP_MARGIN)
        if measured >= travel - .003 or at_line_limit:
            self._alignment.stop()
            self._node.get_logger().info(
                f'[box 2] stopped: target={travel:.3f} m, '
                f'lidar={measured:.3f} m, odom={odom_distance:.3f} m, wall={wall:.3f} m')
            self._travel = None
            self._settle_until = time.monotonic() + self._STOP_SETTLE_S
            return SkillResult.running()
        if time.monotonic() - start > travel / .035 + 1.3:
            raise ValueError('approach timed out')
        command = Twist()
        command.linear.x = min(.057, max(.042, (travel - measured) * .7))
        self._alignment._cmd_pub.publish(command)
        return SkillResult.running()

    def _use_locked_box(self, pose, wall):
        box, _, _ = self._locked_frame
        relative = self._relative_pose(pose, wall)
        x, y = self._project_point(self._TCP_X, 0, relative)
        if not box.right + self._DROP_MARGIN <= y <= box.left - self._DROP_MARGIN:
            raise ValueError('夹爪预计落点超出白框横向安全内区')
        if wall < self._MIN_DROP_WALL:
            raise ValueError('距前方墙面过近')
        if box.contains(x, y, self._DROP_MARGIN):
            self._verified = (relative, pose, time.monotonic())
            self._node.get_logger().info(
                f'[box 2] verified using stored box: wall={wall:.3f} m, '
                f'advance={relative[0]:.3f} m, TCP inside by {x-box.near:.3f} m')
            return SkillResult.ok()
        correction = box.near + self._DROP_MARGIN - x
        if correction <= 0:
            raise ValueError('夹爪预计落点过深，无法继续向前调整')
        limit = min(wall - self._MIN_DROP_WALL,
                    box.near - relative[0] - self._nose_limit(relative) - self._FRONT_LINE_MARGIN,
                    self._MAX_APPROACH - relative[0])
        step = self._MAX_COARSE_STEP if relative[0] < .025 else self._MAX_FINE_STEP
        travel = min(step, max(self._MIN_STEP, correction + self._STOP_MARGIN),
                     limit - self._STOP_MARGIN)
        if travel < self._MIN_STEP:
            raise ValueError('白框近边前没有足够的安全调整距离')
        self._travel = (wall, travel, pose, time.monotonic())
        self._node.get_logger().info(
            f'[box 2] stored-box approach {travel:.3f} m; wall={wall:.3f} m')
        return SkillResult.running()

    def _tick(self, arm):
        if self._loc is None or self._loc._tf_buffer is None:
            raise ValueError('warehouse camera TF unavailable')
        if self._travel is not None:
            return self._drive(self._front_wall())

        self._alignment.stop()
        try:
            pose = self._odom_pose(stopped=True)
        except StaleFeedback:
            raise
        except ValueError:
            return SkillResult.running()
        if time.monotonic() < self._settle_until:
            return SkillResult.running()
        wall = self._front_wall()
        if self._locked_frame is not None:
            return self._use_locked_box(pose, wall)
        if not self._MIN_DROP_WALL <= wall <= .98:
            raise ValueError('warehouse observation point is outside the calibrated approach range')
        if not self._view_ready:
            name = 'box_2_observe'
            result = arm.set_pose(name)
            if not result.success:
                return result
            if not arm.wait_pose_done(name, require_feedback=True):
                raise ValueError(f'arm did not confirm {name}')
            self._discard_observations()
            self._view_since = self._node.get_clock().now().nanoseconds
            self._view_deadline = time.monotonic() + 6.0
            self._last_error = '未收到同步 RGB-D 和 TF'
            self._view_ready = True
            return SkillResult.running()
        if time.monotonic() > self._view_deadline:
            raise ValueError(self._last_error)
        box = self._observe(wall, pose)
        if box is None:
            return SkillResult.running()
        self._lock_frame(box, pose, wall)
        return self._use_locked_box(pose, wall)

    def tick(self, arm):
        check_mission_stop(self._node)
        try:
            result = self._tick(arm)
        except StaleFeedback as exc:
            self._alignment.stop()
            self._discard_observations()
            now = time.monotonic()
            if self._feedback_paused_at is None:
                self._feedback_paused_at = now
                self._node.get_logger().warning(f'[box 2] stopped for fresh feedback: {exc}')
            if now - self._feedback_paused_at >= self._FEEDBACK_RECOVERY_S:
                return SkillResult.fail(str(exc))
            return SkillResult.running()
        except ValueError as exc:
            self._alignment.stop()
            self._node.get_logger().warning(f'[box 2] approach halted: {exc}')
            return SkillResult.fail(str(exc))
        except Exception:
            self._alignment.stop()
            raise
        self._feedback_paused_at = None
        return result

    def check_drop(self):
        """After lowering the arm, require the actual TCP to be inside the
        verified box and verify that the base has stayed stationary.
        """
        if self._verified is None:
            return SkillResult.fail('2号框落点尚未验证')
        relative, (x0,y0,yaw0), checked_at = self._verified
        box = self._locked_frame[0]
        try:
            x, y, yaw = self._odom_pose(stopped=True)
            if (time.monotonic()-checked_at > 10 or math.dist((x,y),(x0,y0)) > .012
                    or abs(math.remainder(yaw-yaw0, 2*math.pi)) > .025):
                return SkillResult.fail('落点复核后底盘移动或定位过期')
            tf = self._loc._tf_buffer.lookup_transform('base_link','tcp_link',Time())
            if not self._stamp_fresh(tf.header.stamp, .60):
                return SkillResult.fail('夹爪位姿反馈过期')
            p = tf.transform.translation
            point = self._project_point(p.x, p.y, relative)
            if not .015 < p.z < .10 or not box.contains(*point, self._DROP_MARGIN):
                return SkillResult.fail('夹爪实际落点不在2号框安全内区')
        except Exception as exc:
            return SkillResult.fail(f'无法复核2号框落点: {exc}')
        return SkillResult.ok()
