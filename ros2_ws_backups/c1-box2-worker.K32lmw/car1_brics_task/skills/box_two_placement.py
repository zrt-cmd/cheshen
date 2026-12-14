"""B warehouse approach. Each drive segment ends before the next visual check."""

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
    _FEEDBACK_RECOVERY_S = .8

    def __init__(self, node, frame_align):
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import LaserScan
        from rclpy.qos import qos_profile_sensor_data

        self._node = node
        self._alignment = frame_align
        self._loc = frame_align._loc
        self._scan = None
        self._odom = None
        self._scan_sub = node.create_subscription(
            LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)
        self._odom_sub = node.create_subscription(
            Odometry, '/odom_raw', self._on_odom, qos_profile_sensor_data)
        self.reset()

    def _on_scan(self, msg):
        self._scan = (time.monotonic(), msg)

    def _on_odom(self, msg):
        self._odom = (time.monotonic(), msg)

    def reset(self):
        self._phase = 'wide'
        self._view_ready = False
        self._view_since = 0
        self._view_deadline = 0.0
        self._last_image = 0
        self._pending = None
        self._track = []
        self._travel = None
        self._origin_wall = None
        self._anchor = None
        self._verified = None
        self._last_error = ''
        self._feedback_paused_at = None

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

    def _observe(self, wall):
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
            self._pending = (rgb, dep, stamp, time.monotonic() + .40)
        rgb, dep, stamp, deadline = self._pending
        if not loc._tf_buffer.can_transform(loc._base_frame, loc._cam_frame, stamp):
            if time.monotonic() > deadline:
                self._pending = None
                self._track.clear()
                self._last_error = 'camera transform missing at RGB timestamp'
            return None
        self._pending = None
        if not self._stamp_fresh(rgb.header.stamp, .75):
            self._track.clear()
            return None
        frame, depth = loc._frames(rgb, dep)
        if frame is None or depth is None:
            self._track.clear()
            return None
        tr = loc._tf_buffer.lookup_transform(loc._base_frame, loc._cam_frame, stamp).transform
        t, q = tr.translation, tr.rotation
        box = find_box(frame, depth, loc._cam_info, (t.x,t.y,t.z),
                       (q.x,q.y,q.z,q.w), wall, self._phase)
        if box is None:
            self._track.clear()
            self._last_error = f'2号框 {self._phase} 视角未找到匹配边线'
            return None
        if self._track and math.dist(self._track[0].center, box.center) > .023:
            self._track.clear()
        self._track.append(box)
        if len(self._track) < 3:
            return None
        return BoxBounds(*(median(getattr(item, key) for item in self._track)
                           for key in ('near','far','right','left')))

    def _begin_drive(self, wall, travel):
        if not .02 <= travel <= .245 or wall-travel < .395:
            raise ValueError('forward correction outside the measured approach range')
        self._travel = (wall, travel, self._odom_pose(stopped=True), time.monotonic())
        self._node.get_logger().info(f'[box 2] {self._phase} approach {travel:.3f} m')

    def _drive(self, wall):
        start_wall, travel, (x0,y0,yaw0), start = self._travel
        x, y, yaw = self._odom_pose()
        measured = start_wall-wall
        if (self._origin_wall-wall > .53 or math.dist((x,y),(x0,y0)) > travel+.065
                or abs(math.remainder(yaw-yaw0, 2*math.pi)) > .07):
            raise ValueError('approach travel or heading exceeded limit')
        if measured >= travel-.006:
            self._alignment.stop()
            if math.dist((x,y),(x0,y0)) < .60*travel:
                raise ValueError('lidar and chassis travel disagree')
            self._travel = None
            self._phase = {'wide':'middle', 'middle':'close'}[self._phase]
            self._view_ready = False
            self._track.clear()
            return SkillResult.running()
        if time.monotonic()-start > travel/.035+1.3:
            raise ValueError('approach timed out')
        command = Twist()
        command.linear.x = min(.057, max(.042, (travel-measured)*.7))
        self._alignment._cmd_pub.publish(command)
        return SkillResult.running()

    def _tick(self, arm):
        if self._loc is None or self._loc._tf_buffer is None:
            raise ValueError('warehouse camera TF unavailable')
        if self._travel is not None:
            return self._drive(self._front_wall())

        self._alignment.stop()
        # The last zero command takes one odometry report to settle.
        try:
            pose = self._odom_pose(stopped=True)
        except StaleFeedback:
            raise
        except ValueError:
            return SkillResult.running()
        if not self._view_ready:
            name = {'wide':'box_2_observe','middle':'box_2_middle',
                    'close':'located_white_box'}[self._phase]
            result = arm.set_pose(name)
            if not result.success:
                return result
            if not arm.wait_pose_done(name, require_feedback=True):
                raise ValueError(f'arm did not confirm {name}')
            self._view_since = self._node.get_clock().now().nanoseconds
            self._view_deadline = time.monotonic() + 6.0
            self._last_error = '未收到同步 RGB-D 和 TF'
            self._view_ready = True
            return SkillResult.running()
        if time.monotonic() > self._view_deadline:
            raise ValueError(self._last_error)
        wall = self._front_wall()
        if self._phase == 'wide' and not .77 <= wall <= .98:
            raise ValueError('B warehouse observation point is outside the calibrated range')
        box = self._observe(wall)
        if box is None:
            return SkillResult.running()
        x, y = box.center
        if abs(y) > .065 or (self._anchor is not None and abs(y-self._anchor) > .055):
            raise ValueError('2号框横向偏差超出已验证范围')
        if self._phase == 'wide':
            self._origin_wall = wall
            self._anchor = y
            self._begin_drive(wall, min(.22, (x-self._TCP_X)/2))
        elif self._phase == 'middle':
            self._begin_drive(wall, x-self._TCP_X)
        else:
            if not .390 <= wall <= .49 or not box.contains(self._TCP_X, 0, self._DROP_MARGIN):
                raise ValueError('预测投放点不在2号框的安全内区')
            self._verified = (box, pose, time.monotonic())
            self._node.get_logger().info(f'[box 2] verified center ({x:.3f}, {y:.3f}) m')
            return SkillResult.ok()
        return SkillResult.running()

    def tick(self, arm):
        check_mission_stop(self._node)
        try:
            result = self._tick(arm)
        except StaleFeedback as exc:
            self._alignment.stop()
            self._track.clear()
            self._pending = None
            now = time.monotonic()
            if self._feedback_paused_at is None:
                self._feedback_paused_at = now
                self._node.get_logger().warning(f'[box 2] stopped for fresh feedback: {exc}')
            if now - self._feedback_paused_at >= self._FEEDBACK_RECOVERY_S:
                return SkillResult.fail(str(exc))
            return SkillResult.running()
        except ValueError as exc:
            self._alignment.stop()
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
        box, (x0,y0,yaw0), checked_at = self._verified
        try:
            x, y, yaw = self._odom_pose(stopped=True)
            if (time.monotonic()-checked_at > 10 or math.dist((x,y),(x0,y0)) > .012
                    or abs(math.remainder(yaw-yaw0, 2*math.pi)) > .025):
                return SkillResult.fail('落点复核后底盘移动或定位过期')
            tf = self._loc._tf_buffer.lookup_transform('base_link','tcp_link',Time())
            if not self._stamp_fresh(tf.header.stamp, .60):
                return SkillResult.fail('夹爪位姿反馈过期')
            p = tf.transform.translation
            if not .015 < p.z < .10 or not box.contains(p.x, p.y, self._DROP_MARGIN):
                return SkillResult.fail('夹爪实际落点不在2号框安全内区')
        except Exception as exc:
            return SkillResult.fail(f'无法复核2号框落点: {exc}')
        return SkillResult.ok()
