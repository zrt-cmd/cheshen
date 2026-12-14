"""Approach a warehouse using forward wall distance in base_link."""
import math
from statistics import median
import time

from geometry_msgs.msg import Twist
from rclpy.time import Time
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

from .base_skill import SkillResult, check_mission_stop
from ..utils.geo_utils import quat_to_yaw


class WarehouseApproach:
    _MIN_WALL = .39
    _FRONT_HALF_WIDTH = .135  # Matches the Nav2 footprint for straight travel.
    _SETTLE_S = .10
    _STOP_LEAD = .005
    _NO_PROGRESS_TIMEOUT = 8.0
    _PROGRESS_DISTANCE = .025
    _SLOW_DOWN_DISTANCE = .12
    _APPROACH_SPEED = .07
    _FINAL_SPEED = .05

    def __init__(self, node, cmd_pub, wall_distance):
        from nav_msgs.msg import Odometry
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import LaserScan

        self._node = node
        self._cmd_pub = cmd_pub
        self._wall_distance = float(wall_distance)
        if not math.isfinite(self._wall_distance) or self._wall_distance < self._MIN_WALL:
            raise ValueError('warehouse wall distance is below minimum clearance')
        self._tf = Buffer()
        self._listener = TransformListener(self._tf, node)
        self._scan = self._odom = None
        self._scan_sub = node.create_subscription(
            LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)
        self._odom_sub = node.create_subscription(
            Odometry, '/odom_raw', self._on_odom, qos_profile_sensor_data)
        self._last_progress_at = time.monotonic()
        self._progress_wall = None
        self._settled_at = None
        self._last_reason = ''

    def _on_scan(self, msg):
        self._scan = (time.monotonic(), msg)

    def _on_odom(self, msg):
        self._odom = (time.monotonic(), msg)

    def stop(self):
        self._cmd_pub.publish(Twist())

    def reset(self):
        self.stop()
        self._last_progress_at = time.monotonic()
        self._progress_wall = None
        self._settled_at = None
        self._last_reason = ''

    def _fresh(self, sample, topic):
        if sample is not None and time.monotonic() - sample[0] <= .35:
            stamp = Time.from_msg(sample[1].header.stamp).nanoseconds
            age = (self._node.get_clock().now().nanoseconds - stamp) * 1e-9
            if stamp > 0 and -.05 <= age <= .45:
                return sample[1]
        raise ValueError(f'{topic} 暂无新数据')

    def _front_wall(self):
        scan = self._fresh(self._scan, '/scan')
        transform = self._tf.lookup_transform('base_link', scan.header.frame_id, Time()).transform
        x0, y0 = transform.translation.x, transform.translation.y
        yaw = quat_to_yaw(transform.rotation)
        forward = []
        for i, distance in enumerate(scan.ranges):
            if not math.isfinite(distance) or not scan.range_min < distance < scan.range_max:
                continue
            bearing = scan.angle_min + i * scan.angle_increment + yaw
            x = x0 + distance * math.cos(bearing)
            y = y0 + distance * math.sin(bearing)
            if x > x0 + .035 and abs(y) <= self._FRONT_HALF_WIDTH:
                forward.append(x)
        if len(forward) < 12:
            raise ValueError('正前方雷达点不足')
        wall = median(forward)
        nearest = min(forward)
        if nearest < self._MIN_WALL or wall - nearest > .065:
            raise ValueError(f'正前方净距不足: 最近 {nearest:.3f} m，墙距 {wall:.3f} m')
        return wall

    def check_clearance(self):
        """Validate the current scan without moving the base."""
        try:
            self._front_wall()
        except (ValueError, TransformException) as exc:
            return SkillResult.fail(str(exc))
        return SkillResult.ok()

    def tick(self):
        check_mission_stop(self._node)
        now = time.monotonic()
        if now - self._last_progress_at >= self._NO_PROGRESS_TIMEOUT:
            self.stop()
            return SkillResult.fail(self._last_reason or '雷达对位无进展')

        try:
            wall = self._front_wall()
            twist = self._fresh(self._odom, '/odom_raw').twist.twist
            error = wall - self._wall_distance
        except (ValueError, TransformException) as exc:
            self.stop()
            self._settled_at = None
            self._last_reason = str(exc)
            return SkillResult.running()

        if self._progress_wall is None or self._progress_wall - wall >= self._PROGRESS_DISTANCE:
            self._progress_wall = wall
            self._last_progress_at = now

        stop_distance = self._wall_distance + self._STOP_LEAD
        if wall > stop_distance:
            self._last_reason = f'离墙 {wall:.3f} m，等待达到停车距离 {stop_distance:.3f} m'
            self._settled_at = None
            command = Twist()
            command.linear.x = (self._APPROACH_SPEED if error > self._SLOW_DOWN_DISTANCE
                                else self._FINAL_SPEED)
            self._cmd_pub.publish(command)
            return SkillResult.running()

        # At or closer than the stopping point, verify the base has settled.
        self.stop()
        self._last_reason = f'离墙 {wall:.3f} m，等待底盘停稳'
        if max(abs(twist.linear.x), abs(twist.linear.y), abs(twist.angular.z)) > .005:
            self._settled_at = None
        elif self._settled_at is None:
            self._settled_at = now
        elif (now - self._settled_at >= self._SETTLE_S
              and self._odom[0] > self._settled_at):
            self._node.get_logger().info(f'[warehouse] 停稳，雷达离墙 {wall:.3f} m')
            return SkillResult.ok()
        return SkillResult.running()
