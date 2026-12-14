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
    _MAX_CORRECTION = .18
    _STOP_LEAD = .005
    _STOP_OVERSHOOT = .02
    _ATTEMPT_TIMEOUT = 8.0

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
        self._started = time.monotonic()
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
        self._started = time.monotonic()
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
        center, corridor = [], []
        for i, distance in enumerate(scan.ranges):
            if not math.isfinite(distance) or not scan.range_min < distance < scan.range_max:
                continue
            bearing = scan.angle_min + i * scan.angle_increment + yaw
            x = x0 + distance * math.cos(bearing)
            y = y0 + distance * math.sin(bearing)
            if x <= x0 + .035 or abs(y) >= .23:
                continue
            corridor.append(x)
            if abs(y) < .12:
                center.append(x)
        if len(center) < 12 or len(corridor) < 25:
            raise ValueError('前向雷达点不足')
        wall = median(center)
        if min(corridor) < self._MIN_WALL or wall - min(corridor) > .065:
            raise ValueError('前方太近或有障碍物')
        return wall

    def tick(self):
        check_mission_stop(self._node)
        now = time.monotonic()
        if now - self._started >= self._ATTEMPT_TIMEOUT:
            self.stop()
            return SkillResult.fail(self._last_reason or '雷达对位超时')

        try:
            wall = self._front_wall()
            twist = self._fresh(self._odom, '/odom_raw').twist.twist
            error = wall - self._wall_distance
            if error < -self._STOP_OVERSHOOT or error > self._MAX_CORRECTION:
                raise ValueError(f'离墙 {wall:.3f} m，超出微调范围')
        except (ValueError, TransformException) as exc:
            self.stop()
            self._settled_at = None
            self._last_reason = str(exc)
            return SkillResult.running()

        self._last_reason = f'离墙 {wall:.3f} m，等待达到 {self._wall_distance:.3f} m'
        if error > self._STOP_LEAD:
            self._settled_at = None
            command = Twist()
            command.linear.x = .05
            self._cmd_pub.publish(command)
            return SkillResult.running()

        self.stop()
        if max(abs(twist.linear.x), abs(twist.linear.y), abs(twist.angular.z)) > .005:
            self._settled_at = None
        elif self._settled_at is None:
            self._settled_at = now
        elif now - self._settled_at >= .25:
            self._node.get_logger().info(f'[warehouse] 停稳，雷达离墙 {wall:.3f} m')
            return SkillResult.ok()
        return SkillResult.running()
