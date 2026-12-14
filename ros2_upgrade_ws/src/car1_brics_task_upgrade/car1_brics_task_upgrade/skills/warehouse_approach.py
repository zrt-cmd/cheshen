"""Approach a warehouse using forward wall distance in base_link."""
import math
from statistics import median
import time

import numpy as np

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
    _STOP_OVERSHOOT = .02
    _NO_PROGRESS_TIMEOUT = 8.0
    _PROGRESS_DISTANCE = .025
    _SLOW_DOWN_DISTANCE = .12
    _APPROACH_SPEED = .07
    _FINAL_SPEED = .05
    _REVERSE_SPEED = .05
    _MAX_REVERSE_DISTANCE = .05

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
        self._reverse_used = False
        self._reverse_until = None
        self._reverse_limit_wall = None

    def _on_scan(self, msg):
        self._scan = (time.monotonic(), msg)

    def _on_odom(self, msg):
        self._odom = (time.monotonic(), msg)

    def stop(self):
        self._cmd_pub.publish(Twist())

    def begin_warehouse_visit(self):
        # An alignment retry must not start another blind reverse at the same visit.
        self._reverse_used = False

    def reset(self):
        self.stop()
        self._last_progress_at = time.monotonic()
        self._progress_wall = None
        self._settled_at = None
        self._last_reason = ''
        self._reverse_until = None
        self._reverse_limit_wall = None

    def _fresh(self, sample, topic):
        if sample is not None and time.monotonic() - sample[0] <= .35:
            stamp = Time.from_msg(sample[1].header.stamp).nanoseconds
            age = (self._node.get_clock().now().nanoseconds - stamp) * 1e-9
            if stamp > 0 and -.05 <= age <= .45:
                return sample[1]
        raise ValueError(f'{topic} 暂无新数据')

    def _scan_points(self):
        scan = self._fresh(self._scan, '/scan')
        transform = self._tf.lookup_transform('base_link', scan.header.frame_id, Time()).transform
        x0, y0 = transform.translation.x, transform.translation.y
        yaw = quat_to_yaw(transform.rotation)
        points = []
        for i, distance in enumerate(scan.ranges):
            if not math.isfinite(distance) or not scan.range_min < distance < scan.range_max:
                continue
            bearing = scan.angle_min + i * scan.angle_increment + yaw
            x = x0 + distance * math.cos(bearing)
            y = y0 + distance * math.sin(bearing)
            if x > x0 + .035:
                points.append((x, y))
        return points

    def _front_wall(self):
        forward = [x for x, y in self._scan_points() if abs(y) <= self._FRONT_HALF_WIDTH]
        if len(forward) < 12:
            raise ValueError('正前方雷达点不足')
        wall = median(forward)
        nearest = min(forward)
        if nearest < self._MIN_WALL or wall - nearest > .065:
            raise ValueError(f'正前方净距不足: 最近 {nearest:.3f} m，墙距 {wall:.3f} m')
        return wall

    def alignment_pose(self, sign, base_pose):
        """Project the sign centre onto its lidar wall and face the wall normal."""
        sx, sy = sign
        points = np.asarray([
            (x, y) for x, y in self._scan_points()
            if abs(x - sx) <= .20 and abs(y - sy) <= .28
        ], dtype=float)
        if len(points) < 12:
            raise ValueError('招牌附近的雷达墙线点不足')
        center = points.mean(axis=0)
        centered = points - center
        values, vectors = np.linalg.eigh(centered.T @ centered)
        if values[-1] <= .02 or values[0] > values[-1] * .10:
            raise ValueError('招牌附近未找到稳定墙线')
        normal = vectors[:, 0]
        if normal[0] > 0:
            normal = -normal
        if normal[0] > -math.cos(math.radians(22)):
            raise ValueError('招牌附近墙面朝向异常')
        sign = np.asarray(sign, dtype=float)
        residual = float((sign - center) @ normal)
        if abs(residual) > .12:
            raise ValueError('招牌深度与雷达墙线不一致')
        projected = sign - residual * normal
        goal = projected + (self._wall_distance + .11) * normal
        if math.hypot(*goal) > .55:
            raise ValueError('计算出的仓前微调点偏离固定航点')
        x, y, yaw = base_pose
        c, s = math.cos(yaw), math.sin(yaw)
        heading = math.atan2(-normal[1], -normal[0])
        return (float(x + goal[0] * c - goal[1] * s),
                float(y + goal[0] * s + goal[1] * c), yaw + heading)

    def _back_away(self, wall, moving, now):
        self._settled_at = None
        if self._reverse_until is None:
            if self._reverse_used:
                self.stop()
                self._last_reason = f'离墙 {wall:.3f} m，本次进仓的倒车纠偏已用完'
                return SkillResult.running()
            if moving:
                self.stop()
                self._last_reason = f'离墙 {wall:.3f} m，等底盘停稳后倒车'
                return SkillResult.running()
            self._reverse_used = True
            self._reverse_until = now + self._MAX_REVERSE_DISTANCE / self._REVERSE_SPEED
            self._reverse_limit_wall = wall + self._MAX_REVERSE_DISTANCE
            self._last_progress_at = now
            self._node.get_logger().info(f'[warehouse] 离墙 {wall:.3f} m，开始低速倒车')

        if now >= self._reverse_until or wall >= self._reverse_limit_wall:
            self.stop()
            self._reverse_until = None
            self._last_reason = f'倒车纠偏已到上限，离墙仍为 {wall:.3f} m'
            return SkillResult.fail(self._last_reason)

        self._last_reason = f'离墙 {wall:.3f} m，正在倒车纠偏'
        command = Twist()
        command.linear.x = -self._REVERSE_SPEED
        self._cmd_pub.publish(command)
        return SkillResult.running()

    def tick(self):
        check_mission_stop(self._node)
        now = time.monotonic()
        if now - self._last_progress_at >= self._NO_PROGRESS_TIMEOUT:
            self.stop()
            return SkillResult.fail(self._last_reason or '雷达对位无进展')

        try:
            wall = self._front_wall()
            twist = self._fresh(self._odom, '/odom_raw').twist.twist
            speeds = (twist.linear.x, twist.linear.y, twist.angular.z)
            if not all(map(math.isfinite, speeds)):
                raise ValueError('/odom_raw 速度无效')
            moving = max(map(abs, speeds)) > .005
        except (ValueError, TransformException) as exc:
            self.stop()
            self._settled_at = None
            self._last_reason = str(exc)
            return SkillResult.running()

        if wall < self._wall_distance - self._STOP_OVERSHOOT:
            return self._back_away(wall, moving, now)

        if self._progress_wall is None or self._progress_wall - wall >= self._PROGRESS_DISTANCE:
            self._progress_wall = wall
            self._last_progress_at = now

        error = wall - self._wall_distance
        if self._reverse_until is None and error > self._STOP_LEAD:
            self._last_reason = f'离墙 {wall:.3f} m，等待达到 {self._wall_distance:.3f} m'
            self._settled_at = None
            command = Twist()
            command.linear.x = (self._APPROACH_SPEED if error > self._SLOW_DOWN_DISTANCE
                                else self._FINAL_SPEED)
            self._cmd_pub.publish(command)
            return SkillResult.running()

        self.stop()
        self._last_reason = f'离墙 {wall:.3f} m，等待底盘停稳'
        if moving:
            self._settled_at = None
        elif self._settled_at is None:
            self._settled_at = now
        elif (now - self._settled_at >= self._SETTLE_S
              and self._odom[0] > self._settled_at):
            if self._reverse_until is not None and wall > self._wall_distance:
                return SkillResult.fail(f'倒车停稳后离墙 {wall:.3f} m，超出倒车对位范围')
            self._node.get_logger().info(f'[warehouse] 停稳，雷达离墙 {wall:.3f} m')
            return SkillResult.ok()
        return SkillResult.running()
