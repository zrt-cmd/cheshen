"""Use fresh lidar ranges and measured gyro rate to confirm the base is still."""

import math
import time

import numpy as np
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu, LaserScan


class StopMonitor:
    _STILL_S = 1.0
    _SCAN_AGE_S = .50
    _IMU_AGE_S = .25
    _MAX_YAW_RATE = .05
    _MAX_RANGE_CHANGE = .025
    _MIN_RANGES = 24

    def __init__(self, node):
        self._node = node
        self.reset()
        self._scan_sub = node.create_subscription(
            LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)
        self._imu_sub = node.create_subscription(
            Imu, '/car1_base_driver/imu_raw', self._on_imu, qos_profile_sensor_data)

    def reset(self):
        self._scan = None
        self._imu = None
        self._reference = None
        self._last_scan_stamp = 0

    def _on_scan(self, msg):
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        if stamp > 0 and (self._scan is None or stamp > self._scan[1]):
            self._scan = time.monotonic(), stamp, msg

    def _on_imu(self, msg):
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        rate = msg.angular_velocity.z
        if self._imu is not None and stamp <= self._imu[1]:
            return
        valid = (stamp > 0 and msg.header.frame_id == 'imu_link'
                 and msg.angular_velocity_covariance[0] >= 0
                 and math.isfinite(rate) and abs(rate) <= self._MAX_YAW_RATE)
        self._imu = time.monotonic(), stamp, valid
        if not valid:
            self._reference = None

    def _fresh(self, sample, age, now, ros_now):
        return (sample is not None and now - sample[0] <= age
                and -.05 <= (ros_now - sample[1]) * 1e-9 <= age)

    @staticmethod
    def _ranges(msg):
        ranges = np.asarray(msg.ranges, dtype=float)
        valid = np.isfinite(ranges) & (ranges > msg.range_min) & (ranges < msg.range_max)
        return np.where(valid, ranges, np.nan)

    def _can_check_translation(self, msg, ranges):
        # A single straight wall gives no evidence of translation along that wall.
        increment = abs(msg.angle_increment)
        if not math.isfinite(increment) or increment <= 0 or not math.isfinite(msg.angle_min):
            return False
        step = max(1, round(math.radians(4) / increment))
        if len(ranges) <= step:
            return False
        angles = msg.angle_min + msg.angle_increment * np.arange(len(ranges))
        points = np.column_stack((ranges * np.cos(angles), ranges * np.sin(angles)))
        vectors = points[step:] - points[:-step]
        lengths = np.linalg.norm(vectors, axis=1)
        usable = np.isfinite(lengths) & (lengths >= .035) & (lengths <= .20)
        if np.count_nonzero(usable) < self._MIN_RANGES:
            return False
        tangents = vectors[usable] / lengths[usable, None]
        return np.linalg.eigvalsh(tangents.T @ tangents / len(tangents))[0] >= .08

    def stationary(self):
        now = time.monotonic()
        ros_now = self._node.get_clock().now().nanoseconds
        scan, imu = self._scan, self._imu
        if not (self._fresh(scan, self._SCAN_AGE_S, now, ros_now)
                and self._fresh(imu, self._IMU_AGE_S, now, ros_now) and imu[2]):
            self._reference = None
            return False

        received, stamp, msg = scan
        if stamp <= self._last_scan_stamp:
            return False
        if stamp - self._last_scan_stamp > self._SCAN_AGE_S * 1e9:
            self._reference = None
        self._last_scan_stamp = stamp

        ranges = self._ranges(msg)
        geometry = msg.header.frame_id, msg.angle_min, msg.angle_increment, len(ranges)
        if self._reference is not None:
            start_received, start_stamp, start_geometry, reference = self._reference
            if geometry == start_geometry:
                common = np.isfinite(reference) & np.isfinite(ranges)
                count = np.count_nonzero(common)
                if (count >= self._MIN_RANGES and count >= .70 * np.count_nonzero(np.isfinite(reference))
                        and np.quantile(np.abs(ranges[common] - reference[common]), .85)
                        <= self._MAX_RANGE_CHANGE):
                    return (received - start_received >= self._STILL_S
                            and stamp - start_stamp >= self._STILL_S * 1e9)

        self._reference = ((received, stamp, geometry, ranges)
                           if self._can_check_translation(msg, ranges) else None)
        return False
