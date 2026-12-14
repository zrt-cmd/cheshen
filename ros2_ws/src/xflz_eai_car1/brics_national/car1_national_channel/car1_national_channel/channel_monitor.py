"""国赛 M2 窄道监控可视化节点（命令行刷新打印）。

实时显示当前阶段、小车位姿、前/左/右墙距、左右墙线拟合（角度+距离）、
实时 cmd_vel。不依赖 RViz/图表，每 0.5s 刷新打印一行，便于现场看问题。

订阅：/scan, /odometry/filtered, /channel_nav/status, /channel_nav/completed,
       /cmd_vel
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool, String
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist

from car1_national_channel import wall_utils


class ChannelMonitorNode(Node):
    def __init__(self):
        super().__init__('channel_monitor')
        self._scan = None
        self._odom = None
        self._status = 'IDLE'
        self._completed = None
        self._cmd = None

        self.create_subscription(LaserScan, '/scan', self._scan_cb, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odometry/filtered', self._odom_cb, 10)
        self.create_subscription(String, '/channel_nav/status', self._status_cb, 10)
        self.create_subscription(Bool, '/channel_nav/completed', self._completed_cb, 10)
        self.create_subscription(Twist, '/cmd_vel', self._cmd_cb, 1)

        # 每 0.5s 刷新打印（仅本节点）
        self._printed_count = 0
        self.create_timer(0.5, self._tick)

    def _scan_cb(self, m):
        self._scan = m

    def _odom_cb(self, m):
        self._odom = m

    def _status_cb(self, m):
        self._status = m.data

    def _completed_cb(self, m):
        self._completed = m.data

    def _cmd_cb(self, m):
        self._cmd = m

    def _tick(self):
        self._printed_count += 1
        line = []
        line.append(f'[{self._status}]')

        # 位姿
        if self._odom is not None:
            p = self._odom.pose.pose
            q = p.orientation
            sin = 2.0 * (q.w * q.z + q.x * q.y)
            cos = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
            yaw = math.atan2(sin, cos)
            line.append(f'pose=(x={p.position.x:+.3f} y={p.position.y:+.3f} yaw={yaw:+.2f})')
        else:
            line.append('pose=N/A(等待/odometry/filtered)')

        # 墙距 + 墙线
        if self._scan is not None:
            front = wall_utils.min_range_in_sector(
                self._scan.ranges, self._scan.angle_min, self._scan.angle_increment,
                -30, 30, range_max=3.0)
            left_d, left_a, _ = wall_utils.side_dist(
                self._scan.ranges, self._scan.angle_min, self._scan.angle_increment,
                'left', range_max=3.0)
            right_d, right_a, _ = wall_utils.side_dist(
                self._scan.ranges, self._scan.angle_min, self._scan.angle_increment,
                'right', range_max=3.0)
            fstr = f'{front:.3f}' if front is not None else 'N/A'
            lstr = f'{left_d:.3f}' if left_d is not None else 'N/A'
            rstr = f'{right_d:.3f}' if right_d is not None else 'N/A'
            la = f'{math.degrees(left_a):+.1f}deg' if left_a is not None else 'N/A'
            ra = f'{math.degrees(right_a):+.1f}deg' if right_a is not None else 'N/A'
            line.append(f'wall[front={fstr} left={lstr} ({la}) right={rstr} ({ra})]')
        else:
            line.append('wall=N/A(等待/scan)')

        # 实时 cmd
        if self._cmd is not None:
            line.append(f'cmd(vx={self._cmd.linear.x:+.3f} vy={self._cmd.linear.y:+.3f} '
                        f'wz={self._cmd.angular.z:+.3f})')
        else:
            line.append('cmd=N/A')

        # completed 标记
        if self._completed is not None:
            line.append(f'completed={self._completed}')

        # 每秒刷新，清屏打印一次，避免刷屏过快
        if self._printed_count % 2 == 1:
            print('  '.join(line), flush=True)


def main(args=None):
    rclpy.init(args=args)
    node = ChannelMonitorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
