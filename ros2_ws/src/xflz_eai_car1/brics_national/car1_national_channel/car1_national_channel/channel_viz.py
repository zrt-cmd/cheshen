"""国赛 M2 窄道 ASCII 俯视可视化节点（命令行实时重绘）。

在终端画一个以小车(base_link)为中心的俯视图：
  - 小车在中心，朝向(θ) 用箭头表示（x 前朝上）
  - 激光雷达点云（前/左/右）实时投影
  - 左墙、右墙、前墙的**拟合直线**用字符线段标出
  - 标出 front / left / right 雷达到墙的距离（米）
  - 显示当前阶段 STEP x、位姿 (x y yaw)、实时 cmd(vx vy wz)

每 0.1s 用 ANSI 清屏重绘一帧（不依赖 RViz/图表，纯命令行）。

订阅：/scan, /odometry/filtered, /channel_nav/status, /channel_nav/completed,
       /cmd_vel
"""
import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool, String
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist

from car1_national_channel import wall_utils

# ---- 可视窗口（以 base_link 为原点，x 前、y 左）----
X_MIN, X_MAX = -0.30, 1.20      # 前后范围 (m)
Y_MIN, Y_MAX = -0.80, 0.80       # 左右范围 (m)
ROWS = 26                         # 纵向字符行
COLS = 58                         # 横向字符列

# ANSI 清屏 + 回光标到左上
CLEAR = '\x1b[2J\x1b[H'


def _to_screen(x, y, rows=ROWS, cols=COLS):
    """base_link 坐标 (x 前, y 左) → 屏幕行列 (row 上, col 右)。"""
    # 屏幕上下对应 x 前后（前在上）；左右对应 y 左右
    row = int((X_MAX - x) / (X_MAX - X_MIN) * (rows - 1))
    col = int((y - Y_MIN) / (Y_MAX - Y_MIN) * (cols - 1))
    row = max(0, min(rows - 1, row))
    col = max(0, min(cols - 1, col))
    return row, col


def _draw_line(grid, a, b, side, ch='#'):
    """把墙线 y = a*x + b 的可见段画进网格（横向 y 方向）。"""
    if a is None or b is None:
        return
    for x in np.linspace(X_MIN, X_MAX, 80):
        y = a * x + b
        if Y_MIN <= y <= Y_MAX:
            r, c = _to_screen(x, y)
            grid[r][c] = ch


class ChannelVizNode(Node):
    def __init__(self):
        super().__init__('channel_viz')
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

        self.create_timer(0.1, self._draw)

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

    # ------------------------------------------------------------------
    def _draw(self):
        grid = [[' ' for _ in range(COLS)] for _ in range(ROWS)]
        info = []

        # 车体参考系：中心画小车（箭头指示朝向，x 前→屏幕上方）
        robot_r, robot_c = _to_screen(0.0, 0.0)
        grid[robot_r][robot_c] = 'O'
        # 车体朝向：用 yaw 画箭头（沿 x 前 / 屏幕上方，yaw 逆时针偏转）
        yaw = 0.0
        if self._odom is not None:
            q = self._odom.pose.pose.orientation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                             1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        # 车头箭头点（车前方 0.2m 处，按 yaw 旋转）
        hx = 0.22 * math.cos(yaw)
        hy = 0.22 * math.sin(yaw)
        hr, hc = _to_screen(hx, hy)
        grid[hr][hc] = '^'

        # 激光点云（base_link 系）+ 墙距/墙线
        front = wall_utils.min_range_in_sector(
            self._scan.ranges, self._scan.angle_min, self._scan.angle_increment,
            -30, 30, range_max=3.0) if self._scan else None
        left_d, left_a, _ = wall_utils.side_dist(
            self._scan.ranges, self._scan.angle_min, self._scan.angle_increment,
            'left', range_max=3.0) if self._scan else (None, None, 0)
        right_d, right_a, _ = wall_utils.side_dist(
            self._scan.ranges, self._scan.angle_min, self._scan.angle_increment,
            'right', range_max=3.0) if self._scan else (None, None, 0)

        # 把激光点投影成 '·'（真实点云）
        if self._scan is not None:
            for i, r in enumerate(self._scan.ranges):
                if r <= 0.0 or math.isinf(r) or math.isnan(r):
                    continue
                if r > 3.0:
                    continue
                th = self._scan.angle_min + self._scan.angle_increment * i
                x = r * math.cos(th)
                y = r * math.sin(th)
                if X_MIN <= x <= X_MAX and Y_MIN <= y <= Y_MAX:
                    rr, cc = _to_screen(x, y)
                    grid[rr][cc] = '·'

        # 画左/右墙拟合直线（y=a*x+b），左墙在 y>0 侧，右墙在 y<0 侧
        _draw_line(grid, left_a, left_d if left_d is not None else None, 'left', ch='L')
        _draw_line(grid, right_a, -right_d if right_d is not None else None, 'right', ch='R')

        # 组装可视帧字符串
        lines = []
        for row in grid:
            lines.append(''.join(row).rstrip())
        frame = CLEAR + '\n'.join(lines) + '\n'

        # 信息行
        info.append(f'[STEP {self._status}]')
        if self._odom is not None:
            info.append(f'pose=({self._odom.pose.pose.position.x:+.3f}, '
                        f'{self._odom.pose.pose.position.y:+.3f}) yaw={math.degrees(yaw):+.1f}deg')
        fstr = f'{front:.3f}' if front is not None else 'N/A'
        lstr = f'{left_d:.3f}' if left_d is not None else 'N/A'
        rstr = f'{right_d:.3f}' if right_d is not None else 'N/A'
        info.append(f'front={fstr}  left={lstr}  right={rstr} (m)')
        if self._cmd is not None:
            info.append(f'cmd(vx={self._cmd.linear.x:+.3f} vy={self._cmd.linear.y:+.3f} '
                        f'wz={self._cmd.angular.z:+.3f})')
        if self._completed is not None:
            info.append(f'completed={self._completed}')

        # 图例
        info.append('图例: O=车体(中心) ^=车头朝向(left/right?) ·=激光点 L=左墙线 R=右墙线'
                    '(前墙在图中顶部)')

        print(frame + '  '.join(info), flush=True)


def main(args=None):
    rclpy.init(args=args)
    node = ChannelVizNode()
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
