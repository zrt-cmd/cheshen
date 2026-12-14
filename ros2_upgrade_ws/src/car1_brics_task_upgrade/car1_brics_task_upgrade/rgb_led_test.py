"""WS2812 彩灯带测试节点 —— 验证 /car1_base_driver/set_rgb 到板级灯带的控制链路。

用法（真机 bringup(base_driver) 已运行后）：
    ros2 run car1_brics_task rgb_led_test            # 循环红/绿/蓝呼吸演示
    ros2 run car1_brics_task rgb_led_test --solid 0 255 0   # 常亮绿色，不循环
    ros2 run car1_brics_task rgb_led_test --n 3 --period 0.5  # 循环 3 次，每次 0.5s

说明:
    - 订阅/发布 topic 为 base_driver 的 /car1_base_driver/set_rgb（RGBStates）。
    - 未接灯/节点不存在时打 RAM 级告警日志，不阻塞退出。
"""
import argparse
import time

import rclpy
from rclpy.node import Node


class RgbLedTestNode(Node):
    def __init__(self, colors, dwell=1.0):
        super().__init__('rgb_led_test')
        from car1_base_driver_msgs.msg import RGBStates, RGBState
        self._RGBStates = RGBStates
        self._RGBState = RGBState
        self._pump_ms = 200
        self._dwell = dwell
        self._pub = self.create_publisher(RGBStates, '/car1_base_driver/set_rgb', 10)
        self._colors = [tuple(c) for c in colors]

    def _frames(self, rgb):
        frames = [self._RGBStates()]
        st = self._RGBState()
        st.index = 0
        st.red, st.green, st.blue = int(rgb[0]), int(rgb[1]), int(rgb[2])
        frames[0].states.append(st)
        return frames

    def set_color(self, rgb):
        for _ in range(3):
            for fr in self._frames(rgb):
                self._pub.publish(fr)
            time.sleep(self._pump_ms / 1000.0)

    def run_solid(self, rgb):
        self.get_logger().info(f'[rgb][solid] {rgb}')
        self.set_color(rgb)

    def run_cycle(self, cycles):
        self.get_logger().info(f'[rgb][cycle] cycles={cycles} colors={self._colors}')
        for i in range(cycles):
            for rgb in self._colors:
                self.set_color(rgb)
                self.get_logger().info(f'[rgb] 亮 {rgb}')
                time.sleep(self._dwell)
            if i + 1 < cycles:
                self.get_logger().info(f'[rgb] 循环 {i + 1}/{cycles} 完成，延时 0.5s')
                time.sleep(0.5)
        self.get_logger().info('[rgb] 测试结束')


def parse_args():
    p = argparse.ArgumentParser(description='WS2812 灯带测试')
    g = p.add_mutually_exclusive_group()
    g.add_argument('--solid', type=int, nargs=3, metavar=('R', 'G', 'B'),
                   help='常亮单色，如 0 255 0；与 --cycle 互斥')
    g.add_argument('--cycle', action='store_true',
                   help='红→绿→蓝循环演示（默认）')
    p.add_argument('--n', type=int, default=3, help='循环次数(默认 3)')
    p.add_argument('--period', type=float, default=1.0, help='每色停留秒数')
    return p.parse_args()


def main(args=None):
    rclpy.init()
    a = parse_args()
    if a.cycle or a.solid is None:
        colors = [(255, 0, 0), (0, 255, 0), (0, 0, 255)]
    else:
        colors = [tuple(a.solid)]
    node = RgbLedTestNode(colors)
    try:
        if a.solid is not None:
            node.run_solid(tuple(a.solid))
        else:
            node.run_cycle(a.n)
    except KeyboardInterrupt:
        node.get_logger().info('[rgb] 中断，停止')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()