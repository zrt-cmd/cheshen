#!/usr/bin/env python3
"""调试工具：观察相机 RGB 的 HSV 分布，判断白块阈值该怎么设。

打印画面 (V, S) 在几个点的值，帮助你肉眼判断"白色方块"在 V/S 上的落点，
从而定出 wh_lo/dark_max/sat_max 正确阈值。

用法（相机在跑）：
    source /opt/ros/humble/setup.bash && source ~/ros2_ws/install/setup.bash
    python3 debug_cube_hsv.py
"""
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

import sys, os
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__))))

TOPIC = '/ascamera_hp60c/camera_publisher/rgb0/image'


class Probe(Node):
    def __init__(self):
        super().__init__('probe_hsv')
        qos = rclpy.qos.QoSProfile(
            reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT,
            history=rclpy.qos.HistoryPolicy.KEEP_LAST, depth=1)
        self._sub = self.create_subscription(Image, TOPIC, self._cb, qos)
        self._bridge = CvBridge()
        self._done = False

    def _cb(self, msg):
        bgr = self._bridge.imgmsg_to_cv2(msg, 'bgr8')
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        s = hsv[:, :, 1].astype(np.int16)
        v = hsv[:, :, 2].astype(np.int16)
        print('=== RGB 帧 shape=%s BGR均值=%.0f,%.0f,%.0f ===' % (
            bgr.shape, bgr[:,:,0].mean(), bgr[:,:,1].mean(), bgr[:,:,2].mean()))
        print('S: min=%d max=%d mean=%.0f  V: min=%d max=%d mean=%.0f' % (
            s.min(), s.max(), s.mean(), v.min(), v.max(), v.mean()))

        # 低饱和度(白/灰竞争区)里做亮度直方图，找哪里是白色块
        mask_lows = s < 100
        v_sel = v[mask_lows]
        if v_sel.size:
            import numpy as _np
            hist, edges = _np.histogram(v_sel, bins=16, range=(0, 256))
            print('低饱和(<100)区域 V 分布:')
            for i in range(16):
                bar = '#' * int(30 * hist[i] / max(1, hist.max()))
                print('  V=%3d-%3d: %6d %s' % (edges[i], edges[i+1], hist[i], bar))
        self._done = True

    def run(self):
        import time
        for _ in range(30):
            rclpy.spin_once(self, timeout_sec=0.5)
            if self._done:
                break


def main():
    rclpy.init()
    n = Probe()
    print('采样中...（请确保相机前有白色方块）')
    n.run()
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()