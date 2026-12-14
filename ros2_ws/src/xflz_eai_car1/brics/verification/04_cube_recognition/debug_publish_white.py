#!/usr/bin/env python3
"""发布调试话题供 rqt 观察白色方块检测。

- /debug/orig:        相机原始 RGB 画面
- /debug/white_mask:  当前"低饱和+高亮"白色掩码（白=被判为白块）
- /debug/white_mask_wide: 仅低饱和任意亮度（对照用）

用法（相机在跑）:
    source /opt/ros/humble/setup.bash && source ~/ros2_ws/install/setup.bash
    python3 debug_publish_white.py
然后开另一个终端:
    rqt_image_view   (顶部选 /debug/orig 或 /debug/white_mask)
"""
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

TOPIC = '/ascamera_hp60c/camera_publisher/rgb0/image'


class Pub(Node):
    def __init__(self):
        super().__init__('debug_white_pub')
        qos = rclpy.qos.QoSProfile(
            reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT,
            history=rclpy.qos.HistoryPolicy.KEEP_LAST, depth=1)
        self._sub = self.create_subscription(Image, TOPIC, self._cb, qos)
        self._bridge = CvBridge()
        self._orig = self.create_publisher(Image, '/debug/orig', 1)
        self._mask = self.create_publisher(Image, '/debug/white_mask', 1)
        self._wide = self.create_publisher(Image, '/debug/white_mask_wide', 1)

    def _cb(self, msg):
        try:
            b = self._bridge.imgmsg_to_cv2(msg, 'bgr8')
            hsv = cv2.cvtColor(b, cv2.COLOR_BGR2HSV)
            # 白块:低饱和(<120) 且 亮(>180) — 实测方块 S≈27 V≈221
            mask = cv2.inRange(hsv, (0, 0, 180), (255, 120, 255))
            wide = cv2.inRange(hsv, (0, 0, 0), (255, 120, 255))
            self._orig.publish(self._bridge.cv2_to_imgmsg(b, 'bgr8'))
            self._mask.publish(self._bridge.cv2_to_imgmsg(mask, 'mono8'))
            self._wide.publish(self._bridge.cv2_to_imgmsg(wide, 'mono8'))
            self.get_logger().info(
                'white-bright px=%d  lowsat px=%d  frame_rgb_mean=%.0f'
                % (mask.sum() // 255, wide.sum() // 255, b.mean()),
                throttle_duration_sec=1.0)
        except Exception as e:
            self.get_logger().error(str(e))


def main():
    rclpy.init()
    rclpy.spin(Pub())
    rclpy.shutdown()


if __name__ == '__main__':
    main()