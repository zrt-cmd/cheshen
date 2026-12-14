#!/usr/bin/env python3
"""YOLO(自训 18 类) 实时检测可视化节点——直接 cv2.imshow 摄像头画面并标注。

不通过服务：订阅相机 RGB 话题，每帧跑 RKNN 推理，在帧上画检测框 +
左上角类别名（18 类物品，可读标签），实时窗口显示。

用途：对着相机实物调试识别，直观看到 class_id → 标签，便于核对 cube_labels.yaml。

用法：
    ros2 run car1_yolo_perception live_view  [--image-topic ...] [--model ... ] [--labels ...]
    或由 launch（cube_detector.launch.py 增加带 window 选项）拉起。

依赖 PYTHONPATH 含 ros2_venv（rknnlite/cv2/numpy/rclpy）。"""
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image

from .yolo_utils import letterbox, post_process, unletter_box

MODEL_PATH = '/home/iflytek/ros2_ws/src/xflz_eai_car1/brics/car1_yolo_perception/models/item_detect.rknn'


# 自训 18 类名（与 config/cube_detector.yaml 的 labels 一致，按 class_id 索引）
COCO_NAMES = ["apple", "banana", "pork", "hamburger", "grape", "watermelon",
              "toothbrush", "cup", "shampoo", "hand_soap", "tape_measure", "backpack",
              "mouse", "earphone", "usb_flash_drive", "cellphone", "monitor", "drone"]


class LiveViewNode(Node):
    def __init__(self):
        super().__init__('yolo_live_view')
        self.declare_parameter('rgb_topic', '/ascamera_hp60c/camera_publisher/rgb0/image')
        self.declare_parameter('model_path', MODEL_PATH)
        self.declare_parameter('obj_thresh', 0.25)
        self.declare_parameter('nms_thresh', 0.45)

        topic = self.get_parameter('rgb_topic').value
        model = self.get_parameter('model_path').value
        self._obj_thresh = float(self.get_parameter('obj_thresh').value)
        self._nms_thresh = float(self.get_parameter('nms_thresh').value)
        self._img_size = (640, 640)

        from rknnlite.api import RKNNLite
        self._rknn = RKNNLite()
        if self._rknn.load_rknn(model) != 0:
            raise RuntimeError(f'load_rknn failed: {model}')
        if self._rknn.init_runtime() != 0:
            raise RuntimeError('init_runtime failed')
        self.get_logger().info(f'live_view model loaded: {model}')

        self._bridge = CvBridge()
        self._latest = None
        self._sub = self.create_subscription(Image, topic, self._cb, 10)
        self._throttle = 1 / 20.0          # 最高 20fps 推理
        self._last = 0.0
        self._w = 640
        self._h = 480

    def _cb(self, msg):
        try:
            self._latest = self._bridge.imgmsg_to_cv2(msg, 'bgr8')
            self._h, self._w = self._latest.shape[:2]
        except Exception as e:
            self.get_logger().warn(f'cv_bridge: {e}')

    def _draw(self):
        if self._latest is None:
            return
        now = time.time()
        if now - self._last < self._throttle:
            return
        self._last = now
        frame = self._latest

        lb, ratio, pad_left, pad_top = letterbox(frame, self._img_size)
        rgb = cv2.cvtColor(lb, cv2.COLOR_BGR2RGB)
        input_data = np.expand_dims(rgb.transpose(2, 0, 1), 0).astype(np.uint8)
        try:
            outputs = self._rknn.inference(inputs=[input_data], data_format='nchw')
        except Exception as e:
            self.get_logger().warn(f'infer: {e}')
            return
        boxes, classes, scores = post_process(outputs, img_size=self._img_size,
                                              obj_thresh=self._obj_thresh,
                                              nms_thresh=self._nms_thresh)
        if boxes is not None:
            rboxes = unletter_box(boxes, ratio, pad_left, pad_top, self._h, self._w)
            for i in range(len(rboxes)):
                b = rboxes[i].astype(int)
                cid = int(classes[i])
                conf = float(scores[i])
                label = COCO_NAMES[cid] if cid < len(COCO_NAMES) else str(cid)
                cv2.rectangle(frame, (b[0], b[1]), (b[2], b[3]), (0, 255, 0), 2)
                text = f'{label} {conf:.2f} (id={cid})'
                cv2.putText(frame, text, (b[0] + 4, b[1] + 16),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2, cv2.LINE_AA)
                self.get_logger().info(
                    f'[live] {text} bbox=({b[0]},{b[1]},{b[2]},{b[3]})')

        cv2.imshow('YOLO Live View', frame)
        cv2.pollKey()


def main(args=None):
    rclpy.init(args=args)
    node = LiveViewNode()
    # 无 while/spin 阻塞：用自旋 + 手动 draw 定时（RK3576 单线程出窗口）
    import threading
    th = threading.Thread(target=lambda: rclpy.spin(node), daemon=True)
    th.start()
    try:
        while rclpy.ok():
            node._draw()
            time.sleep(0.03)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()