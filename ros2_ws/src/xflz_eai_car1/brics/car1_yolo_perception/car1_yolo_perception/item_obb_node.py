#!/usr/bin/env python3
"""YOLOv8-OBB 物品分类 + 旋转节点（识别 18 类物品贴图，非方块）。

验证阶段用官方 DOTA 15 类模型跑通管线；后续替换成 18 类 OBB 模型时只改
config（model_path + labels + 阈值），class_num 从 labels 长度自动推导。
"""
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image

from car1_brics_msgs.msg import ObbDetection
from car1_brics_msgs.srv import ItemObbInfer

from .obb_utils import letterbox_resize, post_process


class ItemObbNode(Node):
    def __init__(self):
        super().__init__('item_obb')
        self.declare_parameter('rgb_topic', '/ascamera_hp60c/camera_publisher/rgb0/image')
        self.declare_parameter('model_path', '')
        self.declare_parameter('labels', ['cube'])
        self.declare_parameter('obj_thresh', 0.5)
        self.declare_parameter('nms_thresh', 0.4)
        self.declare_parameter('img_size', [640, 640])

        self._rgb_topic = self.get_parameter('rgb_topic').value
        self._model_path = self.get_parameter('model_path').value
        self._labels = list(self.get_parameter('labels').value)
        self._obj_thresh = float(self.get_parameter('obj_thresh').value)
        self._nms_thresh = float(self.get_parameter('nms_thresh').value)
        self._img_size = tuple(int(v) for v in self.get_parameter('img_size').value)
        self._class_num = len(self._labels)

        self._bridge = CvBridge()
        self._latest_bgr = None

        from rknnlite.api import RKNNLite
        self._rknn = RKNNLite()
        if self._rknn.load_rknn(self._model_path) != 0:
            raise RuntimeError(f'load_rknn failed: {self._model_path}')
        if self._rknn.init_runtime() != 0:
            raise RuntimeError('init_runtime failed')

        self._sub = self.create_subscription(Image, self._rgb_topic, self._rgb_cb, 10)
        self._srv = self.create_service(ItemObbInfer, '~/infer', self._handle)
        self.get_logger().info(
            f'item_obb ready, model={self._model_path}, classes={self._class_num}')

    def _rgb_cb(self, msg):
        try:
            self._latest_bgr = self._bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception as e:
            self.get_logger().warn(f'cv_bridge failed: {e}')

    def _load_image(self, req):
        if req.image_path:
            img = cv2.imread(req.image_path)
            if img is None:
                return None, f'cv2.imread failed: {req.image_path}'
            return img, ''
        if req.image.width > 0 and req.image.height > 0 and len(req.image.data) > 0:
            try:
                return self._bridge.imgmsg_to_cv2(req.image, 'bgr8'), ''
            except Exception as e:
                return None, f'cv_bridge failed: {e}'
        if req.use_latest_camera_frame:
            if self._latest_bgr is None:
                return None, f'no camera frame yet on {self._rgb_topic}'
            return self._latest_bgr, ''
        return None, 'no image source: set image_path, image, or use_latest_camera_frame'

    def _handle(self, req, res):
        t0 = time.time()
        img, err = self._load_image(req)
        if img is None:
            res.success = False
            res.error = err
            return res

        lb, aspect_ratio, offset_x, offset_y = letterbox_resize(img, self._img_size, 114)
        rgb = lb[..., ::-1]  # BGR2RGB
        # obb 模型（2.3.2 现场转换）期望 NHWC 输入，直接加 batch 维即可
        input_data = np.expand_dims(rgb, 0).astype(np.uint8)

        try:
            outputs = self._rknn.inference(inputs=[input_data], data_format='nhwc')
        except Exception as e:
            res.success = False
            res.error = f'inference failed: {e}'
            return res

        conf_thresh = req.conf_threshold if req.conf_threshold > 0 else self._obj_thresh
        boxes = post_process(outputs, class_num=self._class_num,
                             obj_thresh=conf_thresh, nms_thresh=self._nms_thresh)
        for b in boxes:
            d = ObbDetection()
            d.class_id = int(b.class_id)
            d.item_name = self._labels[b.class_id] if b.class_id < self._class_num else ''
            d.category = d.item_name  # 验证阶段大类映射留空，后续替换 18 类模型时填
            d.category_index = int(b.class_id)
            d.confidence = float(b.score)
            d.cx = float((b.xmin - offset_x) / aspect_ratio)
            d.cy = float((b.ymin - offset_y) / aspect_ratio)
            d.w = float((b.xmax - b.xmin) / aspect_ratio)
            d.h = float((b.ymax - b.ymin) / aspect_ratio)
            d.angle = float(b.angle)
            res.detections.append(d)
            self.get_logger().info(
                f'obb: {d.item_name} conf={d.confidence:.3f} '
                f'cx={d.cx:.1f} cy={d.cy:.1f} angle={d.angle:.3f}')

        res.infer_ms = float((time.time() - t0) * 1000.0)
        res.success = True
        return res


def main(args=None):
    rclpy.init(args=args)
    node = ItemObbNode()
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
