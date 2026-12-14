#!/usr/bin/env python3
"""YOLOv8 检测节点（找方块）。

验证阶段用官方 COCO 80 类模型跑通「RKNN 推理 → 后处理 → 服务返回」管线；
后续替换成自训 cube 单类模型时，只改 config（model_path + labels + 阈值）。
"""
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image

from car1_national_msgs.msg import CubeDetection
from car1_national_msgs.srv import CubeDetect

from .yolo_utils import letterbox, post_process, unletter_box


class CubeDetectorNode(Node):
    def __init__(self):
        super().__init__('cube_detector')
        self.declare_parameter('rgb_topic', '/ascamera_hp60c/camera_publisher/rgb0/image')
        self.declare_parameter('model_path', '')
        self.declare_parameter('labels', ['cube'])
        self.declare_parameter('obj_thresh', 0.25)
        self.declare_parameter('nms_thresh', 0.45)
        self.declare_parameter('img_size', [640, 640])

        self._rgb_topic = self.get_parameter('rgb_topic').value
        self._model_path = self.get_parameter('model_path').value
        self._labels = list(self.get_parameter('labels').value)
        self._obj_thresh = float(self.get_parameter('obj_thresh').value)
        self._nms_thresh = float(self.get_parameter('nms_thresh').value)
        self._img_size = tuple(int(v) for v in self.get_parameter('img_size').value)

        self._bridge = CvBridge()
        self._latest_bgr = None

        from rknnlite.api import RKNNLite
        self._rknn = RKNNLite()
        if self._rknn.load_rknn(self._model_path) != 0:
            raise RuntimeError(f'load_rknn failed: {self._model_path}')
        if self._rknn.init_runtime() != 0:
            raise RuntimeError('init_runtime failed')

        self._sub = self.create_subscription(Image, self._rgb_topic, self._rgb_cb, 10)
        self._srv = self.create_service(CubeDetect, '~/detect', self._handle)
        self.get_logger().info(
            f'cube_detector ready, model={self._model_path}, labels={len(self._labels)}')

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

        orig_h, orig_w = img.shape[:2]
        lb, ratio, pad_left, pad_top = letterbox(img, self._img_size)
        rgb = cv2.cvtColor(lb, cv2.COLOR_BGR2RGB)
        input_data = np.expand_dims(rgb, 0).astype(np.uint8)  # NHWC

        try:
            outputs = self._rknn.inference(inputs=[input_data], data_format='nhwc')
        except Exception as e:
            res.success = False
            res.error = f'inference failed: {e}'
            return res

        conf_thresh = req.conf_threshold if req.conf_threshold > 0 else self._obj_thresh
        boxes, classes, scores = post_process(outputs, img_size=self._img_size,
                                              obj_thresh=conf_thresh,
                                              nms_thresh=self._nms_thresh)
        if boxes is not None:
            real_boxes = unletter_box(boxes, ratio, pad_left, pad_top, orig_h, orig_w)
            for i in range(len(real_boxes)):
                d = CubeDetection()
                d.class_id = int(classes[i])
                d.confidence = float(scores[i])
                b = real_boxes[i]
                d.bbox = [int(b[0]), int(b[1]), int(b[2]), int(b[3])]
                d.x = d.y = d.z = 0.0
                d.has_depth = False
                res.detections.append(d)
                name = self._labels[d.class_id] if d.class_id < len(self._labels) else str(d.class_id)
                self.get_logger().info(
                    f'detect: {name} conf={d.confidence:.3f} bbox={d.bbox}')

        res.infer_ms = float((time.time() - t0) * 1000.0)
        res.success = True
        return res


def main(args=None):
    rclpy.init(args=args)
    node = CubeDetectorNode()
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
