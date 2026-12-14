"""国赛深度/3D 定位器：把 YOLO bbox → base_link 位置（深度反投影 + TF）。

从 brics `OpenCVColorLocator` 抽取的「bbox 深度反投影到 base_link」部分，供探索/抓取节点
检出后算物品 3D 位。砍掉了 brics 里用 OpenCV 找白块的逻辑（面积/色块），仅保留：
  - 订阅 depth（HP60C depth0，16UC1 毫米）+ rgb（用于取最新帧）
  - 订阅 rgb0/camera_info（真值内参）
  - detect_bbox(box) -> dict{bbox,x,y,z,has_depth,confidence}（base_link）
"""
from __future__ import annotations

import math

import rclpy
from rclpy.node import Node


def _default_qos():
    return rclpy.qos.QoSProfile(
        reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT,
        history=rclpy.qos.HistoryPolicy.KEEP_LAST, depth=1)


class DepthLocator:
    def __init__(self, node,
                 rgb_topic='/ascamera_hp60c/camera_publisher/rgb0/image',
                 depth_topic='/ascamera_hp60c/camera_publisher/depth0/image_raw',
                 camera_info_topic='',
                 base_frame='base_link',
                 camera_frame='camera_depth_optical_frame',
                 base_x_cam=0.0, base_z_cam=0.16,
                 f_px=370.0, center_x=None, center_y=None,
                 use_tf=True):
        self._node = node
        self._base_frame = base_frame
        self._cam_frame = camera_frame
        self._base_x = base_x_cam
        self._base_z = base_z_cam
        self._fpx = f_px
        self._cx = center_x if center_x is not None else 640 / 2.0
        self._cy = center_y if center_y is not None else 480 / 2.0
        self._use_tf = use_tf
        self._rgb = None
        self._depth = None
        self._cam_info = None
        self._cv = self._np = self._bridge = None

        import cv2, numpy as np
        from cv_bridge import CvBridge
        self._cv, self._np, self._bridge = cv2, np, CvBridge()

        from sensor_msgs.msg import Image as Img
        qos = _default_qos()
        self._sub_rgb = node.create_subscription(Img, rgb_topic, self._on_rgb, qos)
        self._sub_depth = node.create_subscription(Img, depth_topic, self._on_depth, qos)

        self._tf_buffer = None
        self._tf_listener = None
        if self._use_tf:
            try:
                import tf2_ros
                self._tf_buffer = tf2_ros.Buffer()
                self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, node)
            except Exception as e:
                node.get_logger().warn(f'TF 初始化失败（仅调试/无TF场景）: {e}')
                self._tf_buffer = None

        try:
            from sensor_msgs.msg import CameraInfo
            # 内参：优先显式指定 trimetric；否则按 depth0/camera_info（本相机 RGB/深度共用帧）
            info_topic = camera_info_topic or depth_topic.replace('/image_raw', '/camera_info', 1)
            node.create_subscription(CameraInfo, info_topic, self._on_cam_info, 5)
        except Exception:
            pass

    # ---- 回调 ----
    def _on_rgb(self, msg): self._rgb = msg
    def _on_depth(self, msg): self._depth = msg

    def _on_cam_info(self, msg):
        k = list(msg.k)
        if len(k) >= 9 and k[0] > 0:
            self._cam_info = {'fx': float(k[0]), 'cx': float(k[2]), 'cy': float(k[5])}

    def _frames(self):
        try:
            bgr = self._bridge.imgmsg_to_cv2(self._rgb, desired_encoding='bgr8')
            d = self._bridge.imgmsg_to_cv2(self._depth, desired_encoding='passthrough')
        except Exception as e:
            self._node.get_logger().warn(f'cv bridge 失败: {e}')
            return None, None
        return bgr, d

    # ---- 深度读 ----
    def _depth_at_mm(self, d16, u, v):
        h, w = d16.shape[:2]
        if not (0 <= u < w and 0 <= v < h):
            return 0.0
        return float(d16[v, u])

    def _median_depth_in_bbox(self, d16, box, k=5):
        x1, y1, x2, y2 = box
        reg = d16[y1:y2, x1:x2]
        ok = reg[(reg > 0) & (reg < 10000)].reshape(-1)
        if ok.size == 0:
            return 0.0
        return float(self._np.median(ok))

    def _bbox_depth_m(self, box, d16):
        z_mm = self._median_depth_in_bbox(d16, box)
        if z_mm <= 0:
            cx = int((box[0] + box[2]) / 2.0)
            cy = int((box[1] + box[3]) / 2.0)
            z_mm = self._depth_at_mm(d16, cx, cy)
        return z_mm / 1000.0

    # ---- 主入口：bbox -> base_link ----
    def get_pose(self, box) -> dict | None:
        """给 YOLO bbox，返回 {bbox,x,y,z,has_depth,confidence}（base_link），深度无效返回 None。"""
        if self._rgb is None or self._depth is None:
            return None
        _, d16 = self._frames()
        if d16 is None:
            return None
        import math
        x1, y1, x2, y2 = box
        cx = (x1 + x2) / 2.0
        cy = (y1 + y2) / 2.0
        z = self._bbox_depth_m(box, d16)
        if z <= 0.05 or math.isnan(z):
            return None
        fx = self._cam_info['fx'] if self._cam_info else self._fpx
        ppx = self._cam_info['cx'] if self._cam_info else self._cx
        ppy = self._cam_info['cy'] if self._cam_info else self._cy
        dx = (cx - ppx) / fx * z
        dy = (cy - ppy) / fx * z
        try:
            import rclpy.time
            from geometry_msgs.msg import PointStamped
            from tf2_geometry_msgs import do_transform_point
            pt = PointStamped()
            pt.header.frame_id = self._cam_frame
            pt.point.x = float(dx); pt.point.y = float(dy); pt.point.z = float(z)
            tf = self._tf_buffer.lookup_transform(
                self._base_frame, self._cam_frame,
                rclpy.time.Time(), timeout=rclpy.duration.Duration(seconds=0.2))
            r = do_transform_point(pt, tf).point
            return {'bbox': list(box), 'x': round(r.x, 4), 'y': round(r.y, 4),
                    'z': round(r.z, 4), 'forward': round(r.x, 4),
                    'lateral': round(r.y, 4), 'height': round(r.z, 4),
                    'has_depth': True, 'confidence': None}
        except Exception as e:
            self._node.get_logger().debug(f'TF 失败（回退简易投影）: {e}')
            lat = -dx
            depth = z + self._base_z
            height = (ppy - cy) * z / fx + self._base_x
            return {'bbox': list(box), 'x': round(depth, 4), 'y': round(lat, 4),
                    'z': round(height, 4), 'forward': round(depth, 4),
                    'lateral': round(lat, 4), 'height': round(height, 4),
                    'has_depth': True, 'confidence': None}