#!/usr/bin/env python3
"""实时可视化网页（四画面）：RGB+YOLO框 / RGB原图 / Depth伪彩色 / opencv白框。

无 cv2.imshow，用 Flask + SocketIO 在 0.0.0.0:<port> 提供网页，四路画面实时推浏览器，
可从局域网其它电脑访问。

四画面来源：
- yolo：轮询 /cube_detector/detect 服务（不自己加载 rknn，避免 NPU 双实例），
  在 RGB 原图上画检测框 + 类别名。
- rgb：相机 RGB 原图。
- depth：深度 16UC1 固定归一化 0~3000mm → JET 伪彩色。
- cube：opencv LAB-L 阈值自算白块，画绿框 + 红中心（与 mission OpenCVColorLocator 同源逻辑）。

用法：
    ros2 run car1_yolo_perception web_detect
    或由 launch（cube_detector.launch.py 的 web 选项，默认 true）拉起。
依赖 PYTHONPATH 含 ros2_venv（cv2/numpy/rclpy/flask_socketio）。"""
import base64
import os
import threading
import time
from concurrent.futures import ThreadPoolExecutor

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image

STATIC_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'static')
if not os.path.isdir(STATIC_DIR):
    from ament_index_python.packages import get_package_share_directory
    try:
        STATIC_DIR = os.path.join(
            get_package_share_directory('car1_yolo_perception'), 'static')
    except Exception:
        pass


def _qos_best_effort():
    import rclpy.qos
    return rclpy.qos.QoSProfile(
        reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT,
        history=rclpy.qos.HistoryPolicy.KEEP_LAST, depth=1)


class DetectWebNode(Node):
    def __init__(self):
        super().__init__('yolo_web_detect')
        self.declare_parameter('rgb_topic', '/ascamera_hp60c/camera_publisher/rgb0/image')
        self.declare_parameter('depth_topic', '/ascamera_hp60c/camera_publisher/depth0/image_raw')
        self.declare_parameter('detect_service', '/cube_detector/detect')
        self.declare_parameter('port', 8899)
        self.declare_parameter('fps', 10.0)
        self.declare_parameter('jpeg_quality', 78)
        self.declare_parameter('show_depth', True)
        self.declare_parameter('show_rgb_raw', True)
        self.declare_parameter('show_cube_locate', True)
        self.declare_parameter('require_mission_running', True)
        self.declare_parameter('wh_lo', 170)      # opencv 白块 LAB-L 下限（对齐 cube_skill）
        self.declare_parameter('min_area', 200)   # 白块最小面积 px

        self._rgb_topic = self.get_parameter('rgb_topic').value
        self._depth_topic = self.get_parameter('depth_topic').value
        self._detect_service = self.get_parameter('detect_service').value
        self._port = int(self.get_parameter('port').value)
        self._fps = float(self.get_parameter('fps').value)
        self._jpeg_quality = int(self.get_parameter('jpeg_quality').value)
        self._show_depth = bool(self.get_parameter('show_depth').value)
        self._show_rgb_raw = bool(self.get_parameter('show_rgb_raw').value)
        self._show_cube_locate = bool(self.get_parameter('show_cube_locate').value)
        self._wh_lo = int(self.get_parameter('wh_lo').value)
        self._min_area = int(self.get_parameter('min_area').value)

        self._bridge = CvBridge()
        self._latest_rgb = None
        self._latest_depth = None
        self._detections = []      # [(bbox_xyxy, label, conf)]
        self._last_detect = 0.0
        self._last = 0.0
        self._w = 640
        self._h = 480
        self._labels = _LABELS
        require_mission_running = self.get_parameter('require_mission_running').value
        self._mission_active = not require_mission_running

        self._sub_rgb = self.create_subscription(
            Image, self._rgb_topic, self._rgb_cb, _qos_best_effort())
        self._sub_depth = self.create_subscription(
            Image, self._depth_topic, self._depth_cb, _qos_best_effort())

        if require_mission_running:
            try:
                from car1_brics_msgs.msg import MissionState
                self._sub_mission_state = self.create_subscription(
                    MissionState, '/car1_brics_task/state', self._mission_state_cb, 10)
            except ImportError:
                self.get_logger().warn('car1_brics_msgs 不可用，YOLO/OpenCV 画面始终显示')
                self._mission_active = True

        # 轮询 cube_detector 服务（不自己加载 rknn）
        from car1_brics_msgs.srv import CubeDetect
        self._detect_client = self.create_client(CubeDetect, self._detect_service)

        # 线程池并行编码四画面
        self._executor = ThreadPoolExecutor(max_workers=4)
        self.get_logger().info(
            f'web_detect 就绪: 四画面 RGB/YOLO+Depth+白框, http://0.0.0.0:{self._port}')

    # ---------- 订阅回调 ----------

    def _rgb_cb(self, msg):
        try:
            self._latest_rgb = self._bridge.imgmsg_to_cv2(msg, 'bgr8')
            self._h, self._w = self._latest_rgb.shape[:2]
        except Exception as e:
            self.get_logger().warn(f'cv_bridge rgb: {e}')

    def _depth_cb(self, msg):
        try:
            self._latest_depth = self._bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        except Exception as e:
            self.get_logger().warn(f'cv_bridge depth: {e}')

    def _mission_state_cb(self, msg):
        """任务状态回调：running=true 时启用 YOLO/OpenCV 检测画面。"""
        self._mission_active = msg.running

    # ---------- YOLO（轮询服务） ----------

    def _fetch_detections(self):
        """轮询 /cube_detector/detect，取所有检测框（不阻塞太久）。"""
        if not self._mission_active:
            return
        now = time.time()
        if now - self._last_detect < 1.0 / max(self._fps, 1.0):
            return
        self._last_detect = now
        if not self._detect_client.service_is_ready():
            return
        try:
            from car1_brics_msgs.srv import CubeDetect
            req = CubeDetect.Request()
            req.use_latest_camera_frame = True
            fut = self._detect_client.call_async(req)
            # 非阻塞：不 spin，靠主线程周期轮询推进（rclpy 多线程下 future 由 executor 完成）
            # 这里用短期轮询等待（rclpy spin 由独立线程跑，client future 会自行完成）
            fut.add_done_callback(self._on_detect_done)
        except Exception as e:
            self.get_logger().warn(f'detect call: {e}')

    def _on_detect_done(self, fut):
        try:
            resp = fut.result()
            if resp is None or not resp.success or not resp.detections:
                self._detections = []
                return
            dets = []
            for d in resp.detections:
                b = list(d.bbox)
                cid = int(d.class_id)
                label = self._labels[cid] if cid < len(self._labels) else f'cls{cid}'
                conf = float(d.confidence)
                dets.append(([int(b[0]), int(b[1]), int(b[2]), int(b[3])], label, conf))
            self._detections = dets
        except Exception as e:
            self.get_logger().warn(f'detect done: {e}')

    # ---------- opencv 白块自算（移植 cube_skill OpenCVColorLocator 逻辑） ----------

    def _white_mask(self, bgr):
        """LAB-L 阈值 + 形态学滤波，返回调试用二值掩码。"""
        lab = cv2.cvtColor(bgr, cv2.COLOR_BGR2LAB)
        L0 = lab[:, :, 0]
        mask = (L0 >= self._wh_lo).astype('uint8') * 255
        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        return mask

    def _find_white_box(self, bgr):
        """白块掩码 + 最大轮廓找白块，返回 bbox (x1,y1,x2,y2) 或 None。"""
        mask = self._white_mask(bgr)
        cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not cnts:
            return None
        best = max(cnts, key=cv2.contourArea)
        if cv2.contourArea(best) < self._min_area:
            return None
        x0, y0, w0, h0 = cv2.boundingRect(best)
        # 限制外形近似方块，排除长条/反光噪声
        if max(w0, h0) > 5 * min(w0, h0) + 20:
            return None
        return (x0, y0, x0 + w0, y0 + h0)

    # ---------- 四画面合成 ----------

    def _depth_pseudo(self):
        """Depth 16UC1 → JET 伪彩色（固定归一化 0~3000mm，无效涂黑，下采样 320x240）。"""
        if self._latest_depth is None:
            return None
        d16 = self._latest_depth
        d = np.clip(d16.astype(np.float32), 0, 3000)
        d8 = (d / 3000 * 255).astype(np.uint8)
        cmap = cv2.applyColorMap(d8, cv2.COLORMAP_JET)
        cmap[d16 == 0] = (0, 0, 0)
        return cv2.resize(cmap, (320, 240))

    def make_panels(self):
        """返回 {yolo, rgb, depth, cube} 四个 BGR 图（None 表示该路不可用）。"""
        panels = {'yolo': None, 'rgb': None, 'depth': None, 'cube': None}
        if self._latest_rgb is None:
            return panels
        rgb = self._latest_rgb

        # RGB 原图（始终显示，无额外计算）
        panels['rgb'] = rgb

        # cube：OpenCV LAB-L 阈值掩码；黑底白区是候选，绿框是当前选中的白块。
        if self._show_cube_locate and self._mission_active:
            vis = cv2.cvtColor(self._white_mask(rgb), cv2.COLOR_GRAY2BGR)
            box = self._find_white_box(rgb)
            if box is not None:
                x1, y1, x2, y2 = box
                cv2.rectangle(vis, (x1, y1), (x2, y2), (0, 255, 0), 2, cv2.LINE_AA)
                cx, cy = (x1 + x2) // 2, (y1 + y2) // 2
                cv2.circle(vis, (cx, cy), 5, (0, 0, 255), -1, cv2.LINE_AA)
                cv2.putText(vis, f'({cx},{cy})', (cx + 8, cy - 8),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1, cv2.LINE_AA)
                panels['cube'] = vis

        # yolo：RGB + 检测框（仅任务运行中计算）
        if self._mission_active:
            yolo = rgb.copy()
            for b, label, conf in self._detections:
                cv2.rectangle(yolo, (b[0], b[1]), (b[2], b[3]), (0, 255, 0), 2)
                text = f'{label} {conf:.2f}'
                cv2.putText(yolo, text, (b[0] + 4, b[1] + 16),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2, cv2.LINE_AA)
            panels['yolo'] = yolo

        # depth
        if self._show_depth:
            panels['depth'] = self._depth_pseudo()

        return panels


# 自训 18 类名（与 config/cube_detector.yaml labels 一致，按 class_id 索引）
_LABELS = ["apple", "banana", "pork", "hamburger", "grape", "watermelon",
           "toothbrush", "cup", "shampoo", "hand_soap", "tape_measure", "backpack",
           "mouse", "earphone", "usb_flash_drive", "cellphone", "monitor", "drone"]


def _encode_jpeg(bgr, quality):
    ok, buf = cv2.imencode('.jpg', bgr, [cv2.IMWRITE_JPEG_QUALITY, quality])
    if not ok:
        return None
    return base64.b64encode(buf).decode('utf-8')


def main(args=None):
    rclpy.init(args=args)
    node = DetectWebNode()

    spin_thread = threading.Thread(target=lambda: rclpy.spin(node), daemon=True)
    spin_thread.start()

    from flask import Flask, send_from_directory
    from flask_socketio import SocketIO

    flask_app = Flask(__name__, static_folder=None)
    socketio = SocketIO(flask_app, cors_allowed_origins='*', async_mode='threading')

    @flask_app.route('/')
    def index():
        return send_from_directory(STATIC_DIR, 'index.html')

    @flask_app.route('/<path:path>')
    def static_files(path):
        return send_from_directory(STATIC_DIR, path)

    _client_count = 0

    @socketio.on('connect')
    def on_connect():
        nonlocal _client_count
        _client_count += 1

    @socketio.on('disconnect')
    def on_disconnect():
        nonlocal _client_count
        _client_count = max(0, _client_count - 1)

    def stream_loop():
        while True:
            try:
                if _client_count > 0:
                    node._fetch_detections()
                    panels = node.make_panels()
                    # 并行编码
                    keys = [k for k, v in panels.items() if v is not None]
                    fut_map = {k: node._executor.submit(
                        _encode_jpeg, panels[k], node._jpeg_quality) for k in keys}
                    encoded = {k: f.result() for k, f in fut_map.items() if f.result()}
                    payload = {
                        'panels': encoded,
                        'detections': node._detections,
                        'fps': round(1.0 / max(1.0 / node._fps, 0.001), 1),
                        'ts': time.time(),
                    }
                    socketio.emit('frame', payload)
            except Exception as e:
                node.get_logger().warn(f'stream: {e}')
            socketio.sleep(1.0 / node._fps)

    socketio.start_background_task(stream_loop)

    node.get_logger().info(f'Web 四画面服务: http://0.0.0.0:{node._port}  (LAN accessible)')
    try:
        socketio.run(flask_app, host='0.0.0.0', port=node._port,
                     allow_unsafe_werkzeug=True)
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()
