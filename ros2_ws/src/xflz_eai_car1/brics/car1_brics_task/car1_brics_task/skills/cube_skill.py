"""方块识别逻辑化封装——两个 skill，对应两个识别后端。

识别链路（需求 00_需求规格.md FR-3、技术方案 01_技术方案.md 阶段 1/2）：
- 找方块 + 定位（LOCATE_CUBE -> CubeLocateSkill）：
    - yolo 后端：cube_detector（单类 YOLO，Yolov8）-> CubeDetect.srv
    - opencv 后端：OpenCV 颜色分割（白块 vs 蓝底）+ 中心像素深度取距（本模块 OpenCVColorLocator）
    - simulate 后端：随机假数据
- 分类 + 角度（CLASSIFY_CUBE -> CubeClassifySkill）：cube_detector（item_detect.rknn 自训 18 类
  经典 YOLO）-> CubeDetect.srv。class_id 直查 cube_labels.yaml 映射到大类。

CubeLocateSkill 支持可配置 backend（simulate / yolo / opencv），上游只调统一接口 detect()，
状态机与 guide_cmd/publish_cmd 无需感知后端差异。
"""
import math
import random
import time
from collections import Counter, deque

from .base_skill import SkillResult, check_mission_stop
from ..utils.yaml_loader import load_config


def _lookup(items, class_id):
    """按分类 class_id 查 cube_labels.items，返回条目或 None。

    class_id 为模型类别序号（0 起），须与 cube_labels.yaml 的 class_id 一致。
    """
    if class_id is None:
        return None
    for item in items:
        if item.get('class_id') == class_id:
            return item
    return None


def _image_stamp_ns(image):
    stamp = image.header.stamp
    return stamp.sec * 1_000_000_000 + stamp.nanosec


class OpenCVColorLocator:
    """OpenCV 颜色后端：整帧找最大白色连通域（白块 vs 深色/蓝底），中心像素读深度。

    - RGB 日间经 HSV 亮度+饱和度合并为"白块掩码"；若日间查不到，回退 HSV 低饱和度+低亮度
      （夜里白块比背景黑得多也能分）；两者取并集做连通域。
    - bbox 中心 (cx,cy) → 中心像素深度 → 距离 z（米）；相机焦距 f_px 已知 → 横向偏差 x（米）。
    - 深度/相机与 base_link 的相对位置走"单次粗标定"（base_x_cam / base_z_cam_offset），
      因 LOCATE 用固定斜视姿态进行，可近似视为常量。标定见 verify_cube_locate 脚本。
    """

    def __init__(self, node, f_px=370.0, canv_w=640, canv_h=480,
                 center_x=None, center_y=None, min_area=400,
                 base_x_cam=0.0, base_z_cam=0.16,
                 wh_lo=170, wh_hi=255, dark_max=80, sat_max=120, v_mean=60,
                 rgb_topic='/ascamera_hp60c/camera_publisher/rgb0/image',
                 depth_topic='/ascamera_hp60c/camera_publisher/depth0/image_raw',
                 base_frame='base_link',
                 camera_frame='camera_depth_optical_frame',
                 use_tf=True, require_tf=False):
        self._node = node
        self._fpx = f_px
        self._cw = canv_w
        self._ch = canv_h
        self._cx = center_x if center_x is not None else canv_w / 2.0
        self._cy = center_y if center_y is not None else canv_h / 2.0
        self._min_area = min_area
        self._base_x = base_x_cam
        self._base_z = base_z_cam
        self._wh = (wh_lo, wh_hi)
        self._use_tf = use_tf
        self._require_tf = require_tf
        self._base_frame = base_frame
        self._cam_frame = camera_frame

        # TF（把相机系反投影点转到 base_link；相机在机械臂上，随臂动，必须实时查）
        self._tf_buffer = None
        self._tf_listener = None
        if self._use_tf:
            try:
                import tf2_ros
                self._tf_buffer = tf2_ros.Buffer()
                self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, node)
            except Exception as e:
                self._node.get_logger().warn(f'TF 初始化失败（若单测无 TF 属预期）: {e}')
                self._tf_buffer = None

        # RGB 和深度发布顺序可能不同。保留短历史供运动控制链按时间配对。
        self._rgb = None
        self._depth = None
        self._rgb_history = deque(maxlen=12)
        self._depth_history = deque(maxlen=12)
        import rclpy, os
        qos = rclpy.qos.QoSProfile(
            reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT,
            history=rclpy.qos.HistoryPolicy.KEEP_LAST, depth=4)
        from sensor_msgs.msg import Image as Img
        self._sub_rgb = node.create_subscription(Img, rgb_topic, self._on_rgb, qos)
        self._sub_depth = node.create_subscription(Img, depth_topic, self._on_depth, qos)

        # 相机内参（真值优先）：订阅 rgb0/camera_info，反投影用真值 fx/cx/cy。
        # 检测在 RGB 图上进行，故用 RGB 内参；无 camera_info 时回退 f_px/中心参数。
        self._cam_info = None
        try:
            from sensor_msgs.msg import CameraInfo
            info_topic = rgb_topic.replace('/image', '/camera_info')
            self._sub_info = node.create_subscription(CameraInfo, info_topic, self._on_cam_info, 5)
        except Exception as e:
            self._node.get_logger().warn(f'camera_info 订阅失败（将用默认内参）: {e}')

        # 调试叠加图（可选）：萧战中心点 + 白框，发布到 /debug/cube_locate
        self._debug_pub = None
        if os.environ.get('CUBE_DEBUG', '0') == '1':
            try:
                self._debug_pub = node.create_publisher(Img, '/debug/cube_locate', 1)
            except Exception:
                self._debug_pub = None

        # 延迟导入（仅 opencv 后端用）
        self._cv = None
        self._np = None
        self._bridge = None

    # ---- 订阅回调 ----
    def _on_rgb(self, msg):
        self._rgb = msg
        self._rgb_history.append((_image_stamp_ns(msg), msg))

    def _on_depth(self, msg):
        self._depth = msg
        self._depth_history.append((_image_stamp_ns(msg), msg))

    def _on_cam_info(self, msg):
        k = list(msg.k)
        if len(k) >= 9 and k[0] > 0:
            self._cam_info = {'fx': float(k[0]), 'fy': float(k[4]),
                              'cx': float(k[2]), 'cy': float(k[5])}

    # ---- 检测入口（供 CubeLocateSkill.detect 调用，返回统一 dict） ----
    def detect_bbox(self, box) -> dict | None:
        """对给定 RGB bbox 取中心深度并转换到 base_link。"""
        if self._rgb is None or self._depth is None:
            return None
        _, d16 = self._frames()
        if d16 is None:
            return None
        return self._bbox_to_base(box, d16)

    def detect(self, use_camera_frame=True) -> dict | None:
        if self._rgb is None or self._depth is None:
            return None
        bgr, d16 = self._frames()
        if bgr is None or d16 is None:
            return None
        box = self._find_white_box(bgr)
        if box is None:
            return None
        x1, y1, x2, y2 = box
        w = x2 - x1
        h = y2 - y1
        # bbox 若接近整幅画面（>50%），说明是误检（无目标时反光/暗场把大片算成亮），
        # 跳过该帧（下 tick 重试），不输出假定位。
        if w * h > 0.50 * self._cw * self._ch:
            return None
        cx = (x1 + x2) / 2.0
        cy = (y1 + y2) / 2.0
        return self._bbox_to_base(box, d16)

    def _bbox_to_base(self, box, d16, rgb=None, camera_transform=None):
        x1, y1, x2, y2 = box
        cx = (x1 + x2) / 2.0
        cy = (y1 + y2) / 2.0
        z = self._bbox_depth_m(box, d16)
        if z <= 0.05 or math.isnan(z):
            return None
        # 反投影内参：优先真值 camera_info（fx/cx/cy），否则回退 f_px/图像中心
        fx = self._cam_info['fx'] if self._cam_info else self._fpx
        fy = self._cam_info.get('fy', fx) if self._cam_info else fx
        ppx = self._cam_info['cx'] if self._cam_info else self._cx
        ppy = self._cam_info['cy'] if self._cam_info else self._cy
        dx = (cx - ppx) / fx * z   # 相机光学系 x（右+）
        dy = (cy - ppy) / fy * z   # 相机光学系 y（下+）——注意camera_depth_optical_frame 的 z 朝前
        # 相机光学系点 p_cam=(dx, dy, z)：x右、y下、z前（光学惯例）
        try:
            import rclpy.time
            from geometry_msgs.msg import PointStamped
            from tf2_geometry_msgs import do_transform_point
            cam_point = PointStamped()
            cam_point.header.frame_id = self._cam_frame
            cam_point.point.x = float(dx)   # 相机 x 右
            cam_point.point.y = float(dy)   # 相机 y 下
            cam_point.point.z = float(z)    # 相机 z 前（深度）
            tf = camera_transform
            if tf is None:
                tf = self._tf_buffer.lookup_transform(
                    self._base_frame,
                    self._cam_frame,
                    (rclpy.time.Time.from_msg((self._rgb if rgb is None else rgb).header.stamp)
                     if self._require_tf or rgb is not None else rclpy.time.Time()),
                    timeout=rclpy.duration.Duration(seconds=0.0 if rgb is not None else 0.2))
            base_pt = do_transform_point(cam_point, tf)
            x_base = base_pt.point.x
            y_base = base_pt.point.y
            z_base = base_pt.point.z
            return {
                'bbox': list(box),
                'x': round(x_base, 4),
                'y': round(y_base, 4),
                'z': round(z_base, 4),
                'forward': round(x_base, 4),
                'lateral': round(y_base, 4),
                'height': round(z_base, 4),
                'has_depth': True,
                'confidence': 0.9,
                'tf_valid': True,
            }
        except Exception as e:
            # TF 不可用（单测无 TF）时退回简易投影（不查 TF，仅调试用）
            if self._require_tf:
                self._node.get_logger().debug(f'白框对齐需要有效 TF: {e}')
                return None
            self._node.get_logger().debug(f'TF 转换失败（返回简易坐标）: {e}')
            lat = -dx
            depth = z + self._base_z
            height = (ppy - cy) * z / fx + self._base_x
            return {
                'bbox': list(box),
                'x': round(depth, 4),
                'y': round(lat, 4),
                'z': round(height, 4),
                'forward': round(depth, 4),
                'lateral': round(lat, 4),
                'height': round(height, 4),
                'has_depth': True,
                'confidence': 0.9,
                'tf_valid': False,
            }

    def _frames(self, rgb=None, depth=None):
        rgb = self._rgb if rgb is None else rgb
        depth = self._depth if depth is None else depth
        if self._cv is None:
            import cv2, numpy as np
            from cv_bridge import CvBridge
            self._cv, self._np, self._bridge = cv2, np, CvBridge()
        try:
            bgr = self._bridge.imgmsg_to_cv2(rgb, desired_encoding='bgr8')
            # 深度：HP60C depth0 编码为 16UC1（uint16 毫米），直接 passthrough 保持原始值
            d = self._bridge.imgmsg_to_cv2(depth, desired_encoding='passthrough')
        except Exception as e:
            self._node.get_logger().warn(f'cv bridge 失败: {e}')
            return None, None
        return bgr, d

    def points_in_base(self, depth, transform, box=None, stride=2):
        """Back-project depth pixels into base_link using the matching camera TF."""
        np = self._np
        if self._cam_info is None or self._cam_info['fy'] <= 0:
            return np.empty((0, 3))
        height, width = depth.shape
        x1, y1, x2, y2 = box or (0, 0, width, height)
        vv, uu = np.mgrid[y1:y2:stride, x1:x2:stride]
        meters = depth[vv, uu].astype(np.float32) * 0.001
        valid = (meters >= 0.07) & (meters <= 2.5)
        z = meters[valid]
        info = self._cam_info
        pts = np.column_stack(((uu[valid] - info['cx']) * z / info['fx'],
                               (vv[valid] - info['cy']) * z / info['fy'], z))
        q = transform.rotation
        xyz = np.array((q.x, q.y, q.z))
        cross = np.cross(xyz, pts)
        t = transform.translation
        return pts + 2 * (q.w * cross + np.cross(xyz, cross)) + (t.x, t.y, t.z)

    def fit_cube_top(self, depth, transform, box, pose):
        """Fit the horizontal top in metric XY, after rejecting side and floor pixels."""
        np, cv = self._np, self._cv
        x1, y1, x2, y2 = box
        h, w = depth.shape
        pad = max(4, int(.18 * max(x2 - x1, y2 - y1)))
        points = self.points_in_base(depth, transform,
            (max(0, x1-pad), max(0, y1-pad), min(w, x2+pad), min(h, y2+pad)))
        points = points[(np.linalg.norm(points[:, :2] - pose[:2], axis=1) <= .07)
                        & (points[:, 2] >= .022) & (points[:, 2] <= .10)]
        if len(points) < 50:
            return None
        top = float(np.percentile(points[:, 2], 85))
        levels = points[np.abs(points[:, 2] - top) <= .007]
        if len(levels) < 40:
            return None
        hull = cv.convexHull(np.asarray(levels[:, :2], dtype=np.float32))
        rect = cv.minAreaRect(hull)
        (x, y), (a, b), degrees = rect
        if min(a, b) < .028 or max(a, b) > .079 or min(a, b) / max(a, b) < .72:
            return None
        if cv.contourArea(hull) < .78 * a * b:
            return None
        return (float(x), float(y), float(np.median(levels[:, 2]))), math.radians(degrees)

    def pickup_floor_state(self, depth, transform, pose):
        """Use valid observations of the pickup area to confirm floor or a fallen cube."""
        np = self._np
        points = self.points_in_base(depth, transform, stride=4)
        xy = points[:, :2] - pose[:2]
        nearby = (np.abs(xy) < .060).all(axis=1)
        raised = nearby & (points[:, 2] >= pose[2]-.018) & (points[:, 2] <= .105)
        if np.count_nonzero(raised) >= 18:
            return 'occupied'
        ground = nearby & (points[:, 2] <= pose[2]-.030) & (points[:, 2] >= -.060)
        cells = np.floor((xy[ground]+.060)/.024).astype(int)
        cells = np.unique(cells, axis=0)
        central = (cells >= 1).all(axis=1) & (cells <= 3).all(axis=1)
        if len(cells) >= 22 and np.count_nonzero(central) == 9:
            return 'clear'
        return None

    def _find_white_box(self, bgr):
        cv2, np = self._cv, self._np
        if cv2 is None:
            return None
        # 用 LAB 的 L(亮度)通道找白块（移植 classic OpenCV LAB 阈值+轮廓分析）：
        # 白方块 L 高（实测 bbox 均值 L≈190），蓝底/暗场 L 较低（p95≈111）。
        # 注意：LOCATE 用斜视姿态，相机可能拍到地面蓝底 + 白块；白块是画面中L最高的连通区。
        lab = cv2.cvtColor(bgr, cv2.COLOR_BGR2LAB)
        L0 = lab[:, :, 0]
        lo = self._wh[0]
        mask = (L0 >= lo).astype('uint8') * 255
        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not cnts:
            return None
        best = max(cnts, key=cv2.contourArea)
        area = cv2.contourArea(best)
        import os
        if os.environ.get('CUBE_DEBUG', '0') == '1':
            cv2.imwrite('/tmp/cube_mask_raw.png', mask)
            cv2.imwrite('/tmp/cube_frame.png', bgr)
            print(f'[debug] largest contour area={area} min_area={self._min_area} '
                  f'frameSize={bgr.shape[1]}x{bgr.shape[0]} '
                  f'| white px={(mask>0).mean()*100:.1f}%')
        if area < self._min_area:
            return None
        x0, y0, w0, h0 = cv2.boundingRect(best)
        # 限制 bbox 外形为"近似方块"，排除白色长条/反光条噪声
        if max(w0, h0) > 5 * min(w0, h0) + 20:
            return None
        # 用轮廓质心作中心（比 bbox 中心更稳，参照 red-grasp moments 做法）
        M = cv2.moments(best)
        if M['m00'] > 0:
            cx = M['m10'] / M['m00']
            cy = M['m01'] / M['m00']
        else:
            cx, cy = x0 + w0 / 2.0, y0 + h0 / 2.0
        # 调试叠加图：在原始帧上画白框 + 红色中心点，发布到 /debug/cube_locate
        if self._debug_pub is not None:
            try:
                vis = bgr.copy()
                cv2.rectangle(vis, (x0, y0), (x0 + w0, y0 + h0), (0, 255, 0), 2, cv2.LINE_AA)
                cv2.circle(vis, (int(cx), int(cy)), 5, (0, 0, 255), -1, cv2.LINE_AA)
                cv2.putText(vis, f'({int(cx)},{int(cy)})', (int(cx) + 8, int(cy) - 8),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1, cv2.LINE_AA)
                self._debug_pub.publish(self._bridge.cv2_to_imgmsg(vis, 'bgr8'))
            except Exception:
                pass
        return (int(cx - w0 / 2.0), int(cy - h0 / 2.0), int(cx + w0 / 2.0), int(cy + h0 / 2.0))

    def _depth_at_mm(self, d16, u, v):
        h, w = d16.shape[:2]
        if not (0 <= u < w and 0 <= v < h):
            return 0.0
        return float(d16[v, u])

    def _bbox_depth_m(self, box, d16):
        """取 bbox 内有效深度中位数，中心像素只作为兜底。"""
        z_mm = self._median_depth_in_bbox(d16, box)
        if z_mm <= 0:
            cx = int((box[0] + box[2]) / 2.0)
            cy = int((box[1] + box[3]) / 2.0)
            z_mm = self._depth_at_mm(d16, cx, cy)
        return z_mm / 1000.0

    def _median_depth_in_bbox(self, d16, box, k=5):
        cv2, np = self._cv, self._np
        x1, y1, x2, y2 = box
        reg = d16[y1:y2, x1:x2]
        ok = reg[(reg > 0) & (reg < 10000)].reshape(-1)
        if ok.size == 0:
            return 0.0
        return float(np.median(ok))

    def clear(self):
        self._rgb = None
        self._depth = None
        self._rgb_history.clear()
        self._depth_history.clear()


class CubeTopSampler:
    """Confirm a stationary target using distinct RGB frames, depth and camera TF."""

    WINDOW_S = 4.0
    CLASSIFY_LIMIT_S = 12.0
    TF_WAIT_S = 1.2
    MAX_AGE_NS = 500_000_000
    MAX_RGB_DEPTH_SKEW_NS = 100_000_000
    MIN_CONFIDENCE = 0.28
    STRONG_CONFIDENCE = 0.50
    MIN_HEIGHT = 0.015
    MAX_HEIGHT = 0.10
    TRACK_RADIUS = 0.03
    ANCHOR_RADIUS = 0.08

    def __init__(self, locator):
        self._loc = locator
        self.reset()

    def reset(self):
        if getattr(self, '_future', None) is not None:
            self._future.cancel()
        self._future = None
        self._inference_deadline = None
        self._pending_tf = None
        self._deadline = None
        self._classify_deadline = None
        self._rgbd = None
        self._last_stamp = self._loc._node.get_clock().now().nanoseconds
        self._last_depth_stamp = self._last_stamp
        self._track = []
        self._track_first_stamp = None
        self._classify_counts = None
        self._classify_examples = {}
        self._classify_longest_streak = 0

    def _note_classification(self, reason, detail=None):
        if self._classify_counts is None:
            return
        self._classify_counts[reason] += 1
        if detail:
            self._classify_examples[reason] = detail

    def _log_classification_progress(self, anchor):
        counts = ', '.join(f'{key}={value}' for key, value in sorted(self._classify_counts.items()))
        details = ' | '.join(f'{key} {value}' for key, value in self._classify_examples.items())
        anchor_text = tuple(round(value, 3) for value in anchor) if anchor is not None else None
        message = (f'[CLASSIFY_CUBE] 分类尚未确认，继续采样 anchor={anchor_text} m '
                   f'longest_streak={self._classify_longest_streak} '
                   f'counts=[{counts}]')
        if details:
            message += f' | {details}'
        self._loc._node.get_logger().warn(message)

    _stamp = staticmethod(_image_stamp_ns)

    def _select_frame_pair(self, now_ns):
        """Find the closest unused, fresh pair of matching image sizes."""
        def fresh(history, last_stamp):
            return [(stamp, image) for stamp, image in history
                    if stamp > last_stamp and 0 <= now_ns - stamp <= self.MAX_AGE_NS]

        rgb_frames = fresh(self._loc._rgb_history, self._last_stamp)
        depth_frames = fresh(self._loc._depth_history, self._last_depth_stamp)
        if not rgb_frames or not depth_frames:
            self._note_classification('waiting_for_fresh_rgbd')
            return None
        best = None
        best_rank = None
        nearest_skew = None
        for rgb_stamp, rgb in rgb_frames:
            for depth_stamp, depth in depth_frames:
                if (rgb.width, rgb.height) != (depth.width, depth.height):
                    continue
                skew = abs(rgb_stamp - depth_stamp)
                nearest_skew = skew if nearest_skew is None else min(nearest_skew, skew)
                rank = (skew, -min(rgb_stamp, depth_stamp))
                if skew <= self.MAX_RGB_DEPTH_SKEW_NS and (best_rank is None or rank < best_rank):
                    best_rank = rank
                    best = rgb, depth
        if best is None:
            if nearest_skew is None:
                self._note_classification('rgbd_size_mismatch')
            else:
                self._note_classification('rgbd_skew', f'delta={nearest_skew / 1e6:.1f} ms')
        return best

    def tick(self, client, anchor=None, require_class=False):
        now = time.monotonic()
        if self._deadline is None:
            self._deadline = now + self.WINDOW_S
            self._classify_counts = Counter() if require_class else None
            if require_class:
                self._classify_deadline = now + self.CLASSIFY_LIMIT_S
        elif self._classify_deadline is not None and now >= self._classify_deadline:
            self._log_classification_progress(anchor)
            self.reset()
            return SkillResult.fail('classification timed out without a stable RGB-D target')
        elif now >= self._deadline:
            if self._classify_counts is None:
                self.reset()
                return SkillResult.fail('no stable cube top with fresh RGB-D and TF')
            if self._pending_tf is not None:
                self._note_classification('camera_tf_pending')
            if self._future is not None:
                self._note_classification('inference_pending')
            self._log_classification_progress(anchor)
            self._classify_counts.clear()
            self._classify_examples.clear()
            self._classify_longest_streak = len(self._track)
            self._deadline = now + self.WINDOW_S

        if self._pending_tf is not None:
            return self._project_when_ready(anchor, require_class)

        if self._future is None:
            if not client.service_is_ready():
                self._note_classification('detector_unavailable')
                return SkillResult.running()
            pair = self._select_frame_pair(self._loc._node.get_clock().now().nanoseconds)
            if pair is None:
                return SkillResult.running()
            rgb, depth = pair
            from car1_brics_msgs.srv import CubeDetect
            request = CubeDetect.Request()
            request.image = rgb
            request.conf_threshold = 0.25
            self._last_stamp = self._stamp(rgb)
            self._last_depth_stamp = self._stamp(depth)
            self._rgbd = rgb, depth
            self._future = client.call_async(request)
            self._inference_deadline = now + self.WINDOW_S if require_class else None
            self._note_classification('inference_requests')
            return SkillResult.running()

        if not self._future.done():
            if self._inference_deadline is not None and now >= self._inference_deadline:
                self._future.cancel()
                self._future = None
                self._inference_deadline = None
                self._track.clear()
                self._note_classification('inference_timeout_retry')
            return SkillResult.running()
        future, self._future = self._future, None
        self._inference_deadline = None
        try:
            response = future.result()
        except Exception as exc:
            self._loc._node.get_logger().warn(f'CubeDetect request failed: {exc}')
            self._note_classification('inference_exception', str(exc)[:120])
            self._track.clear()
            return SkillResult.running()
        if response is None or not response.success:
            self._note_classification('inference_failed', getattr(response, 'error', '')[:120])
            self._track.clear()
            return SkillResult.running()
        if not response.detections:
            self._note_classification('yolo_no_detections')
            self._track.clear()
            return SkillResult.running()
        if self._classify_counts is not None:
            best = max(response.detections, key=lambda detection: detection.confidence)
            self._note_classification(
                'yolo_frames', f'boxes={len(response.detections)} '
                f'best class_id={best.class_id} conf={best.confidence:.3f}')
        self._pending_tf = (response.detections, time.monotonic() + self.TF_WAIT_S)
        return self._project_when_ready(anchor, require_class)

    def _project_when_ready(self, anchor, require_class):
        # The servo TF can arrive after camera inference. Never block its callbacks.
        from rclpy.time import Time
        from tf2_ros import TransformException

        boxes, deadline = self._pending_tf
        rgb, depth = self._rgbd
        buffer = self._loc._tf_buffer
        camera_tf = None
        if buffer is not None:
            try:
                camera_tf = buffer.lookup_transform(
                    self._loc._base_frame, self._loc._cam_frame,
                    Time.from_msg(depth.header.stamp))
            except TransformException:
                pass
        if camera_tf is None:
            if time.monotonic() >= deadline:
                self._pending_tf = None
                self._rgbd = None
                self._track.clear()
                self._note_classification(
                    'camera_tf_timeout', f'{self._loc._base_frame} <- {self._loc._cam_frame}')
                self._loc._node.get_logger().warn('Cube top camera timestamp TF unavailable')
            return SkillResult.running()
        self._pending_tf = None
        self._rgbd = None
        _, depth_array = self._loc._frames(rgb, depth)
        if depth_array is None:
            self._note_classification('depth_decode_failed')
            self._track.clear()
            return SkillResult.running()
        stamp = self._stamp(rgb)
        if (require_class and self._track and self._track_first_stamp is not None
                and stamp - self._track_first_stamp > self.WINDOW_S * 1e9):
            self._track.clear()
            self._note_classification('track_frames_too_far_apart')

        sample = self._select(boxes, rgb, depth_array, anchor, require_class, camera_tf)
        if sample is None:
            self._note_classification('no_valid_candidate_frame')
            self._track.clear()
            return SkillResult.running()
        if self._track:
            previous = self._track[0]
            pose_delta = math.dist(sample['pose'], previous['pose'])
            class_changed = require_class and sample['class_id'] != previous['class_id']
            angle_delta = (abs(math.remainder(sample['angle'] - previous['angle'], math.pi / 2))
                           if require_class else 0.0)
            if pose_delta > self.TRACK_RADIUS or class_changed or angle_delta > math.radians(13):
                if require_class:
                    self._note_classification(
                        'track_reset', f'class_id={previous["class_id"]}->{sample["class_id"]} '
                        f'pose_delta={pose_delta:.3f} m angle_delta={math.degrees(angle_delta):.1f} deg')
                self._track.clear()
        if require_class and not self._track:
            self._track_first_stamp = stamp
        self._track.append(sample)
        if require_class:
            self._note_classification(
                'valid_candidate_frames',
                f'class_id={sample["class_id"]} conf={sample["confidence"]:.3f}')
            self._classify_longest_streak = max(self._classify_longest_streak, len(self._track))
        if len(self._track) >= 3 or (
            len(self._track) == 2 and
            all(d['confidence'] >= self.STRONG_CONFIDENCE for d in self._track)
        ):
            sample['frames'] = len(self._track)
            self.reset()
            return SkillResult.ok(sample)
        return SkillResult.running()

    def _select(self, detections, rgb, depth, anchor, require_class, camera_tf):
        candidates = []
        for detection in detections:
            confidence = float(detection.confidence)
            box = list(detection.bbox)
            x1, y1, x2, y2 = box
            detail = (f'class_id={detection.class_id} conf={confidence:.3f} bbox={box}'
                      if require_class else None)
            if not self.MIN_CONFIDENCE <= confidence <= 1.0:
                self._note_classification('low_confidence', detail)
                continue
            if not (0 <= x1 < x2 <= rgb.width and 0 <= y1 < y2 <= rgb.height):
                self._note_classification('bbox_invalid', detail)
                continue
            data = self._loc._bbox_to_base(box, depth, rgb=rgb, camera_transform=camera_tf)
            if data is None:
                self._note_classification('bbox_3d_failed', detail)
                continue
            if not data.get('tf_valid'):
                self._note_classification('bbox_tf_invalid', detail)
                continue
            pose = (data['forward'], data['lateral'], data['height'])
            if (not all(map(math.isfinite, pose)) or pose[0] <= 0
                    or not self.MIN_HEIGHT <= pose[2] <= self.MAX_HEIGHT):
                self._note_classification('pose_out_of_range', f'{detail} pose={pose}')
                continue
            clip_left = x1 < 10
            clip_right = rgb.width-x2 < 10
            clipped = clip_left or clip_right or min(y1, rgb.height-y2) < 10
            if require_class:
                if clipped:
                    self._note_classification('bbox_clipped', detail)
                    continue
                top = self._loc.fit_cube_top(depth, camera_tf.transform, box, pose)
                if top is None:
                    self._note_classification('top_fit_failed', detail)
                    continue
                pose, angle = top
                offset = math.dist(pose, anchor) if anchor is not None else None
                self._note_classification('top_fit_ok')
                if offset is not None and offset > self.ANCHOR_RADIUS:
                    self._note_classification(
                        'anchor_mismatch', f'{detail} delta={offset:.3f} m '
                        f'limit={self.ANCHOR_RADIUS:.3f} m '
                        f'grasp={tuple(round(value, 3) for value in pose)}')
                    continue
                data['angle'] = angle
            data.update(pose=pose, class_id=int(detection.class_id), confidence=confidence,
                        clipped=clipped, clipped_x=int(clip_right)-int(clip_left))
            candidates.append(data)
        if self._track:
            previous = self._track[0]
            matching = [d for d in candidates
                        if math.dist(d['pose'], previous['pose']) <= self.TRACK_RADIUS
                        and (not require_class or d['class_id'] == previous['class_id'])]
            if matching:
                return min(matching, key=lambda d: math.dist(d['pose'], previous['pose']))
        if anchor is not None:
            return min(candidates, key=lambda d: math.dist(d['pose'], anchor), default=None)
        return min(candidates, key=lambda d: d['bbox'][1], default=None)


class CubeLocateSkill:
    """找方块 + 粗定位（多后端）。detect = 异步 tick 驱动。

    backend：simulate（假数据）/ opencv（颜色分割+中心深度）/ yolo（CubeDetect 服务）。
    """

    def __init__(self, node, service='/cube_detector/detect', backend='simulate',
                 cmd_vel_topic='/cmd_vel', target_dist=0.25, dist_tol=0.03,
                 linear_speed=0.1, angular_speed=0.8, f_px=370.0,
                 align_tol_px=20.0, rot_skip_px=100.0,
                 imu_topic='/car1_base_driver/imu_raw', **kwargs):
        self._node = node
        self._service = service
        self._backend = backend
        self._simulate = (backend == 'simulate')
        self._client = None
        self._future = None
        self._loc = None
        if self._backend in ('opencv', 'yolo'):
            # f_px 透传给 OpenCVColorLocator（其参数名是 f_px）
            loc_kwargs = dict(kwargs)
            if 'f_px' not in loc_kwargs:
                loc_kwargs['f_px'] = f_px
            self._loc = OpenCVColorLocator(node, **loc_kwargs)
        self._top_sampler = CubeTopSampler(self._loc) if self._backend == 'yolo' else None
        self._target_dist = target_dist          # 目标距离 0.25m
        self._dist_tol = dist_tol                # 到位容差 ±0.03m
        self._linear_speed = linear_speed
        self._angular_speed = angular_speed
        self._align_tol_px = align_tol_px        # 画面居容忍差（中心 x 像素偏移）
        self._rot_skip_px = rot_skip_px          # 横向像素偏差 ≤ 此值跳过原地旋转，直接送前后
        self._fpx = f_px                         # 相机焦距(像素)：旋转居中时像素偏移→转角
        try:
            from geometry_msgs.msg import Twist
            self._Twist = Twist
        except Exception as e:
            self._node.get_logger().warn(f'Twist 消息导入失败: {e}')
            self._Twist = None
        self._cmd_pub = None
        self._cmd_vel_topic = cmd_vel_topic
        self._gyro_sample = None
        if self._cmd_vel_topic is not None and not self._simulate and self._angular_speed:
            from rclpy.qos import qos_profile_sensor_data
            from sensor_msgs.msg import Imu
            self._gyro_sub = node.create_subscription(
                Imu, imu_topic, self._on_gyro, qos_profile_sensor_data)

    def _ensure_client(self):
        if self._client is None:
            import car1_brics_msgs.srv
            from car1_brics_msgs.srv import CubeDetect
            self._client = self._node.create_client(CubeDetect, self._service)
        return self._client

    @property
    def target_dist(self):
        return self._target_dist

    # 找方块伪造：随机生成前方方块（LOCATE 阶段）——base_link 前方、左右可偏
    _fake_forward_range = (0.1, 0.3)     # z（前方深度）
    _fake_lateral_range = (-0.1, 0.1)    # x（左右偏离）

    _ROT_STEP_MAX_RAD = 0.20
    _TURN_TIMEOUT_S = 1.0
    _TURN_FEEDBACK_WAIT_S = 0.35
    _GYRO_MAX_AGE_S = 0.10
    _TURN_BASELINE_MAX_AGE_S = 0.05
    _TURN_CMD_PERIOD_S = 0.05
    _TURN_STOP_LEAD_S = 0.05
    _STILL_MAX_RAD_S = 0.06
    _REVERSE_LIMIT_RAD = 0.03
    _LIN_MAX_ADV_M = 0.08     # 单次前后推进上限 m（0.1m/s → ≤0.8s 脉冲；防碰撞/冲过头）

    def _on_gyro(self, msg):
        # The car's URDF mounts imu_link with the same axes as base_link.
        if msg.header.frame_id != 'imu_link' or msg.angular_velocity_covariance[0] < 0:
            return
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        age = (self._node.get_clock().now().nanoseconds - stamp) * 1e-9
        rate = float(msg.angular_velocity.z)
        if not math.isfinite(rate) or stamp <= 0 or not 0 <= age < self._GYRO_MAX_AGE_S:
            return
        if self._gyro_sample is None or stamp > self._gyro_sample[0]:
            self._gyro_sample = (stamp, rate, time.monotonic())

    def _wait_turn_baseline(self, executor):
        """Let pending gyro callbacks run while the chassis is stopped."""
        deadline = time.monotonic() + self._TURN_FEEDBACK_WAIT_S
        while True:
            check_mission_stop(self._node)
            now = time.monotonic()
            sample = self._gyro_sample
            if sample is not None and now - sample[2] < self._TURN_BASELINE_MAX_AGE_S:
                return sample
            if now >= deadline:
                return None
            executor.spin_once(timeout_sec=min(self._TURN_CMD_PERIOD_S, deadline - now))

    def turn_step(self, cmd, target_rad):
        """Turn by measured IMU angle and stop before the next image is taken."""
        if self._cmd_vel_topic is None:
            return SkillResult.fail("chassis motion disabled")
        try:
            executor = getattr(self._node, 'executor', None)
            if executor is None or cmd is None or not 0 < target_rad <= self._ROT_STEP_MAX_RAD:
                return SkillResult.fail('invalid turn command')
            speed = cmd.angular.z
            if not math.isfinite(speed) or speed == 0.0:
                return SkillResult.fail('invalid turn speed')

            sample = self._wait_turn_baseline(executor)
            if sample is None:
                return SkillResult.fail('IMU feedback unavailable before turn')
            stamp, rate, _ = sample
            if abs(rate) > self._STILL_MAX_RAD_S:
                return SkillResult.fail('base still rotating before turn')

            start = time.monotonic()
            direction = math.copysign(1.0, speed)
            angle = 0.0
            deadline = start + self._TURN_TIMEOUT_S
            next_publish = start
            while time.monotonic() < deadline:
                check_mission_stop(self._node)
                now = time.monotonic()
                latest_stamp, latest_rate, received_at = self._gyro_sample
                dt = (latest_stamp - stamp) * 1e-9
                feedback_age = now - received_at
                if feedback_age >= self._GYRO_MAX_AGE_S or dt >= self._GYRO_MAX_AGE_S:
                    return SkillResult.fail(
                        f'IMU feedback interrupted during turn '
                        f'(receive age {feedback_age*1000:.0f} ms, stamp gap {dt*1000:.0f} ms)')
                if dt > 0:
                    angle += direction * (rate + latest_rate) * 0.5 * min(dt, now - start)
                    stamp, rate = latest_stamp, latest_rate
                    if angle < -self._REVERSE_LIMIT_RAD:
                        return SkillResult.fail('IMU measured rotation opposite to command')
                    # Allow time for the next gyro sample and command delivery.
                    if angle + max(0.0, direction * rate) * self._TURN_STOP_LEAD_S >= target_rad:
                        self._node.get_logger().info(
                            f'[locate] 转向制动 IMU={angle:.3f}rad 目标={target_rad:.3f}rad')
                        return SkillResult.ok(data={'angle_at_stop_rad': direction * angle})
                if now >= next_publish:
                    self.publish_cmd(cmd)
                    next_publish = now + self._TURN_CMD_PERIOD_S
                wake = min(next_publish, received_at + self._GYRO_MAX_AGE_S, deadline)
                executor.spin_once(timeout_sec=max(0.0, wake - time.monotonic()))
            return SkillResult.fail(f'turn timed out: IMU angle {angle:.3f}/{target_rad:.3f} rad')
        finally:
            self.publish_cmd(self.stop_cmd())

    @classmethod
    def fake_detection(cls) -> dict:
        """伪造一次 cube 检测：前方 0.1~0.3m、左右 ±0.1m、与 base_link 同高(y=0)。

        ⚠️ 占位假数据：真实应来自自训 cube 单类模型 + 深度反投影 + TF，未实现。
        """
        return {
            'bbox': [0, 0, 100, 100],
            'x': round(random.uniform(*cls._fake_lateral_range), 4),   # 左右偏离
            'y': 0.0,                                                  # 与 base_link 同高
            'z': round(random.uniform(*cls._fake_forward_range), 4),    # 前方深度
            'has_depth': True,
            'confidence': 0.9,
        }

    def detect(self, use_camera_frame=True, wait_timeout=5.0) -> SkillResult:
        """找方块 + 深度粗定位。ok 的 data = {bbox, x, y, z, has_depth, confidence} 或 None。"""
        if self._backend == 'simulate':
            return SkillResult.ok(data=self.fake_detection())
        if self._backend == 'opencv':
            det = self._loc.detect(use_camera_frame=use_camera_frame)
            if det is None:
                return SkillResult.fail('no cube detected (opencv)')
            return SkillResult.ok(data=det)

        return self._top_sampler.tick(self._ensure_client())

    def reset_sampling(self):
        if self._top_sampler is not None:
            self._top_sampler.reset()

    # ---------- 视觉挪车（判距 -> 居中 -> 到 0.25m） ----------

    def guide_cmd(self, det: dict):
        """根据方块定位计算一次挪车 cmd_vel（分步：先原地旋转居中，再缓慢前后）。

        det: {bbox, x(左右), z(前方深度), ...}。目标：方块在画面水平居中(x→center_x_px) 且距 0.25m。
        - 方块水平不在画面中心（px 偏移 > align_tol_px）时只发 angular.z 原地旋转，
          不发前后，避免横向快速平移丢目标；偏移÷焦距≈目标转角，闭环收敛。
        - 水平居中后才按距离偏差缓慢 linear.x 逼近 target_dist。
        返回 Twist 或 None（已到位/可停止）。
        """
        if self._Twist is None or det is None:
            return None
        forward = det.get('forward', det.get('z', 0.0))
        dist_err = forward - self._target_dist
        cmd = self._Twist()
        cmd.linear.x = 0.0
        cmd.linear.y = 0.0
        cmd.angular.z = 0.0

        # ---- 阶段1：原地旋转让方块水平居中（bbox 中心 x 像素 vs 画面中心 cx）----
        pixel_cx = self._pixel_center_x(det)
        if pixel_cx is not None:
            center_px = self._image_center_x()
            offset_px = pixel_cx - center_px
            if abs(offset_px) > self._align_tol_px:
                # 目标偏右(offset>0)→需顺时针→angular.z<0；偏左→逆时针→angular.z>0
                yaw_err = offset_px / float(self._fpx) if self._fpx else 0.0
                yaw_err = max(-0.5, min(0.5, yaw_err))
                cmd.angular.z = self._angular_speed if yaw_err < 0 else -self._angular_speed
                self._node.get_logger().info(
                    f'[locate][guide] 原地旋转居中 px_offset={offset_px:.0f}'
                    f' yaw_err={yaw_err:.3f} w={cmd.angular.z:.3f}')
                return cmd
            # 居中：不旋转，继续前后

        # ---- 阶段2：居中后按距离偏差缓慢前后 ----
        if abs(dist_err) > self._dist_tol:
            cmd.linear.x = self._linear_speed if dist_err > 0 else -self._linear_speed
        self._node.get_logger().info(
            f'[locate][guide] forward={forward:.3f} dist_err={dist_err:.3f}'
            f' cmd(vx={cmd.linear.x:.3f})')
        return cmd

    def plan_step(self, det: dict, *, pan_deg=0.0) -> dict:
        """按一次检测算一步挪车，停稳后再取图。

        返回 dict 统一携带目标的偏移观测，供调用方在移动前打日志核对：
          px_offset — 目标中心相对画面中心的像素水平偏移（>0=偏右；None=无 bbox/像素信息）
          lat/fwd/hgt — 目标相对 base_link 的横向/前方/高度(m)
          mode/cmd — 'done' 已居中且到位；'rot' 转向；'lin' 前后推进
          turn_rad — 转向的最大单步目标角，dur — 直行脉冲时长
          info — 该步决策依据（像素偏角或距离偏差）
        调用方须「发短脉冲 → 显式停 → 停稳 → 再检测」（测停分离，移动中不做检测）。
        """
        forward = det.get('forward', det.get('z', 0.0))
        lateral = det.get('lateral', det.get('x', 0.0))
        height = det.get('height', det.get('y', 0.0))
        obs = {
            'px_offset': None, 'lat': float(lateral), 'fwd': float(forward),
            'hgt': float(height),
        }
        twist = self._Twist() if self._Twist is not None else None
        if self._cmd_vel_topic is None or twist is None or det is None:
            obs['mode'] = 'done'
            return obs
        twist.linear.x = 0.0
        twist.linear.y = 0.0
        twist.angular.z = 0.0

        # 阶段1：横向偏差 ≤ _rot_skip_px → 跳过原地旋转（底盘低速原地转易卡死/转不动），
        # 横向交给 CLASSIFY 反投影+IK 兜底抓取；偏差超过阈值才尝试旋转居中。
        # （offset>0=目标偏右→顺时针 w<0；偏左→逆时针 w>0）
        pixel_cx = self._pixel_center_x(det)
        rot_needed = False
        if pixel_cx is not None:
            center_px = self._image_center_x()
            offset_px = pixel_cx - center_px
            obs['px_offset'] = round(offset_px, 1)
            if self._fpx > 0:
                # Pixel offsets increase to the right; arm yaw increases to the left.
                yaw = math.atan2(offset_px, self._fpx) - math.radians(pan_deg)
                threshold = math.atan2(max(self._align_tol_px, self._rot_skip_px), self._fpx)
                rot_needed = abs(yaw) > threshold
        if rot_needed:
            step_rad = min(abs(yaw), self._ROT_STEP_MAX_RAD)
            twist.angular.z = self._angular_speed if yaw < 0 else -self._angular_speed
            obs.update({'mode': 'rot', 'cmd': twist, 'turn_rad': step_rad,
                        'info': f'yaw={yaw:.3f} step={step_rad:.3f}'})
            return obs

        # 阶段2：跳过旋转（或已居中），按距离偏差前后推进（dist_err>0=偏远→前进；<0=偏近→后退）
        dist_err = forward - self._target_dist
        if abs(dist_err) > self._dist_tol:
            adv = min(abs(dist_err), self._LIN_MAX_ADV_M)
            dur = adv / self._linear_speed if self._linear_speed else 0.0
            twist.linear.x = self._linear_speed if dist_err > 0 else -self._linear_speed
            obs.update({'mode': 'lin', 'cmd': twist, 'dur': dur,
                        'info': f'err={dist_err:.3f} adv={adv:.3f}'})
            return obs

        obs.update({'mode': 'done', 'cmd': twist, 'dur': 0.0})
        return obs

    def _image_center_x(self):
        """画面水平中心像素 x（取相机内参真值 cx，否则图像中心 cw/2）。"""
        if self._loc is not None:
            loc = self._loc
            ci = getattr(loc, '_cam_info', None)
            if ci and 'cx' in ci:
                return float(ci['cx'])
            if getattr(loc, '_cx', None) is not None:
                return float(loc._cx)
        return 320.0  # HP60C 默认 640 宽的中心

    def _pixel_center_x(self, det: dict):
        """取检测结果在 RGB 画面中的水平中心像素 x。无 bbox 返回 None。"""
        bbox = det.get('bbox')
        if bbox and len(bbox) >= 4:
            return (float(bbox[0]) + float(bbox[2])) / 2.0
        return None

    def stop_cmd(self):
        if self._Twist is None:
            return None
        return self._Twist()

    def publish_cmd(self, cmd):
        """发布 /cmd_vel（或 internal keeper），供底层驱动。"""
        if self._cmd_vel_topic is None or cmd is None:
            return
        if self._cmd_pub is None:
            self._cmd_pub = self._node.create_publisher(self._Twist, self._cmd_vel_topic, 10)
        self._cmd_pub.publish(cmd)


class CubeClassifySkill:
    """分类 + 角度（自训 18 类经典 YOLO，item_detect.rknn）。detect = 异步 tick 驱动。

    远端 cube_detector 输出 class_id，直接映射 cube_labels.items（18 类 class_id 直查）。

    误识别护栏：检测框置信度低于 _CONF_MIN 的一律丢弃（核对 yolo 常设 obj_thresh，
    筛低置信误检，避免把无物品处识别成物品抓错位置）。
    """

    # 误识别护栏：低于该置信度的检测框直接丢弃（不参与选目标）
    _CONF_MIN = 0.5

    def __init__(self, node, service='/cube_detector/detect', labels_file='cube_labels.yaml',
                 default_item='苹果', default_category='食品类', default_index=2,
                 simulate=True):
        self._node = node
        self._service = service
        data = load_config(labels_file)
        self._items = data.get('items', [])
        self._default_item = default_item
        self._default_category = default_category
        self._default_index = default_index
        self._simulate = simulate
        self._client = None
        self._future = None
        self._top_sampler = None
        if not simulate:
            locator = OpenCVColorLocator(node, f_px=594.5, base_z_cam=0.16)
            self._top_sampler = CubeTopSampler(locator)

    def _ensure_client(self):
        if self._client is None:
            from car1_brics_msgs.srv import CubeDetect
            self._client = self._node.create_client(CubeDetect, self._service)
        return self._client

    # 分类伪造：从 cube_labels.items 随机挑一个
    @classmethod
    def fake_classify(cls, items, default):
        """伪造一次分类：随机类别之一。

        ⚠️ 占位假数据：真实应来自 YOLO(COCO) 模型 + coco->大类 映射。
        """
        if items:
            item = random.choice(items)
            name = item.get('name', default.get('name', '苹果'))
            category = item.get('category', default.get('category', '食品类'))
            index = item.get('index', default.get('index', 2))
        else:
            name = default.get('name', '苹果')
            category = default.get('category', '食品类')
            index = default.get('index', 2)
        return {
            'item_name': name,
            'category': category,
            'index': index,
            'angle': round(random.uniform(-1.57, 1.57), 4),
        }

    def classify(self, use_camera_frame=True, wait_timeout=5.0) -> SkillResult:
        """分类 + 角度。ok 的 data = {item_name, category, index, angle}。

        基于 /cube_detector/detect（自训 18 类经典 YOLO，item_detect.rknn），
        取最高置信度 class_id 直接查 cube_labels.items（class_id 直查，无 COCO 中间层）。
        经典模型无旋转角度头，angle 恒为 0。
        """
        if self._simulate:
            data = self.fake_classify(
                self._items,
                {'name': self._default_item, 'category': self._default_category,
                 'index': self._default_index},
            )
            return SkillResult.ok(data=data)

        client = self._ensure_client()
        if self._future is None:
            if not client.service_is_ready():
                return SkillResult.fail('CubeDetect service not ready')
            from car1_brics_msgs.srv import CubeDetect
            req = CubeDetect.Request()
            req.use_latest_camera_frame = use_camera_frame
            self._future = client.call_async(req)
            return SkillResult.running()

        if not self._future.done():
            return SkillResult.running()

        resp = self._future.result()
        self._future = None
        if resp is None or not resp.success:
            err = resp.error if resp is not None else 'no response'
            return SkillResult.fail(err or 'cube_detector failed')

        if not resp.detections:
            return SkillResult.fail('no item detected')

        # 误识别护栏：丢弃低于 _CONF_MIN 的置信度检测，避免把无物品处误识别成物品
        high_conf = [d for d in resp.detections if float(d.confidence) >= self._CONF_MIN]
        if not high_conf:
            self._node.get_logger().warn(
                f'[classify] 全部检测置信度 < {self._CONF_MIN}，判为无物品')
            return SkillResult.fail('no item above conf threshold')
        best = max(high_conf, key=lambda d: d.confidence)
        # 自训 18 类：class_id 直查 cube_labels.items
        item = _lookup(self._items, best.class_id)
        if item is not None:
            return SkillResult.ok(data={
                'item_name': item.get('name', best.item_name),
                'category': item.get('category', self._default_category),
                'index': item.get('index', self._default_index),
                'angle': 0.0,
                'confidence': float(best.confidence),
                'class_id': int(best.class_id),
            })
        # 兜底：仍按原生 item 字段
        if best.item_name or best.category:
            return SkillResult.ok(data={
                'item_name': best.item_name,
                'category': best.category,
                'index': best.category_index,
                'angle': 0.0,
                'confidence': float(best.confidence),
                'class_id': int(best.class_id),
            })
        return SkillResult.fail('no item matched')

    # ---------- 跨帧聚合分类（连续采样，窗口内收集，结束统一决策） ----------

    def reset_sampling(self):
        if self._top_sampler is not None:
            self._top_sampler.reset()

    def start_floor_check(self):
        self._floor_deadline = time.monotonic() + 5.0
        self._floor_stamp = self._node.get_clock().now().nanoseconds
        self._floor_candidate = (None, 0)

    def check_pickup_floor(self, pose):
        """Confirm the original pickup area is visible and clear or still occupied."""
        from rclpy.time import Time
        if time.monotonic() >= self._floor_deadline:
            return 'unconfirmed'
        loc = self._top_sampler._loc
        rgb, depth = loc._rgb, loc._depth
        if rgb is None or depth is None or loc._tf_buffer is None:
            return 'running'
        stamp = CubeTopSampler._stamp(depth)
        age = self._node.get_clock().now().nanoseconds - stamp
        if stamp <= self._floor_stamp or not 0 <= age <= CubeTopSampler.MAX_AGE_NS:
            return 'running'
        camera_time = Time.from_msg(depth.header.stamp)
        if not loc._tf_buffer.can_transform(loc._base_frame, loc._cam_frame, camera_time):
            return 'running'
        self._floor_stamp = stamp
        _, d16 = loc._frames(rgb, depth)
        if d16 is None:
            return 'running'
        tf = loc._tf_buffer.lookup_transform(loc._base_frame, loc._cam_frame, camera_time)
        status = loc.pickup_floor_state(d16, tf.transform, pose)
        previous, count = self._floor_candidate
        self._floor_candidate = status, count + 1 if status == previous else 1
        return status if status is not None and self._floor_candidate[1] >= 2 else 'running'

    def classify_continuous_tick(self, anchor):
        """Recognize the top previously localized within the same stationary view."""
        if anchor is None:
            self._node.get_logger().warn('[CLASSIFY_CUBE] 拒绝分类，缺少定位点')
            return 'fail', None
        result = self._top_sampler.tick(self._ensure_client(), anchor, require_class=True)
        if not result.success:
            return ('running' if result.message == 'running' else 'fail'), None
        data = result.data
        item = _lookup(self._items, data['class_id'])
        if item is None:
            self._node.get_logger().warn(
                f'[CLASSIFY_CUBE] 类别未配置 class_id={data["class_id"]} conf={data["confidence"]:.3f}')
            return 'fail', None
        return 'ok', {
            **data,
            'item_name': item['name'],
            'category': item['category'],
            'index': item['index'],
        }
