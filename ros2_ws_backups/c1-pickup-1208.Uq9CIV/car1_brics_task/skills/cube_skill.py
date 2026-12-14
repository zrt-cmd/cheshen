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
import random
import math

from .base_skill import SkillResult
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

        # 相机输入（最近帧缓存），全用 SensorDataQoS 对齐底层相机（BestEffort 取最新帧）
        self._rgb = None
        self._depth = None
        import rclpy, os
        qos = rclpy.qos.QoSProfile(
            reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT,
            history=rclpy.qos.HistoryPolicy.KEEP_LAST, depth=1)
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

    def _on_depth(self, msg):
        self._depth = msg

    def _on_cam_info(self, msg):
        k = list(msg.k)
        if len(k) >= 9 and k[0] > 0:
            self._cam_info = {'fx': float(k[0]), 'cx': float(k[2]), 'cy': float(k[5])}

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

    def _bbox_to_base(self, box, d16):
        x1, y1, x2, y2 = box
        cx = (x1 + x2) / 2.0
        cy = (y1 + y2) / 2.0
        z = self._bbox_depth_m(box, d16)
        if z <= 0.05 or math.isnan(z):
            return None
        # 反投影内参：优先真值 camera_info（fx/cx/cy），否则回退 f_px/图像中心
        fx = self._cam_info['fx'] if self._cam_info else self._fpx
        ppx = self._cam_info['cx'] if self._cam_info else self._cx
        ppy = self._cam_info['cy'] if self._cam_info else self._cy
        dx = (cx - ppx) / fx * z   # 相机光学系 x（右+）
        dy = (cy - ppy) / fx * z   # 相机光学系 y（下+）——注意camera_depth_optical_frame 的 z 朝前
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
            tf = self._tf_buffer.lookup_transform(
                self._base_frame,   # target: base_link
                self._cam_frame,    # source: camera optical
                (rclpy.time.Time.from_msg(self._rgb.header.stamp)
                 if self._require_tf else rclpy.time.Time()),
                timeout=rclpy.duration.Duration(seconds=0.2))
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

    def _frames(self):
        if self._cv is None:
            import cv2, numpy as np
            from cv_bridge import CvBridge
            self._cv, self._np, self._bridge = cv2, np, CvBridge()
        try:
            bgr = self._bridge.imgmsg_to_cv2(self._rgb, desired_encoding='bgr8')
            # 深度：HP60C depth0 编码为 16UC1（uint16 毫米），直接 passthrough 保持原始值
            d = self._bridge.imgmsg_to_cv2(self._depth, desired_encoding='passthrough')
        except Exception as e:
            self._node.get_logger().warn(f'cv bridge 失败: {e}')
            return None, None
        return bgr, d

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


class CubeLocateSkill:
    """找方块 + 粗定位（多后端）。detect = 异步 tick 驱动。

    backend：simulate（假数据）/ opencv（颜色分割+中心深度）/ yolo（CubeDetect 服务）。
    """

    def __init__(self, node, service='/cube_detector/detect', backend='simulate',
                 cmd_vel_topic='/cmd_vel', target_dist=0.25, dist_tol=0.03,
                 linear_speed=0.1, angular_speed=0.8, f_px=370.0,
                 align_tol_px=20.0, rot_skip_px=100.0, **kwargs):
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

    # plan_step 单步转角/时长设计：转速管"轮子能不能转起来"，角度封顶管"不出画面"。
    #  - 角度小→时长短，但时长必须 ≥ _ROT_MIN_S（底盘启动延迟/静摩擦远大于理想时长，太短车根本不动，
    #    日志表现为 dur=0.1s 车纹丝不动）；宁略过头靠重测修正，也不让车因脉冲过短而原地不动。
    #  - 角度大→时长仍受 _ROT_STEP_MAX_RAD/转速 限制，单步转角 ≤0.2rad ≪ 半视场，不会甩出画面。
    _ROT_STEP_MAX_RAD = 0.20  # 单步最大转角(rad)：0.8rad/s → 最大 ~0.25s（但受 _ROT_MIN_S 抬升）
    _ROT_MIN_S = 0.45         # 单步旋转脉冲时长下限(s)：0.8rad/s → 每步至少转 ~0.36rad≈20.6°
                              # （宁略过头由闭环修正，也不让车因 <启动延迟 而一动不动）
    _LIN_MAX_ADV_M = 0.08     # 单次前后推进上限 m（0.1m/s → ≤0.8s 脉冲；防碰撞/冲过头）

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

        # yolo 后端：CubeDetect 服务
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
            return SkillResult.fail('no cube detected')
        # LOCATE 关注“最靠上”的目标：机械臂俯视时，画面 y1 最小通常是目标方块。
        best = min(resp.detections, key=lambda d: int(d.bbox[1]))
        det = self._loc.detect_bbox(best.bbox) if self._loc is not None else None
        if det is None:
            return SkillResult.fail('cube center depth unavailable (yolo)')
        det.update({
            'bbox': list(best.bbox),
            'confidence': float(best.confidence),
        })
        return SkillResult.ok(data=det)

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

    def plan_step(self, det: dict) -> dict:
        """按一次检测算一步挪车：先确定偏差 → 一次性慢速移到目标姿态（返回短脉冲 cmd）。

        返回 dict 统一携带目标的偏移观测，供调用方在移动前打日志核对：
          px_offset — 目标中心相对画面中心的像素水平偏移（>0=偏右；None=无 bbox/像素信息）
          lat/fwd/hgt — 目标相对 base_link 的横向/前方/高度(m)
          mode/cmd/dur — 'done' 已居中且到位；'rot'/'lin' 需发一条短脉冲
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
        if twist is None or det is None:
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
            rot_needed = abs(offset_px) > max(self._align_tol_px, self._rot_skip_px)
        if rot_needed:
            offset_px = obs['px_offset']
            yaw = offset_px / float(self._fpx) if self._fpx else 0.0
            if self._angular_speed:
                # 单步转角 = min(还需转的角度, 上限)：保证不甩出画面；
                # 时长带 _ROT_MIN_S 下限：保证超过底盘启动延迟真正转起来（否则 dur 过短车不动）
                step_rad = min(abs(yaw), self._ROT_STEP_MAX_RAD)
                dur = max(step_rad / self._angular_speed, self._ROT_MIN_S)
            else:
                step_rad, dur = 0.0, 0.0
            twist.angular.z = self._angular_speed if yaw < 0 else -self._angular_speed
            obs.update({'mode': 'rot', 'cmd': twist, 'dur': dur,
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
        if cmd is None:
            return
        if self._cmd_pub is None:
            self._cmd_pub = self._node.create_publisher(self._Twist, '/cmd_vel', 10)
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
        # 跨帧聚合采样窗口
        self._win_mode = False
        self._win_end = 0.0
        self._win_best = None      # 窗口内 best = {class_id, confidence, bbox, y1}
        self._win_first_start = 0.0
        # 深度反投影：复用 OpenCVColorLocator（订阅 depth/TF/camera_info），
        # 供分类框 bbox 中心反投影出 base_link 抓取点（_bbox_center_to_base）。
        self._loc = None
        if not self._simulate:
            try:
                self._loc = OpenCVColorLocator(
                    node, f_px=594.5, base_z_cam=0.16,
                    rgb_topic='/ascamera_hp60c/camera_publisher/rgb0/image',
                    depth_topic='/ascamera_hp60c/camera_publisher/depth0/image_raw')
            except Exception as e:
                self._node.get_logger().warn(f'分类反投影定位器不可用: {e}')
                self._loc = None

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

    # 聚合窗口时长（秒）。作为安全上限；实际以帧数 _AGG_FRAMES 先到截止。
    _AGG_WINDOW = 3.0
    # 收满多少帧检测即决出分类（不等到 3s）。够 10~20 帧已能稳定选"最靠上目标"。
    _AGG_FRAMES = 15
    # 多目标时选"出现过的最靠上目标"（y1 最小）。bbox=(x1,y1,x2,y2)，y 向下增大。
    _PICK_TOP = True

    def reset_sampling(self):
        """清空聚合窗口状态。每次进入 CLASSIFY 前调用。"""
        self._win_mode = False
        self._win_best = None      # 窗口内选中的目标 {class_id, confidence, bbox, y1}
        self._win_end = 0.0
        self._win_started = False
        self._win_frames = 0       # 已收真实检测帧数
        self._future = None

    def start_sampling(self, window=3.0):
        """打开聚合窗口（重置帧计数）。返回本次窗口结束时刻（time.time）。"""
        import time
        self._win_mode = True
        self._win_started = True
        self._win_end = time.time() + window
        self._win_best = None
        self._win_frames = 0
        return self._win_end

    @property
    def _sampling_running(self) -> bool:
        import time
        return self._win_mode and (not self._win_started or time.time() < self._win_end)

    def _win_result(self, best) -> dict | None:
        """把窗口选中的目标映射成完整 classify dict。

        best 含 class_id/confidence/y1/bbox。返回 dict 增加 bbox + 抓取点 x/y/z
        （bbox 中心反投影到 base_link），供 GRASP 直接抓取。
        """
        if best is None:
            return None
        cid = best['class_id']
        item = _lookup(self._items, cid)
        if item is None:
            item = {'name': self._default_item, 'category': self._default_category,
                    'index': self._default_index}
        out = {'item_name': item.get('name', self._default_item),
               'category': item.get('category', self._default_category),
               'index': item.get('index', self._default_index),
               'angle': 0.0, 'confidence': best.get('confidence', 0.0),
               'class_id': cid}
        gx, gy, gz = self._bbox_center_to_base(best.get('bbox'))
        out['x'], out['y'], out['z'] = gx, gy, gz
        out['bbox'] = best.get('bbox')
        return out

    def _classify_all(self, use_camera_frame=True, wait_timeout=5.0):
        """调 cube_detector 服务取一帧全部检测框（连续采样用）。

        返回：
          None  —— 请求在途/服务未就绪（未拿到本轮响应，不计帧）
          list  —— 实际响应（可能为空 = 本帧无检测），供聚合计数
        元素为 {class_id, confidence, bbox}（原始检测，未选目标）。
        """
        if self._simulate:
            if not self._items:
                return []
            return [{'class_id': self._items[0].get('class_id', 0),
                     'confidence': 0.9, 'bbox': [0, 0, 100, 100]}]
        client = self._ensure_client()
        if self._future is None:
            if not client.service_is_ready():
                return None
            from car1_brics_msgs.srv import CubeDetect
            req = CubeDetect.Request()
            req.use_latest_camera_frame = use_camera_frame
            self._future = client.call_async(req)
            return None   # 请求在途，下 tick 取结果
        if not self._future.done():
            return None
        fut, self._future = self._future, None
        resp = fut.result()
        if resp is None or not resp.success:
            return []
        return [{'class_id': int(d.class_id), 'confidence': float(d.confidence),
                 'bbox': list(d.bbox)} for d in resp.detections]

    def _pick_best(self, dets):
        """从一帧检测里选目标：先过滤低置信误检，再选 y1 最小（最靠上）的框。

        跨帧聚合核心：单帧不锁死，把本帧最靠上的框更新进窗口 best，
        由窗口统一决策。返回 (y1, det) 或 None。
        """
        if not dets:
            return None
        best = None
        for d in dets:
            if float(d.get('confidence', 0.0)) < self._CONF_MIN:
                continue  # 误识别护栏：丢弃低置信框
            bbox = d.get('bbox') or []
            if len(bbox) < 4:
                continue
            y1 = float(bbox[1])
            if best is None or y1 < best[0]:
                best = (y1, d)
        return best

    def _update_window_best(self, dets):
        """把本帧检测聚合进窗口：选出现过的最靠上目标（y1 最小）。

        dets 为 None = 请求在途/未就绪（本轮未拿到响应），不计帧、不聚合。
        dets 为 list = 实际响应（含空列表 = 本帧无检测），计一帧并聚合。
        累计 _win_frames ≥ _AGG_FRAMES 或时间到 _win_end → 关闭窗口返回 False。
        """
        import time
        now = time.time()
        if not self._win_mode:
            self.start_sampling()
        if dets is not None:
            self._win_frames += 1
            picked = self._pick_best(dets)
            if picked is not None:
                y1, d = picked
                cur = self._win_best
                if cur is None or y1 < cur['y1']:
                    self._win_best = {'class_id': d['class_id'],
                                      'confidence': d['confidence'],
                                      'bbox': d['bbox'],
                                      'y1': y1}
        if self._win_frames >= self._AGG_FRAMES or now >= self._win_end:
            self._win_mode = False
            return False
        return True

    def _bbox_center_to_base(self, bbox) -> tuple:
        """bbox 中心像素 → 深度(mm) → 反投影 → base_link (x,y,z)。

        复用 OpenCVColorLocator 的深度读取（中心深度失效时用框内有效深度中位数）。
        反投影用 camera_info 真值 fx/cx/cy（无则回退 f_px/图像中心），TF 转 base_link。
        返回 (x,y,z) 或 (None,None,None)。
        """
        if bbox is None or len(bbox) < 4:
            return (None, None, None)
        x1, y1, x2, y2 = bbox
        loc = getattr(self, '_loc', None)
        if loc is None:
            return (None, None, None)
        try:
            if loc._rgb is None or loc._depth is None:
                return (None, None, None)
            d16 = loc._frames()[1]
            if d16 is None:
                return (None, None, None)
            cx = (x1 + x2) / 2.0
            cy = (y1 + y2) / 2.0
            z = loc._bbox_depth_m(bbox, d16)
            if z <= 0.05 or math.isnan(z):
                return (None, None, None)
            fx = loc._cam_info['fx'] if loc._cam_info else loc._fpx
            ppx = loc._cam_info['cx'] if loc._cam_info else loc._cx
            ppy = loc._cam_info['cy'] if loc._cam_info else loc._cy
            dx = (cx - ppx) / fx * z
            dy = (cy - ppy) / fx * z
            import rclpy.time
            from geometry_msgs.msg import PointStamped
            from tf2_geometry_msgs import do_transform_point
            cam_point = PointStamped()
            cam_point.header.frame_id = loc._cam_frame
            cam_point.point.x = float(dx)
            cam_point.point.y = float(dy)
            cam_point.point.z = float(z)
            tf = loc._tf_buffer.lookup_transform(
                loc._base_frame, loc._cam_frame,
                rclpy.time.Time(), timeout=rclpy.duration.Duration(seconds=0.2))
            base_pt = do_transform_point(cam_point, tf)
            return (round(base_pt.point.x, 4), round(base_pt.point.y, 4),
                    round(base_pt.point.z, 4))
        except Exception:
            return (None, None, None)

    def classify_continuous_tick(self, use_camera_frame=True):
        """跨帧聚合分类一次 tick（同步阻塞单帧），供状态机循环抽帧调用。

        窗口内每 tick 调一次 YOLO，收集全部检测框；窗口内选"出现过的最靠上
        目标"（y1 最小，跨帧聚合不逐帧锁死）。窗口结束（收满 _AGG_FRAMES 帧
        或超 _AGG_WINDOW 时间，先到为准）统一决策：
            ('running', None)  — 窗口未结束，调用方继续 tick；
            ('ok',    dict)    — 窗口结束，返回选中的最靠上目标（含 bbox + 抓取点）；
            ('fail',  None)    — 窗口结束仍无任何检测（调用方落默认大类）。
        """
        import time
        now = time.time()
        if not self._win_mode:
            self.start_sampling()
            return ('running', None)
        if now >= self._win_end:
            self._win_mode = False
            data = self._win_result(self._win_best)
            if data is None:
                return ('fail', None)
            return ('ok', data)
        if self._win_frames >= self._AGG_FRAMES:
            self._win_mode = False
            data = self._win_result(self._win_best)
            if data is None:
                return ('fail', None)
            return ('ok', data)
        dets = self._classify_all(use_camera_frame=use_camera_frame)
        self._update_window_best(dets)
        return ('running', None)
