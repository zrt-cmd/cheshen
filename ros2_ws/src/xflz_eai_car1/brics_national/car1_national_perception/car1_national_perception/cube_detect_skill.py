"""国赛 CubeDetectSkill：视觉 YOLO 识别物品 → 深度反投影算 base_link 位置。

参考 brics `CubeLocateSkill`（yolo 后端）的 detect 流程：调 `/cube_detector/detect`
拿到 bbox → 取最高/最靠上目标 → 用 `DepthLocator.get_pose(bbox)` 深度反投影算
base_link 位置 (x,y,z)。供探索节点 / 后续抓取节点复用。

detect() 为阻塞同步（内部 spin_until_future），适合快速调用点（单帧 < 200ms）。
"""
from car1_national_msgs.srv import CubeDetect


class CubeDetectSkill:
    # 置信度护栏：低于该值的检测框丢弃（参考 brics CubeClassifySkill._CONF_MIN=0.5）
    CONF_MIN = 0.5

    def __init__(self, node, service='/cube_detector/detect', locator=None,
                 conf_min=0.5, pick='top'):
        self._node = node
        self._service = service
        self._client = None
        self._loc = locator          # DepthLocator（或 None = 只检出不定位）
        self.conf_min = float(conf_min)
        self.pick = pick             # 'topmost'(y1 最小=最靠上) 或 'best'(置信度最高)

    def _ensure_client(self):
        if self._client is None:
            self._client = self._node.create_client(CubeDetect, self._service)
        return self._client

    def _pick_detection(self, detections):
        dets = [d for d in detections
                if float(d.confidence) >= self.conf_min]
        if not dets:
            return None
        if self._pick == 'best':
            return max(dets, key=lambda d: float(d.confidence))
        # 默认最靠上（俯视时 y1 最小是目标物品，参考 brics）
        return min(dets, key=lambda d: int(d.bbox[1]))

    def detect(self, use_camera_frame=True, wait_timeout=0.3) -> dict | None:
        """单次 YOLO + 深度定位。返回 {bbox, class_id, confidence, x, y, z, ...} 或 None。

        - 未检出 / 低于置信度 -> None
        - 有 DepthLocator 且深度有效 -> 带 base_link (x,y,z)
        - 无定位器 / 深度无效 -> 只带 bbox（x/y/z=0）
        """
        client = self._ensure_client()
        if not client.service_is_ready():
            return None
        req = CubeDetect.Request()
        req.use_latest_camera_frame = use_camera_frame
        import rclpy
        fut = client.call_async(req)
        rclpy.spin_until_future_complete(self._node, fut, timeout_sec=wait_timeout)
        if not fut.done():
            return None
        resp = fut.result()
        if resp is None or not resp.success or not resp.detections:
            return None
        det = self._pick_detection(resp.detections)
        if det is None:
            return None

        out = {
            'bbox': list(det.bbox),
            'class_id': int(det.class_id),
            'confidence': float(det.confidence),
        }
        # 深度反投影：base_link 位置
        pose = None
        if self._loc is not None:
            try:
                pose = self._loc.get_pose(list(det.bbox))
            except Exception as e:
                self._node.get_logger().warn(f'深度定位失败: {e}')
        if pose is not None:
            out.update(pose)          # 带 x,y,z / has_depth=True
        else:
            out.update({'x': 0.0, 'y': 0.0, 'z': 0.0, 'has_depth': False})
        return out

    def lookup_item(self, items):
        """按 class_id 查 cube_labels items 返回条目（名称/大类/index）。"""
        for it in items:
            if it.get('class_id') == self._last_class_id:
                return it
        return None