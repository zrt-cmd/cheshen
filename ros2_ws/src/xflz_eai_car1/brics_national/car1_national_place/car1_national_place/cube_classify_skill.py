"""国赛 CubeClassifySkill：识别物品类别（item_name / category / index）供 TTS 播报。

从 brics `CubeClassifySkill` 精简的单次分类：调 `/cube_detector/detect`(18类普通 YOLO)
→ 置信度护栏(≥CONF_MIN) → 取最高置信度 → `cube_labels.yaml` class_id 直查 name/category/index
→ angle 恒 0（经典 YOLO 无角度头）。
用于投放节点抓取后分类播报。
"""
import rclpy

from car1_national_msgs.srv import CubeDetect
from .yaml_loader import load_config
from .base_skill import SkillResult


def _lookup(items, class_id):
    if class_id is None:
        return None
    for it in items:
        if it.get('class_id') == class_id:
            return it
    return None


class CubeClassifySkill:
    _CONF_MIN = 0.5

    def __init__(self, node, service='/cube_detector/detect', labels_file='cube_labels.yaml'):
        self._node = node
        self._service = service
        data = load_config(labels_file)
        self._items = data.get('items', [])
        self._client = None

    def _ensure_client(self):
        if self._client is None:
            self._client = self._node.create_client(CubeDetect, self._service)
        return self._client

    def classify(self, use_camera_frame=True, wait_timeout=5.0) -> SkillResult:
        """单次分类。ok.data = {item_name, category, index, angle(0), confidence, class_id}。"""
        client = self._ensure_client()
        if not client.service_is_ready():
            return SkillResult.fail('CubeDetect service not ready')
        req = CubeDetect.Request()
        req.use_latest_camera_frame = use_camera_frame
        fut = client.call_async(req)
        rclpy.spin_until_future_complete(self._node, fut, timeout_sec=wait_timeout)
        if not fut.done():
            return SkillResult.running()
        resp = fut.result()
        if resp is None or not resp.success or not resp.detections:
            return SkillResult.fail('no item detected')
        high_conf = [d for d in resp.detections if float(d.confidence) >= self._CONF_MIN]
        if not high_conf:
            return SkillResult.fail('no item above conf threshold')
        best = max(high_conf, key=lambda d: float(d.confidence))
        it = _lookup(self._items, best.class_id)
        if it is None:
            return SkillResult.fail(f'unknown class_id {best.class_id}')
        return SkillResult.ok(data={
            'item_name': it.get('name', '物品'),
            'category': it.get('category', '食品类'),
            'index': it.get('index', 2),
            'angle': 0.0,
            'confidence': float(best.confidence),
            'class_id': int(best.class_id),
        })