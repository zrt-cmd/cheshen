"""仓库 OCR 能力封装：识别标识牌 + 标签匹配 + 建映射表。

设计（需求 00_需求规格.md FR-2、技术方案 01_技术方案.md 阶段 0）：
- 启动后第一步，在起点位置（机械臂观察姿态）调 OCR 识别一帧 RGB。
- 按文字行从左到右匹配 3 类关键字（食品仓库/日用品仓库/电子产品仓库），
  依次映射 warehouse_A / warehouse_B / warehouse_C。
- 只调一次、不重试；识别齐 3 类则映射完成，否则留给调用方决定（不阻塞任务）。
"""
from .base_skill import SkillResult, wait_future
from ..utils.yaml_loader import load_config


def _label_hit_x(line, text_offset: int, text_width: int) -> float:
    """按文本内位置估算一个匹配片段在图像中的中心 x。"""
    b = getattr(line, 'box', None)
    if b is None or len(b) < 4:
        return float(text_offset + text_width / 2.0)
    x1, x2 = float(b[0]), float(b[2])
    length = max(1, len(line.text))
    ratio = (text_offset + text_width / 2.0) / length
    return x1 + ratio * (x2 - x1)


class WarehouseSkill:
    def __init__(self, node, service='/ocr_node/ocr', labels_file='warehouse_labels.yaml',
                 simulate=True, warehouse_names=None):
        self._node = node
        self._service = service
        data = load_config(labels_file)
        self._labels = data.get('labels', [])
        self._client = None
        self._simulate = simulate
        self._sim_labels = [e['canonical'] for e in self._labels]
        self._warehouse_names = list(warehouse_names or ('warehouse_A', 'warehouse_B', 'warehouse_C'))

    # -- 服务调用 --
    def _ensure_client(self):
        if self._client is None:
            from car1_brics_msgs.srv import OcrInfer
            self._client = self._node.create_client(OcrInfer, self._service)
        return self._client

    def _ocr(self, wait_timeout=3.0, *, image=None):
        client = self._ensure_client()
        if not client.service_is_ready():
            self._last_error = 'OCR service not ready'
            return None
        from car1_brics_msgs.srv import OcrInfer
        req = OcrInfer.Request()
        req.use_latest_camera_frame = image is None
        if image is not None:
            req.image = image
        future = client.call_async(req)
        res = wait_future(self._node, future, timeout=wait_timeout)
        if not res.success:
            self._last_error = res.message
            return None
        return res.data

    def sign_box(self, image, label):
        """Locate the selected sign in the exact image paired with depth."""
        data = self._ocr(image=image)
        if data is None:
            return None
        boxes = []
        for line in data.lines:
            hits = self._label_hits(line)
            if (line.confidence < .45 or len(hits) != 1 or hits[0][1] != label
                    or len(line.box) != 8):
                continue
            x, y = line.box[::2], line.box[1::2]
            box = (min(x), min(y), max(x), max(y))
            if 3 <= box[0] < box[2] < image.width - 3 and 3 <= box[1] < box[3] < image.height - 3:
                boxes.append((float(line.confidence), box))
        return max(boxes, key=lambda item: item[0])[1] if boxes else None

    def match_label(self, text: str) -> str | None:
        """把 OCR 文本匹配到 3 个标准标签之一，未命中返回 None。"""
        for entry in self._labels:
            canonical = entry['canonical']
            for alias in entry.get('aliases', [canonical]):
                if canonical in text or alias in text:
                    return canonical
        return None

    def _label_hits(self, line):
        """提取一行中的全部标签；一行包含多块标识牌时按片段位置区分。"""
        text = line.text or ''
        hits = []
        for entry in self._labels:
            canonical = entry['canonical']
            best = None
            for alias in entry.get('aliases', [canonical]):
                offset = text.find(alias)
                if offset < 0:
                    continue
                hit_x = _label_hit_x(line, offset, len(alias))
                if best is None or hit_x < best[0]:
                    best = (hit_x, canonical, float(line.confidence), offset)
            if best is not None:
                hits.append(best)
        return hits

    # ---------- 一次性建映射（起点原位，一帧从左到右） ----------

    def build_map_from_left_to_right(self, ctx=None, wait_timeout=3.0,
                                     conf_threshold=0.0) -> bool:
        """OCR 一帧按左->右匹配并映射 A/B/C（支持多次调用，幂等）。

        一帧 OCR 至少完整命中 3 类才重建映射，避免早期只看到 1 类时
        把该类错误固定到 A，也避免后续补扫与旧半成品映射合并。
        命中不足 3 类时不写映射，交给上层重试。
        """
        canonicals = {e['canonical'] for e in self._labels}
        if canonicals.issubset(set(ctx.warehouse_map.keys())):
            return True

        data = self._ocr(wait_timeout=wait_timeout)
        if data is None:
            if ctx is not None:
                ctx.last_error = 'ocr failed'
            return False

        hits = []
        for line in data.lines or []:
            hits.extend(self._label_hits(line))
        hits.sort(key=lambda hit: hit[0])    # 从左到右
        labels = [label for _, label, _, _ in hits]
        if len(set(labels)) < len(self._labels):
            self._node.get_logger().warn(
                f'[warehouse] OCR 命中不足 3 类（{sorted(set(labels))}），不更新映射')
            return False

        # 完整一帧可以覆盖早期不完整/错误映射
        seen = {}
        used = set()
        for _, label, _, _ in hits:
            if label in seen:
                continue
            avail = [w for w in self._warehouse_names if w not in used]
            if not avail:
                break
            seen[label] = avail[0]
            used.add(avail[0])
            self._node.get_logger().info(
                f'[warehouse] 左->右 {label} = {avail[0]}')
        ctx.warehouse_map.clear()
        ctx.warehouse_map.update(seen)
        return canonicals.issubset(set(ctx.warehouse_map.keys()))

    def missing_canonicals(self, ctx) -> list:
        """尚未匹配的类别列表。"""
        canonicals = {e['canonical'] for e in self._labels}
        return [c for c in self._labels if c['canonical'] not in ctx.warehouse_map]

    def auto_fill_missing(self, ctx, seen=None):
        """恰缺 1 类时，把缺失类别填到剩余未分配的仓库（物理上通常=C）。

        只在 len(seen)==2 时填充，避免猜错；seen 为空时用 ctx.warehouse_map。
        """
        if seen is None:
            seen = ctx.warehouse_map
        if len(seen) != 2:
            return
        used = set(seen.values())
        avail = [w for w in self._warehouse_names if w not in used]
        if len(avail) != 1:
            return
        for entry in self._labels:
            if entry['canonical'] not in seen:
                seen[entry['canonical']] = avail[0]
                self._node.get_logger().info(
                    f'[warehouse] 自动填充 {entry["canonical"]} = {avail[0]}（缺1类）')
                return

    # ---------- 沿用：按 waypoint 逐仓识别（保留兼容旧流程） ----------

    def detect_label(self, ctx=None, wait_timeout=3.0) -> SkillResult:
        """调 OCR 服务识别当前相机帧里的仓库标签，返回置信度最高的匹配。

        阻塞 wait_timeout 秒内等待 OCR 完成（单次 <500ms）。未匹配返回 fail。
        """
        if self._simulate:
            idx = (ctx.scan_index if ctx is not None else 0) % len(self._sim_labels)
            return SkillResult.ok(data={'label': self._sim_labels[idx], 'confidence': 0.99})

        data = self._ocr(wait_timeout=wait_timeout)
        if data is None:
            return SkillResult.fail(self._last_err or 'ocr failed')
        best_label, best_conf = None, 0.0
        for line in data.lines:
            label = self.match_label(line.text)
            if label is not None and line.confidence > best_conf:
                best_label, best_conf = label, line.confidence
        if best_label is None:
            return SkillResult.fail('no warehouse label matched')
        return SkillResult.ok(data={'label': best_label, 'confidence': best_conf})

    def build_map(self, ctx, waypoint_name: str) -> bool:
        """（旧流程）把当前帧识别到的标签登记到 ctx.warehouse_map[label]=waypoint。"""
        res = self.detect_label(ctx)
        if not res.success:
            ctx.last_error = res.message
            return False
        label = res.data['label']
        ctx.warehouse_map[label] = waypoint_name
        self._node.get_logger().info(
            f'[warehouse] {waypoint_name} = {label}  ({len(ctx.warehouse_map)}/3)')
        return True

    def mapping_complete(self, ctx) -> bool:
        """3 类标签是否全部匹配完成。"""
        canonicals = {e['canonical'] for e in self._labels}
        return (bool(canonicals) and canonicals.issubset(ctx.warehouse_map)
                and len({ctx.warehouse_map[label] for label in canonicals}) == len(canonicals))

    def lookup_waypoint(self, ctx, label: str) -> str:
        return ctx.warehouse_map.get(label, '')

    @property
    def last_error(self) -> str:
        return getattr(self, '_last_error', '')
