"""YOLOv8-OBB 后处理（移植自 RKNN Model Zoo 的 yolov8_obb 示例）。

只保留后处理；推理入口由节点用 rknnlite 负责。class_num 参数化，后续换 18 类模型
时 feature channel = 64 + class_num 自动适配。
"""
import math
from dataclasses import dataclass

import cv2
import numpy as np
from shapely.geometry import Polygon


@dataclass
class DetectBox:
    class_id: int
    score: float
    xmin: float
    ymin: float
    xmax: float
    ymax: float
    angle: float


def sigmoid(x):
    return 1 / (1 + np.exp(-x))


def softmax(x, axis=-1):
    e = np.exp(x - np.max(x, axis=axis, keepdims=True))
    return e / np.sum(e, axis=axis, keepdims=True)


def letterbox_resize(image, size=(640, 640), bg_color=114):
    """等比例缩放 + 填充。返回 (img, aspect_ratio, offset_x, offset_y)。"""
    target_width, target_height = size
    image_height, image_width = image.shape[:2]
    aspect_ratio = min(target_width / image_width, target_height / image_height)
    new_width = int(image_width * aspect_ratio)
    new_height = int(image_height * aspect_ratio)
    image = cv2.resize(image, (new_width, new_height), interpolation=cv2.INTER_AREA)
    result = np.ones((target_height, target_width, 3), dtype=np.uint8) * bg_color
    offset_x = (target_width - new_width) // 2
    offset_y = (target_height - new_height) // 2
    result[offset_y:offset_y + new_height, offset_x:offset_x + new_width] = image
    return result, aspect_ratio, offset_x, offset_y


def rotate_rectangle(x1, y1, x2, y2, a):
    cx = (x1 + x2) / 2
    cy = (y1 + y2) / 2
    cos_a, sin_a = math.cos(a), math.sin(a)
    x1_new = int((x1 - cx) * cos_a - (y1 - cy) * sin_a + cx)
    y1_new = int((x1 - cx) * sin_a + (y1 - cy) * cos_a + cy)
    x2_new = int((x2 - cx) * cos_a - (y2 - cy) * sin_a + cx)
    y2_new = int((x2 - cx) * sin_a + (y2 - cy) * cos_a + cy)
    x3_new = int((x1 - cx) * cos_a - (y2 - cy) * sin_a + cx)
    y3_new = int((x1 - cx) * sin_a + (y2 - cy) * cos_a + cy)
    x4_new = int((x2 - cx) * cos_a - (y1 - cy) * sin_a + cx)
    y4_new = int((x2 - cx) * sin_a + (y1 - cy) * cos_a + cy)
    return [(x1_new, y1_new), (x3_new, y3_new), (x2_new, y2_new), (x4_new, y4_new)]


def _intersection(g, p):
    g = np.asarray(g)
    p = np.asarray(p)
    pg = Polygon(g[:8].reshape((4, 2)))
    pp = Polygon(p[:8].reshape((4, 2)))
    if not pg.is_valid or not pp.is_valid:
        return 0
    inter = pg.intersection(pp).area
    union = pg.area + pp.area - inter
    if union == 0:
        return 0
    return inter / union


def _nms(detect_result, nms_thresh):
    pred_boxes = []
    sort_boxes = sorted(detect_result, key=lambda x: x.score, reverse=True)
    for i in range(len(sort_boxes)):
        box = sort_boxes[i]
        if box.class_id == -1:
            continue
        p1 = np.array(rotate_rectangle(box.xmin, box.ymin, box.xmax, box.ymax, box.angle)).reshape(-1)
        pred_boxes.append(box)
        for j in range(i + 1, len(sort_boxes)):
            other = sort_boxes[j]
            if box.class_id != other.class_id:
                continue
            p2 = np.array(rotate_rectangle(other.xmin, other.ymin, other.xmax, other.ymax,
                                           other.angle)).reshape(-1)
            if _intersection(p1, p2) > nms_thresh:
                other.class_id = -1
    return pred_boxes


def _process(feature, model_w, model_h, stride, angle_feature, index, class_num, obj_thresh):
    angle_feature = angle_feature.reshape(-1)
    xywh = feature[:, :64, :]
    conf = sigmoid(feature[:, 64:, :])
    out = []
    conf = conf.reshape(-1)
    for ik in range(model_h * model_w * class_num):
        if conf[ik] > obj_thresh:
            w = ik % model_w
            h = (ik % (model_w * model_h)) // model_w
            c = ik // (model_w * model_h)
            xywh_ = xywh[0, :, (h * model_w) + w]
            xywh_ = xywh_.reshape(1, 4, 16, 1)
            data = np.arange(16, dtype=np.float32).reshape(1, 1, 16, 1)
            xywh_ = softmax(xywh_, 2)
            xywh_ = np.multiply(data, xywh_)
            xywh_ = np.sum(xywh_, axis=2, keepdims=True).reshape(-1)
            xywh_add = xywh_[:2] + xywh_[2:]
            xywh_sub = (xywh_[2:] - xywh_[:2]) / 2
            angle_ = (angle_feature[index + (h * model_w) + w] - 0.25) * 3.1415927410125732
            cos_a = math.cos(angle_)
            sin_a = math.sin(angle_)
            xy_mul1 = xywh_sub[0] * cos_a
            xy_mul2 = xywh_sub[1] * sin_a
            xy_mul3 = xywh_sub[0] * sin_a
            xy_mul4 = xywh_sub[1] * cos_a
            xywh_1 = np.array([(xy_mul1 - xy_mul2) + w + 0.5,
                               (xy_mul3 + xy_mul4) + h + 0.5,
                               xywh_add[0], xywh_add[1]])
            xywh_ = xywh_1 * stride
            xmin = xywh_[0] - xywh_[2] / 2
            ymin = xywh_[1] - xywh_[3] / 2
            xmax = xywh_[0] + xywh_[2] / 2
            ymax = xywh_[1] + xywh_[3] / 2
            out.append(DetectBox(c, conf[ik], xmin, ymin, xmax, ymax, angle_))
    return out


def post_process(results, class_num, obj_thresh=0.5, nms_thresh=0.4):
    """RKNN 多输出（最后一个为 angle_feature）→ DetectBox 列表。"""
    outputs = []
    angle_feature = results[-1]
    for x in results[:-1]:
        if x.shape[2] == 20:
            stride, index = 32, 20 * 4 * 20 * 4 + 20 * 2 * 20 * 2
        elif x.shape[2] == 40:
            stride, index = 16, 20 * 4 * 20 * 4
        elif x.shape[2] == 80:
            stride, index = 8, 0
        else:
            raise ValueError(f'unexpected grid size {x.shape[2]}')
        feature = x.reshape(1, 64 + class_num, -1)
        outputs += _process(feature, x.shape[3], x.shape[2], stride, angle_feature,
                            index, class_num, obj_thresh)
    return _nms(outputs, nms_thresh)
