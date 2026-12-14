"""YOLOv8 检测后处理（移植自 RKNN Model Zoo 的 yolov8 示例）。

改动：
- DFL 解码去 torch，改 numpy softmax。
- letterbox 自洽：返回实际 pad 偏移，逆变换用同一组偏移。
- 阈值/尺寸参数化，供节点从 yaml 传入。
"""
import cv2
import numpy as np


def softmax(x, axis=-1):
    e = np.exp(x - np.max(x, axis=axis, keepdims=True))
    return e / np.sum(e, axis=axis, keepdims=True)


def letterbox(img, new_shape=(640, 640), color=(0, 0, 0)):
    """等比例缩放 + 居中填充。返回 (img, ratio, pad_left, pad_top)。"""
    shape = img.shape[:2]  # h, w
    r = min(new_shape[0] / shape[0], new_shape[1] / shape[1])
    new_unpad = (int(round(shape[1] * r)), int(round(shape[0] * r)))  # w, h
    dw = (new_shape[1] - new_unpad[0]) / 2.0
    dh = (new_shape[0] - new_unpad[1]) / 2.0
    if shape[::-1] != new_unpad:
        img = cv2.resize(img, new_unpad, interpolation=cv2.INTER_LINEAR)
    top = int(round(dh - 0.1))
    bottom = int(round(dh + 0.1))
    left = int(round(dw - 0.1))
    right = int(round(dw + 0.1))
    img = cv2.copyMakeBorder(img, top, bottom, left, right, cv2.BORDER_CONSTANT, value=color)
    return img, r, left, top


def unletter_box(boxes, ratio, pad_left, pad_top, orig_h, orig_w):
    """把 letterbox 坐标系的 xyxy box 映射回原图坐标。"""
    out = boxes.copy()
    out[:, 0] = (out[:, 0] - pad_left) / ratio
    out[:, 1] = (out[:, 1] - pad_top) / ratio
    out[:, 2] = (out[:, 2] - pad_left) / ratio
    out[:, 3] = (out[:, 3] - pad_top) / ratio
    out[:, 0] = np.clip(out[:, 0], 0, orig_w)
    out[:, 1] = np.clip(out[:, 1], 0, orig_h)
    out[:, 2] = np.clip(out[:, 2], 0, orig_w)
    out[:, 3] = np.clip(out[:, 3], 0, orig_h)
    return out


def dfl(position):
    """Distribution Focal Loss 解码（numpy 版）。"""
    n, c, h, w = position.shape
    p_num = 4
    mc = c // p_num
    y = position.reshape(n, p_num, mc, h, w)
    y = softmax(y, axis=2)
    acc = np.arange(mc, dtype=np.float32).reshape(1, 1, mc, 1, 1)
    y = (y * acc).sum(axis=2)
    return y


def _box_process(position, img_size):
    grid_h, grid_w = position.shape[2:4]
    col, row = np.meshgrid(np.arange(grid_w), np.arange(grid_h))
    col = col.reshape(1, 1, grid_h, grid_w)
    row = row.reshape(1, 1, grid_h, grid_w)
    grid = np.concatenate((col, row), axis=1)
    stride = np.array([img_size[1] // grid_h, img_size[0] // grid_w]).reshape(1, 2, 1, 1)

    position = dfl(position)
    box_xy = grid + 0.5 - position[:, 0:2, :, :]
    box_xy2 = grid + 0.5 + position[:, 2:4, :, :]
    xyxy = np.concatenate((box_xy * stride, box_xy2 * stride), axis=1)
    return xyxy


def _filter_boxes(boxes, box_confidences, box_class_probs, obj_thresh):
    box_confidences = box_confidences.reshape(-1)
    class_max_score = np.max(box_class_probs, axis=-1)
    classes = np.argmax(box_class_probs, axis=-1)
    pos = np.where(class_max_score * box_confidences >= obj_thresh)
    scores = (class_max_score * box_confidences)[pos]
    boxes = boxes[pos]
    classes = classes[pos]
    return boxes, classes, scores


def _nms_boxes(boxes, scores, nms_thresh):
    x = boxes[:, 0]
    y = boxes[:, 1]
    w = boxes[:, 2] - boxes[:, 0]
    h = boxes[:, 3] - boxes[:, 1]
    areas = w * h
    order = scores.argsort()[::-1]
    keep = []
    while order.size > 0:
        i = order[0]
        keep.append(i)
        xx1 = np.maximum(x[i], x[order[1:]])
        yy1 = np.maximum(y[i], y[order[1:]])
        xx2 = np.minimum(x[i] + w[i], x[order[1:]] + w[order[1:]])
        yy2 = np.minimum(y[i] + h[i], y[order[1:]] + h[order[1:]])
        w1 = np.maximum(0.0, xx2 - xx1 + 0.00001)
        h1 = np.maximum(0.0, yy2 - yy1 + 0.00001)
        inter = w1 * h1
        ovr = inter / (areas[i] + areas[order[1:]] - inter)
        inds = np.where(ovr <= nms_thresh)[0]
        order = order[inds + 1]
    return np.array(keep)


def post_process(input_data, img_size=(640, 640), obj_thresh=0.25, nms_thresh=0.45):
    """RKNN 多输出 → (boxes, classes, scores)，无结果返回 (None, None, None)。

    boxes: (N,4) xyxy（letterbox 坐标），classes: (N,) int，scores: (N,) float。
    """
    boxes, scores, classes_conf = [], [], []
    default_branch = 3
    pair_per_branch = len(input_data) // default_branch
    for i in range(default_branch):
        boxes.append(_box_process(input_data[pair_per_branch * i], img_size))
        classes_conf.append(input_data[pair_per_branch * i + 1])
        scores.append(np.ones_like(input_data[pair_per_branch * i + 1][:, :1, :, :],
                                   dtype=np.float32))

    def sp_flatten(_in):
        ch = _in.shape[1]
        _in = _in.transpose(0, 2, 3, 1)
        return _in.reshape(-1, ch)

    boxes = [sp_flatten(v) for v in boxes]
    classes_conf = [sp_flatten(v) for v in classes_conf]
    scores = [sp_flatten(v) for v in scores]
    boxes = np.concatenate(boxes)
    classes_conf = np.concatenate(classes_conf)
    scores = np.concatenate(scores)

    boxes, classes, scores = _filter_boxes(boxes, scores, classes_conf, obj_thresh)

    nboxes, nclasses, nscores = [], [], []
    for c in set(classes):
        inds = np.where(classes == c)
        b = boxes[inds]
        c_ = classes[inds]
        s = scores[inds]
        keep = _nms_boxes(b, s, nms_thresh)
        if len(keep) != 0:
            nboxes.append(b[keep])
            nclasses.append(c_[keep])
            nscores.append(s[keep])

    if not nclasses and not nscores:
        return None, None, None

    boxes = np.concatenate(nboxes)
    classes = np.concatenate(nclasses)
    scores = np.concatenate(nscores)
    return boxes, classes, scores
