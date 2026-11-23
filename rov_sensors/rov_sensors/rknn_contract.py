"""SAUVC 7-class Rockchip RKNN contract, SHA cache keying, and dual-layout decoders.

Addresses every blocker documented in code/docs/RKNN_CONVERTER_REVIEW_20261113.md:
- Enforces the 7-class SAUVC schema (never person_only / label='person').
- Keys ONNX/RKNN artifacts by checkpoint SHA256, imgsz, platform, dtype, and calibration hash.
- Validates both vanilla single-tensor (1, 11, A) and Rockchip 3-branch (6 or 9 tensors) heads.
"""
from __future__ import annotations

import hashlib
import math
from typing import Any

import numpy as np

SAUVC_CLASS_NAMES = (
    'gate',
    'orange_flare',
    'red_flare',
    'yellow_flare',
    'blue_flare',
    'blue_drum',
    'red_drum',
)

SAUVC_R4_CLASS_NAMES = (
    'navigation_gate_post',
    'orange_flare',
    'red_flare',
    'yellow_flare',
    'blue_flare',
    'blue_drum',
    'red_drum',
    'qualification_gate_post',
)


def compute_artifact_cache_key(
    pt_sha256: str,
    imgsz: int,
    platform: str,
    dtype: str,
    calibration_sha256: str = '',
    exporter_revision: str = 'sauvc-rknn-v1',
) -> str:
    payload = '|'.join([
        exporter_revision,
        pt_sha256.strip().lower(),
        str(int(imgsz)),
        platform.strip().lower(),
        dtype.strip().lower(),
        calibration_sha256.strip().lower(),
    ])
    return hashlib.sha256(payload.encode('utf-8')).hexdigest()[:16]


def letterbox_bgr(
    im_bgr: np.ndarray,
    new_shape: tuple[int, int] = (640, 640),
    pad_color: tuple[int, int, int] = (114, 114, 114),
) -> tuple[np.ndarray, float, tuple[float, float]]:
    import cv2

    h, w = im_bgr.shape[:2]
    tw, th = int(new_shape[0]), int(new_shape[1])
    scale = min(th / max(h, 1), tw / max(w, 1))
    nw, nh = int(round(w * scale)), int(round(h * scale))
    resized = cv2.resize(im_bgr, (nw, nh), interpolation=cv2.INTER_LINEAR)
    pad_w = (tw - nw) / 2.0
    pad_h = (th - nh) / 2.0
    top = int(round(pad_h - 0.1))
    bottom = int(round(pad_h + 0.1))
    left = int(round(pad_w - 0.1))
    right = int(round(pad_w + 0.1))
    out = cv2.copyMakeBorder(resized, top, bottom, left, right, cv2.BORDER_CONSTANT, value=pad_color)
    return out, float(scale), (float(left), float(top))


def _nms_boxes(boxes: np.ndarray, scores: np.ndarray, iou_thresh: float) -> list[int]:
    x1, y1, x2, y2 = boxes[:, 0], boxes[:, 1], boxes[:, 2], boxes[:, 3]
    areas = np.maximum(0.0, x2 - x1) * np.maximum(0.0, y2 - y1)
    order = scores.argsort()[::-1]
    keep: list[int] = []
    while order.size > 0:
        i = int(order[0])
        keep.append(i)
        if order.size == 1:
            break
        xx1 = np.maximum(x1[i], x1[order[1:]])
        yy1 = np.maximum(y1[i], y1[order[1:]])
        xx2 = np.minimum(x2[i], x2[order[1:]])
        yy2 = np.minimum(y2[i], y2[order[1:]])
        inter = np.maximum(0.0, xx2 - xx1) * np.maximum(0.0, yy2 - yy1)
        iou = inter / np.maximum(areas[i] + areas[order[1:]] - inter, 1e-9)
        order = order[np.where(iou <= iou_thresh)[0] + 1]
    return keep


def _dfl_numpy(position: np.ndarray) -> np.ndarray:
    n, c, h, w = position.shape
    p_num = 4
    mc = c // p_num
    y = position.reshape(n, p_num, mc, h, w).astype(np.float32)
    y = y - y.max(axis=2, keepdims=True)
    exp = np.exp(y)
    y = exp / np.maximum(exp.sum(axis=2, keepdims=True), 1e-9)
    acc = np.arange(mc, dtype=np.float32).reshape(1, 1, mc, 1, 1)
    return (y * acc).sum(2)


def _box_process_dfl(position: np.ndarray, imgsz: tuple[int, int]) -> np.ndarray:
    grid_h, grid_w = position.shape[2:4]
    col, row = np.meshgrid(np.arange(grid_w), np.arange(grid_h))
    col = col.reshape(1, 1, grid_h, grid_w)
    row = row.reshape(1, 1, grid_h, grid_w)
    grid = np.concatenate((col, row), axis=1)
    stride = np.array([imgsz[0] / grid_w, imgsz[1] / grid_h], dtype=np.float32).reshape(1, 2, 1, 1)
    pos = _dfl_numpy(position)
    xy1 = grid + 0.5 - pos[:, 0:2, :, :]
    xy2 = grid + 0.5 + pos[:, 2:4, :, :]
    return np.concatenate((xy1 * stride, xy2 * stride), axis=1)


def _finalize_detections(
    boxes_xyxy: np.ndarray,
    class_scores: np.ndarray,
    *,
    conf_thresh: float,
    iou_thresh: float,
    class_names: tuple[str, ...],
) -> list[dict[str, Any]]:
    if (not np.all(np.isfinite(boxes_xyxy)) or not np.all(np.isfinite(class_scores))
            or np.any(class_scores < -.001) or np.any(class_scores > 1.001)):
        raise ValueError('Expected finite decoded boxes and dequantized class probabilities')
    if boxes_xyxy.shape[0] == 0:
        return []
    classes = np.argmax(class_scores, axis=1)
    scores = np.max(class_scores, axis=1)
    mask = scores >= conf_thresh
    boxes_xyxy = boxes_xyxy[mask]
    classes = classes[mask]
    scores = scores[mask]
    full_scores = class_scores[mask]
    if boxes_xyxy.shape[0] == 0:
        return []

    selected: list[tuple[float, dict[str, Any]]] = []
    for cid in np.unique(classes):
        idx = np.where(classes == cid)[0]
        keep = _nms_boxes(boxes_xyxy[idx], scores[idx], iou_thresh)
        for k in keep:
            row_idx = int(idx[k])
            sc = float(scores[row_idx])
            if not math.isfinite(sc):
                continue
            vec = full_scores[row_idx]
            selected.append((
                sc,
                {
                    'box': [float(v) for v in boxes_xyxy[row_idx]],
                    'class_id': int(cid),
                    'class_name': class_names[int(cid)],
                    'confidence': sc,
                    'class_scores': {name: float(vec[i]) for i, name in enumerate(class_names)},
                },
            ))
    selected.sort(key=lambda item: -item[0])
    return [item[1] for item in selected]


def decode_yolo_single_tensor(
    output: np.ndarray,
    *,
    conf_thresh: float = 0.25,
    iou_thresh: float = 0.45,
    class_names: tuple[str, ...] = SAUVC_CLASS_NAMES,
) -> list[dict[str, Any]]:
    """Decode Ultralytics vanilla ONNX/RKNN tensor (1, 4+C, A) or (1, A, 4+C)."""
    pred = np.asarray(output, dtype=np.float32)
    if pred.ndim == 3 and pred.shape[0] == 1:
        pred = pred[0]
    if pred.ndim != 2:
        raise ValueError(f'Expected 2D/3D single-tensor prediction, got shape={tuple(np.asarray(output).shape)}')
    expected_ch = 4 + len(class_names)
    if pred.shape[0] == expected_ch and pred.shape[1] > expected_ch:
        pred = pred.transpose(1, 0)
    elif pred.shape[1] != expected_ch:
        raise ValueError(f'Class/channel schema mismatch: expected {expected_ch} channels, got shape={tuple(pred.shape)}')

    cx, cy, bw, bh = pred[:, 0], pred[:, 1], pred[:, 2], pred[:, 3]
    boxes_xyxy = np.stack([cx - bw / 2.0, cy - bh / 2.0, cx + bw / 2.0, cy + bh / 2.0], axis=1)
    class_scores = pred[:, 4:]
    return _finalize_detections(boxes_xyxy, class_scores, conf_thresh=conf_thresh, iou_thresh=iou_thresh, class_names=class_names)


def decode_rknn_three_branch(
    outputs: list[np.ndarray],
    *,
    imgsz: tuple[int, int] = (640, 640),
    conf_thresh: float = 0.25,
    iou_thresh: float = 0.45,
    class_names: tuple[str, ...] = SAUVC_CLASS_NAMES,
) -> list[dict[str, Any]]:
    """Decode Rockchip RKOPT 3-branch multi-output tensors (6 or 9 tensors) without scaling classes by score_sum."""
    branches = 3
    if len(outputs) not in (6, 9):
        raise ValueError(f'Expected 6 or 9 tensors for 3-branch Rockchip head, got {len(outputs)}')
    per_branch = len(outputs) // branches
    boxes_list, cls_list = [], []
    for i in range(branches):
        box_t = np.asarray(outputs[per_branch * i], dtype=np.float32)
        cls_t = np.asarray(outputs[per_branch * i + 1], dtype=np.float32)
        if cls_t.ndim != 4 or cls_t.shape[1] != len(class_names):
            raise ValueError(f'Branch {i} class tensor shape mismatch: expected (B, {len(class_names)}, H, W), got {tuple(cls_t.shape)}')
        if per_branch == 3:
            # Rockchip YOLO11 9-output heads emit score_sum as the 3rd branch tensor; validate it only, never multiply cls_t.
            score_sum = np.asarray(outputs[per_branch * i + 2], dtype=np.float32)
            expected_sum_shape = (cls_t.shape[0], 1, cls_t.shape[2], cls_t.shape[3])
            if score_sum.shape != expected_sum_shape:
                raise ValueError(f'Branch {i} score_sum shape mismatch: expected {expected_sum_shape}, got {tuple(score_sum.shape)}')
            if not np.all(np.isfinite(score_sum)):
                raise ValueError(f'Branch {i} score_sum contains non-finite values')
        boxes_list.append(_box_process_dfl(box_t, imgsz))
        cls_list.append(cls_t)

    def _flatten(t: np.ndarray) -> np.ndarray:
        return t.transpose(0, 2, 3, 1).reshape(-1, t.shape[1])

    boxes_xyxy = np.concatenate([_flatten(v) for v in boxes_list], axis=0)
    class_scores = np.concatenate([_flatten(v) for v in cls_list], axis=0)
    return _finalize_detections(boxes_xyxy, class_scores, conf_thresh=conf_thresh, iou_thresh=iou_thresh, class_names=class_names)


def scale_boxes_to_original(
    detections: list[dict[str, Any]],
    orig_hw: tuple[int, int],
    scale: float,
    pad_wh: tuple[float, float],
) -> list[dict[str, Any]]:
    h, w = int(orig_hw[0]), int(orig_hw[1])
    scaled = []
    for det in detections:
        x1, y1, x2, y2 = det['box']
        ox1 = float(np.clip((x1 - pad_wh[0]) / max(scale, 1e-9), 0.0, float(w)))
        oy1 = float(np.clip((y1 - pad_wh[1]) / max(scale, 1e-9), 0.0, float(h)))
        ox2 = float(np.clip((x2 - pad_wh[0]) / max(scale, 1e-9), 0.0, float(w)))
        oy2 = float(np.clip((y2 - pad_wh[1]) / max(scale, 1e-9), 0.0, float(h)))
        if ox2 <= ox1 or oy2 <= oy1:
            continue
        scaled.append(dict(det, box=[ox1, oy1, ox2, oy2]))
    return scaled
