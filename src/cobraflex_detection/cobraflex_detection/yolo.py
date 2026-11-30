"""
Pre- and post-processing of YOLO-family object detectors.

Pure NumPy, independent of ROS and of the inference runtime, so that the
letterbox geometry and the decoding of the network output are unit-tested on
any host (test/test_yolo.py). OpenCV is used for the resize when it is
installed; without it a nearest-neighbour resize is used, which only the unit
tests rely on.

Output layouts, parameter ``output_format``:

- ``ultralytics``: shape (1, 4 + nc, N). cx, cy, w, h and one score per class,
  no objectness. YOLOv8, YOLO11 and YOLO12 as exported by Ultralytics.
- ``yolov5``: shape (1, N, 5 + nc). cx, cy, w, h, objectness and one score per
  class. YOLOv5 and YOLOv7 exported with the decoding head.
- ``end2end``: shape (1, N, 6). x1, y1, x2, y2, score, class index, with the
  non-maximum suppression inside the graph (YOLOv10, YOLO26, exports with
  ``nms=True``).
- ``auto``: one of the above, inferred from the shape and the number of
  labels of the class map.

The coordinates of every layout are pixels of the letterboxed network input.
A model with two classes is ambiguous for ``auto`` (an ``end2end`` output and a
transposed ``ultralytics`` output both have six columns); ``auto`` then selects
``end2end``, and such a model sets the format explicitly.
"""

from typing import NamedTuple, Optional, Tuple

import numpy as np

try:
    import cv2
except ImportError:  # pragma: no cover - python3-opencv is an exec_depend
    cv2 = None


FORMATS = ("auto", "ultralytics", "yolov5", "end2end")

# Grey of the Ultralytics letterbox. The detectors are trained with this
# padding, so the same value keeps the border statistics of training.
PAD_VALUE = 114


class Letterbox(NamedTuple):
    """Placement of the scaled source image inside the network input."""

    scale: float
    pad_x: int
    pad_y: int
    width: int
    height: int


class Detections(NamedTuple):
    """Detections of one image, parallel arrays ordered by falling score."""

    boxes: np.ndarray
    scores: np.ndarray
    class_ids: np.ndarray

    @property
    def count(self) -> int:
        """Return the number of detections."""
        return int(self.boxes.shape[0])


def empty_detections() -> Detections:
    """Return a Detections tuple without entries."""
    return Detections(
        np.zeros((0, 4), dtype=np.float32),
        np.zeros(0, dtype=np.float32),
        np.zeros(0, dtype=np.int64),
    )


def letterbox_geometry(src_h: int, src_w: int, dst_h: int, dst_w: int) -> Letterbox:
    """
    Return the scale and padding that fit a source image into the input.

    The image is scaled by the largest factor at which it fits, keeping its
    aspect ratio, and centred; the remaining border is padding.
    """
    if min(src_h, src_w, dst_h, dst_w) <= 0:
        raise ValueError(
            f"invalid letterbox sizes: source {src_w}x{src_h}, input {dst_w}x{dst_h}"
        )
    scale = min(dst_h / src_h, dst_w / src_w)
    width = min(dst_w, int(round(src_w * scale)))
    height = min(dst_h, int(round(src_h * scale)))
    return Letterbox(scale, (dst_w - width) // 2, (dst_h - height) // 2, width, height)


def _resize(image: np.ndarray, width: int, height: int) -> np.ndarray:
    """Resize an HxWxC image with OpenCV, or nearest-neighbour without it."""
    if cv2 is not None:
        shrink = width < image.shape[1]
        interpolation = cv2.INTER_AREA if shrink else cv2.INTER_LINEAR
        return cv2.resize(image, (width, height), interpolation=interpolation)
    rows = (np.arange(height) * image.shape[0] / height).astype(np.intp)
    cols = (np.arange(width) * image.shape[1] / width).astype(np.intp)
    return image[rows][:, cols]


def letterbox(image: np.ndarray, dst_h: int, dst_w: int) -> Tuple[np.ndarray, Letterbox]:
    """Fit an HxWx3 uint8 image into a dst_h x dst_w canvas; return it and its geometry."""
    geo = letterbox_geometry(image.shape[0], image.shape[1], dst_h, dst_w)
    canvas = np.full((dst_h, dst_w, 3), PAD_VALUE, dtype=np.uint8)
    if (geo.width, geo.height) == (image.shape[1], image.shape[0]):
        scaled = image
    else:
        scaled = _resize(image, geo.width, geo.height)
    canvas[geo.pad_y:geo.pad_y + geo.height, geo.pad_x:geo.pad_x + geo.width] = scaled
    return canvas, geo


def to_input_tensor(canvas_bgr: np.ndarray, dtype=np.float32) -> np.ndarray:
    """
    Convert a BGR uint8 canvas into the 1x3xHxW network input.

    Channel order RGB, values in [0, 1]: the input convention of the YOLO
    exports listed in the module docstring.
    """
    rgb_chw = canvas_bgr[:, :, ::-1].transpose(2, 0, 1)[np.newaxis]
    tensor = np.ascontiguousarray(rgb_chw, dtype=np.float32)
    tensor *= np.float32(1.0 / 255.0)
    return tensor.astype(dtype, copy=False)


def unletterbox_boxes(boxes: np.ndarray, geo: Letterbox, src_h: int, src_w: int) -> np.ndarray:
    """Map x1, y1, x2, y2 boxes from the network input to the source image, clipped."""
    out = np.array(boxes, dtype=np.float32).reshape(-1, 4)
    out[:, [0, 2]] = (out[:, [0, 2]] - geo.pad_x) / geo.scale
    out[:, [1, 3]] = (out[:, [1, 3]] - geo.pad_y) / geo.scale
    out[:, [0, 2]] = out[:, [0, 2]].clip(0.0, float(src_w))
    out[:, [1, 3]] = out[:, [1, 3]].clip(0.0, float(src_h))
    return out


def cxcywh_to_xyxy(boxes: np.ndarray) -> np.ndarray:
    """Convert centre/size boxes to corner boxes."""
    out = np.empty_like(boxes, dtype=np.float32)
    half_w = boxes[:, 2] * 0.5
    half_h = boxes[:, 3] * 0.5
    out[:, 0] = boxes[:, 0] - half_w
    out[:, 1] = boxes[:, 1] - half_h
    out[:, 2] = boxes[:, 0] + half_w
    out[:, 3] = boxes[:, 1] + half_h
    return out


def _squeeze_batch(shape) -> Tuple[int, int]:
    """Return the (rows, cols) of a raw output of batch size one."""
    dims = tuple(int(d) for d in shape)
    if len(dims) == 3:
        if dims[0] != 1:
            raise ValueError(f"batch size 1 expected, output shape {dims}")
        dims = dims[1:]
    if len(dims) != 2:
        raise ValueError(f"output of rank 2 or 3 expected, got shape {tuple(shape)}")
    return dims


def resolve_format(shape, num_classes: int, fmt: str = "auto") -> str:
    """
    Return the layout of a raw output, checked against the number of classes.

    A mismatch between the class map and the model (for example the COCO class
    map with a custom model) raises ValueError here, at start-up, instead of
    producing wrong labels later.
    """
    if fmt not in FORMATS:
        raise ValueError(f"output_format must be one of {FORMATS}, got {fmt!r}")
    rows, cols = _squeeze_batch(shape)
    nc = int(num_classes)
    fits = {
        "ultralytics": rows == 4 + nc or cols == 4 + nc,
        "yolov5": cols == 5 + nc,
        "end2end": cols == 6,
    }
    if fmt != "auto":
        if not fits[fmt]:
            raise ValueError(
                f"output shape {tuple(shape)} is not a {fmt} output for {nc} classes"
            )
        return fmt
    if rows == 4 + nc and cols != 4 + nc:
        return "ultralytics"
    for candidate in ("yolov5", "end2end", "ultralytics"):
        if fits[candidate]:
            return candidate
    raise ValueError(
        f"output shape {tuple(shape)} matches no known layout for {nc} classes: the class map "
        "does not belong to this model, or output_format must be set"
    )


def decode(
    output: np.ndarray,
    num_classes: int,
    fmt: str,
    conf_threshold: float,
    allowed: Optional[np.ndarray] = None,
    max_candidates: int = 3000,
) -> Detections:
    """
    Return the candidates of a raw output above conf_threshold.

    Boxes are corner boxes in network-input pixels, before non-maximum
    suppression. Each candidate keeps its best class over all classes of the
    model; ``allowed`` (boolean, one entry per class) then removes the
    candidates whose best class is not published. A box whose best class is
    excluded is therefore never relabelled with a lower-scored allowed class.
    """
    pred = np.asarray(output, dtype=np.float32)
    if pred.ndim == 3:
        pred = pred[0]
    nc = int(num_classes)
    if fmt == "ultralytics":
        # Work in the channels-first layout of the export: the reductions run
        # along contiguous memory.
        if not (pred.shape[0] == 4 + nc and pred.shape[1] != 4 + nc):
            pred = pred.T
        class_scores = pred[4:4 + nc]
        scores = class_scores.max(axis=0)
        idx = np.flatnonzero(scores >= conf_threshold)
        class_ids = class_scores[:, idx].argmax(axis=0).astype(np.int64)
        scores = scores[idx]
        boxes = cxcywh_to_xyxy(pred[:4, idx].T)
    elif fmt == "yolov5":
        objectness = pred[:, 4]
        class_scores = pred[:, 5:5 + nc]
        all_ids = class_scores.argmax(axis=1)
        all_scores = objectness * class_scores[np.arange(pred.shape[0]), all_ids]
        idx = np.flatnonzero(all_scores >= conf_threshold)
        class_ids = all_ids[idx].astype(np.int64)
        scores = all_scores[idx]
        boxes = cxcywh_to_xyxy(pred[idx, :4])
    elif fmt == "end2end":
        all_ids = np.rint(pred[:, 5]).astype(np.int64)
        valid = (all_ids >= 0) & (all_ids < nc) & (pred[:, 4] >= conf_threshold)
        idx = np.flatnonzero(valid)
        class_ids = all_ids[idx]
        scores = pred[idx, 4]
        boxes = pred[idx, :4].copy()
    else:
        raise ValueError(f"unresolved output format {fmt!r}; call resolve_format first")

    if allowed is not None and class_ids.size:
        keep = np.asarray(allowed, dtype=bool)[class_ids]
        boxes, scores, class_ids = boxes[keep], scores[keep], class_ids[keep]
    order = np.argsort(-scores, kind="stable")
    if order.size > max_candidates:
        order = order[:max_candidates]
    return Detections(
        boxes[order].astype(np.float32, copy=False),
        scores[order].astype(np.float32, copy=False),
        class_ids[order],
    )


def nms(
    boxes: np.ndarray,
    scores: np.ndarray,
    iou_threshold: float,
    class_ids: Optional[np.ndarray] = None,
    max_detections: int = 100,
) -> np.ndarray:
    """
    Return the indices kept by greedy non-maximum suppression, by falling score.

    With ``class_ids`` the suppression is per class: the boxes of each class
    are shifted by a class-dependent offset larger than any coordinate, so that
    boxes of different classes never overlap.
    """
    if boxes.shape[0] == 0:
        return np.zeros(0, dtype=np.int64)
    b = boxes.astype(np.float64)
    if class_ids is not None:
        offset = (np.abs(b).max() + 1.0) * class_ids.astype(np.float64)
        b = b + offset[:, np.newaxis]
    x1, y1, x2, y2 = b[:, 0], b[:, 1], b[:, 2], b[:, 3]
    areas = np.clip(x2 - x1, 0.0, None) * np.clip(y2 - y1, 0.0, None)
    order = np.argsort(-scores, kind="stable")
    keep = []
    while order.size and len(keep) < max_detections:
        i = order[0]
        keep.append(i)
        rest = order[1:]
        inter_w = np.clip(np.minimum(x2[i], x2[rest]) - np.maximum(x1[i], x1[rest]), 0.0, None)
        inter_h = np.clip(np.minimum(y2[i], y2[rest]) - np.maximum(y1[i], y1[rest]), 0.0, None)
        inter = inter_w * inter_h
        iou = inter / np.maximum(areas[i] + areas[rest] - inter, 1e-9)
        order = rest[iou <= iou_threshold]
    return np.asarray(keep, dtype=np.int64)


def postprocess(
    output: np.ndarray,
    geo: Letterbox,
    src_h: int,
    src_w: int,
    num_classes: int,
    fmt: str,
    conf_threshold: float,
    iou_threshold: float,
    allowed: Optional[np.ndarray] = None,
    max_detections: int = 100,
    min_box_px: float = 2.0,
) -> Detections:
    """
    Return the final detections of a raw output, in source-image pixels.

    Decoding, class filter, per-class non-maximum suppression (skipped for
    ``end2end``, whose graph contains it), mapping out of the letterbox and
    removal of boxes narrower or lower than ``min_box_px``.
    """
    cand = decode(output, num_classes, fmt, conf_threshold, allowed)
    if cand.count == 0:
        return empty_detections()
    if fmt == "end2end":
        keep = np.arange(min(cand.count, max_detections))
    else:
        keep = nms(cand.boxes, cand.scores, iou_threshold, cand.class_ids, max_detections)
    boxes = unletterbox_boxes(cand.boxes[keep], geo, src_h, src_w)
    sizes_ok = ((boxes[:, 2] - boxes[:, 0]) >= min_box_px) & (
        (boxes[:, 3] - boxes[:, 1]) >= min_box_px
    )
    return Detections(boxes[sizes_ok], cand.scores[keep][sizes_ok], cand.class_ids[keep][sizes_ok])
