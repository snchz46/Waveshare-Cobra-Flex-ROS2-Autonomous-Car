"""Unit tests of the YOLO pre- and post-processing (no ROS, no inference runtime)."""

import numpy as np
import pytest

from cobraflex_detection.yolo import (
    decode,
    letterbox,
    letterbox_geometry,
    nms,
    PAD_VALUE,
    postprocess,
    resolve_format,
    to_input_tensor,
    unletterbox_boxes,
)


NC = 3  # classes of the synthetic outputs: 0 car, 1 person, 2 stop sign


def ultralytics_output(rows, n=20):
    """Build a (1, 4 + NC, n) output; rows are (cx, cy, w, h, scores...)."""
    out = np.zeros((1, 4 + NC, n), dtype=np.float32)
    for j, row in enumerate(rows):
        out[0, :, j] = row
    return out


def test_letterbox_geometry_of_the_zed_and_the_simulated_camera():
    zed = letterbox_geometry(360, 640, 640, 640)
    assert (zed.scale, zed.pad_x, zed.pad_y, zed.width, zed.height) == (1.0, 0, 140, 640, 360)
    sim = letterbox_geometry(270, 480, 640, 640)
    assert sim.scale == pytest.approx(4 / 3)
    assert (sim.pad_x, sim.pad_y, sim.width, sim.height) == (0, 140, 640, 360)
    # A 16:9 frame into a 384x640 export needs no padding but 12 rows.
    rect = letterbox_geometry(360, 640, 384, 640)
    assert (rect.pad_x, rect.pad_y, rect.width, rect.height) == (0, 12, 640, 360)
    with pytest.raises(ValueError):
        letterbox_geometry(0, 640, 640, 640)


def test_letterbox_places_the_image_and_pads_with_grey():
    image = np.zeros((36, 64, 3), dtype=np.uint8)
    image[:, :, 2] = 200  # red in BGR
    canvas, geo = letterbox(image, 64, 64)
    assert canvas.shape == (64, 64, 3)
    assert (geo.pad_y, geo.height) == (14, 36)
    assert (canvas[:geo.pad_y] == PAD_VALUE).all()
    assert (canvas[geo.pad_y + geo.height:] == PAD_VALUE).all()
    assert (canvas[geo.pad_y:geo.pad_y + geo.height, :, 2] == 200).all()


def test_input_tensor_is_rgb_chw_in_unit_range():
    canvas = np.zeros((2, 3, 3), dtype=np.uint8)
    canvas[..., 0] = 255  # blue in BGR
    tensor = to_input_tensor(canvas)
    assert tensor.shape == (1, 3, 2, 3) and tensor.dtype == np.float32
    assert tensor[0, 2].max() == pytest.approx(1.0)  # blue is the third RGB channel
    assert tensor[0, 0].max() == 0.0
    assert to_input_tensor(canvas, np.float16).dtype == np.float16


def test_unletterbox_inverts_the_letterbox():
    geo = letterbox_geometry(270, 480, 640, 640)
    source = np.array([[100.0, 50.0, 200.0, 150.0]])
    in_input = source * geo.scale + [geo.pad_x, geo.pad_y, geo.pad_x, geo.pad_y]
    back = unletterbox_boxes(in_input, geo, 270, 480)
    np.testing.assert_allclose(back, source, atol=1e-3)
    # Boxes reaching into the padding are clipped to the image.
    clipped = unletterbox_boxes(np.array([[-20.0, 100.0, 700.0, 600.0]]), geo, 270, 480)
    np.testing.assert_allclose(clipped[0], [0.0, 0.0, 480.0, 270.0])


def test_resolve_format_from_the_shape():
    assert resolve_format((1, 84, 8400), 80) == "ultralytics"
    assert resolve_format((1, 8400, 84), 80) == "ultralytics"
    assert resolve_format((1, 25200, 85), 80) == "yolov5"
    assert resolve_format((1, 300, 6), 80) == "end2end"
    assert resolve_format((1, 300, 6), 2) == "end2end"  # documented ambiguity
    assert resolve_format((1, 6, 8400), 2) == "ultralytics"
    with pytest.raises(ValueError):
        resolve_format((1, 84, 8400), 3)  # class map of another model
    with pytest.raises(ValueError):
        resolve_format((1, 84, 8400), 80, "yolov5")
    with pytest.raises(ValueError):
        resolve_format((2, 84, 8400), 80)
    with pytest.raises(ValueError):
        resolve_format((1, 84, 8400), 80, "yolo")


def test_decode_ultralytics_keeps_the_best_class_over_all_classes():
    out = ultralytics_output(
        [
            (100, 100, 40, 20, 0.90, 0.0, 0.0),  # car
            (300, 300, 20, 20, 0.40, 0.60, 0.0),  # person beats car
            (500, 200, 10, 10, 0.0, 0.0, 0.20),  # stop sign below threshold
        ]
    )
    allowed = np.array([True, False, True])
    dets = decode(out, NC, "ultralytics", 0.3, allowed)
    # The person box is dropped although its car score (0.40) passes the
    # threshold: a box is never relabelled with a lower-scored class.
    assert dets.count == 1
    assert dets.class_ids.tolist() == [0]
    assert dets.scores[0] == pytest.approx(0.9)
    np.testing.assert_allclose(dets.boxes[0], [80, 90, 120, 110])
    # The same output transposed decodes identically.
    again = decode(out.transpose(0, 2, 1), NC, "ultralytics", 0.3, allowed)
    np.testing.assert_allclose(again.boxes, dets.boxes)


def test_decode_yolov5_multiplies_objectness_and_class_score():
    out = np.zeros((1, 4, 5 + NC), dtype=np.float32)
    out[0, 0] = (50, 50, 20, 20, 0.5, 0.1, 0.2, 0.9)  # 0.5 * 0.9 = 0.45, stop sign
    out[0, 1] = (80, 80, 20, 20, 0.3, 0.9, 0.0, 0.0)  # 0.27, below 0.3
    dets = decode(out, NC, "yolov5", 0.3)
    assert dets.class_ids.tolist() == [2]
    assert dets.scores[0] == pytest.approx(0.45)


def test_decode_end2end_drops_invalid_classes():
    out = np.array(
        [[[10, 10, 50, 40, 0.8, 0], [0, 0, 5, 5, 0.9, 7], [5, 5, 9, 9, 0.1, 2]]],
        dtype=np.float32,
    )
    dets = decode(out, NC, "end2end", 0.25)
    assert dets.class_ids.tolist() == [0]
    np.testing.assert_allclose(dets.boxes[0], [10, 10, 50, 40])


def test_nms_is_per_class_and_capped():
    boxes = np.array(
        [[0, 0, 10, 10], [1, 1, 11, 11], [0, 0, 10, 10], [50, 50, 60, 60]], dtype=np.float32
    )
    scores = np.array([0.9, 0.8, 0.7, 0.6], dtype=np.float32)
    classes = np.array([0, 0, 1, 0])
    assert nms(boxes, scores, 0.5, classes).tolist() == [0, 2, 3]
    assert nms(boxes, scores, 0.5).tolist() == [0, 3]  # class-agnostic
    assert nms(boxes, scores, 0.5, classes, max_detections=2).tolist() == [0, 2]
    assert nms(np.zeros((0, 4)), np.zeros(0), 0.5).size == 0


def test_postprocess_returns_source_image_pixels():
    geo = letterbox_geometry(270, 480, 640, 640)
    # A car of 60x30 source pixels centred at (240, 135): the image centre.
    cx, cy = 240 * geo.scale + geo.pad_x, 135 * geo.scale + geo.pad_y
    w, h = 60 * geo.scale, 30 * geo.scale
    out = ultralytics_output(
        [
            (cx, cy, w, h, 0.8, 0.0, 0.0),
            (cx + 2, cy + 1, w, h, 0.7, 0.0, 0.0),  # duplicate, suppressed
            (cx, cy, 1.0, 1.0, 0.9, 0.0, 0.0),  # sub-pixel box, removed
        ]
    )
    dets = postprocess(out, geo, 270, 480, NC, "ultralytics", 0.25, 0.45)
    assert dets.count == 1
    np.testing.assert_allclose(dets.boxes[0], [210, 120, 270, 150], atol=1e-3)
    assert postprocess(out, geo, 270, 480, NC, "ultralytics", 0.95, 0.45).count == 0
