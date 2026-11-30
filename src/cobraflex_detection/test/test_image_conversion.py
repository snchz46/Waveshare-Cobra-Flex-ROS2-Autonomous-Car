"""Unit tests of the image and depth conversions of the detector node (need rclpy and cv2)."""

import array
import math
from types import SimpleNamespace

import numpy as np
import pytest

pytest.importorskip("rclpy")
pytest.importorskip("cv2")
pytest.importorskip("vision_msgs")

from cobraflex_detection.object_detector_node import (  # noqa: E402
    depth_to_metres,
    image_to_bgr,
)


def image_msg(pixels, encoding, pad=0):
    """Build a stand-in sensor_msgs/Image with optional padding at each row end."""
    height, width = pixels.shape[:2]
    rows = pixels.reshape(height, -1)
    if pad:
        rows = np.hstack([rows, np.zeros((height, pad), dtype=rows.dtype)])
    data = array.array("B", np.ascontiguousarray(rows).tobytes())
    return SimpleNamespace(
        height=height, width=width, encoding=encoding, step=rows.shape[1] * rows.itemsize,
        is_bigendian=False, data=data,
    )


def test_colour_encodings_become_bgr():
    bgr = np.zeros((2, 3, 3), dtype=np.uint8)
    bgr[..., 0], bgr[..., 1], bgr[..., 2] = 10, 20, 30
    np.testing.assert_array_equal(image_to_bgr(image_msg(bgr, "bgr8", pad=4)), bgr)
    np.testing.assert_array_equal(image_to_bgr(image_msg(bgr[..., ::-1], "rgb8")), bgr)
    bgra = np.concatenate([bgr, np.full((2, 3, 1), 255, np.uint8)], axis=2)
    np.testing.assert_array_equal(image_to_bgr(image_msg(bgra, "bgra8")), bgr)
    with pytest.raises(ValueError):
        image_to_bgr(image_msg(bgr, "yuv422"))


def test_depth_encodings_become_metres():
    metres = np.array([[1.5, np.nan], [0.25, 3.0]], dtype=np.float32)
    out = depth_to_metres(image_msg(metres, "32FC1"))
    np.testing.assert_allclose(out, metres)
    millimetres = np.array([[1500, 0], [250, 3000]], dtype=np.uint16)
    out = depth_to_metres(image_msg(millimetres, "16UC1"))
    assert out[0, 0] == pytest.approx(1.5) and math.isnan(out[0, 1])
