"""Unit tests of the depth-based localisation."""

import math

import numpy as np
import pytest

from cobraflex_detection.geometry import (
    back_project,
    box_depth,
    metric_extent,
    PinholeCamera,
    quaternion_matrix,
)


# Simulated ZED Mini of robot.gazebo: 480x270, HFOV 102 deg.
FX = 240.0 / math.tan(math.radians(51.0))
K = [FX, 0.0, 240.0, 0.0, FX, 135.0, 0.0, 0.0, 1.0]


def test_camera_from_k_and_rescaling():
    cam = PinholeCamera.from_k(K, 480, 270)
    assert cam.fx == pytest.approx(194.35, abs=0.01)
    half = cam.scaled_to(240, 135)
    assert (half.fx, half.cx, half.cy) == pytest.approx((cam.fx / 2, 120.0, 67.5))
    assert cam.scaled_to(480, 270) is cam
    with pytest.raises(ValueError):
        PinholeCamera.from_k([0.0] * 9, 480, 270)  # camera_info of an uncalibrated camera


def test_box_depth_ignores_background_and_invalid_pixels():
    depth = np.full((270, 480), 5.0, dtype=np.float32)  # background at 5 m
    depth[100:200, 200:300] = 1.5  # object
    depth[140:150, 240:250] = np.nan  # hole in the depth map
    depth[150:152, 240:300] = 0.01  # below min_depth
    # The box is 40 % larger than the object; its central part is all object.
    box = (180, 80, 320, 220)
    assert box_depth(depth, box) == pytest.approx(1.5)
    # With the whole box, the background enters the higher percentiles only.
    assert box_depth(depth, box, roi_fraction=1.0, percentile=30.0) == pytest.approx(1.5)


def test_box_depth_without_enough_valid_pixels_is_nan():
    depth = np.full((100, 100), np.inf, dtype=np.float32)
    assert math.isnan(box_depth(depth, (10, 10, 60, 60)))
    depth[30:40, 30:40] = 25.0  # beyond max_depth
    assert math.isnan(box_depth(depth, (10, 10, 60, 60), max_depth=20.0))
    # A box of a few pixels needs only as many valid values as it has pixels.
    depth[50, 50] = 2.0
    assert box_depth(depth, (49.8, 49.8, 50.6, 50.6)) == pytest.approx(2.0)


def test_back_projection_and_extent():
    cam = PinholeCamera.from_k(K, 480, 270)
    np.testing.assert_allclose(back_project(240.0, 135.0, 2.0, cam), [0.0, 0.0, 2.0])
    x, y, z = back_project(240.0 + cam.fx, 135.0 - cam.fy, 2.0, cam)
    assert (x, y, z) == pytest.approx((2.0, -2.0, 2.0))  # 45 deg right and up
    width, height = metric_extent((0.0, 0.0, cam.fx, 0.5 * cam.fy), 3.0, cam)
    assert (width, height) == pytest.approx((3.0, 1.5))


def test_quaternion_matrix():
    np.testing.assert_allclose(quaternion_matrix(0, 0, 0, 1), np.eye(3), atol=1e-12)
    half = math.sqrt(0.5)
    yaw90 = quaternion_matrix(0, 0, half, half)
    np.testing.assert_allclose(yaw90 @ [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], atol=1e-12)
    # Optical frame (z forward, x right, y down) to a body frame (x forward,
    # y left, z up): the rotation of the *_camera_frame_optical joints.
    optical = quaternion_matrix(-0.5, 0.5, -0.5, 0.5)
    np.testing.assert_allclose(optical @ [0.0, 0.0, 1.0], [1.0, 0.0, 0.0], atol=1e-12)
    np.testing.assert_allclose(optical @ [1.0, 0.0, 0.0], [0.0, -1.0, 0.0], atol=1e-12)
    with pytest.raises(ValueError):
        quaternion_matrix(0, 0, 0, 0)
