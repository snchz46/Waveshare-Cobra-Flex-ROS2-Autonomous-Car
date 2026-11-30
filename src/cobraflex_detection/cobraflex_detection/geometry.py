"""
Metric position of a detection from the depth map registered to the image.

Pure NumPy (test/test_geometry.py). The ZED Mini registers its depth map to
the left image, and the simulated rgbd_camera of robot.gazebo renders depth
and colour from one optical frame, so on both platforms a pixel of the colour
image and the same pixel of the depth image see the same point. The pinhole
intrinsics come from the camera_info of the colour image.

The position of a detection is the back-projection of the box centre at a
robust depth of the central part of the box: the median of the valid depths of
the central ``roi_fraction`` of the box width and height. The central part
excludes most of the background that a bounding box always contains at its
edges, and the median excludes the remaining outliers. The result is a point
on the visible surface of the object, not its centroid: the extent of the
object along the viewing direction is not observed by a single view.
"""

import math
from typing import NamedTuple, Sequence, Tuple

import numpy as np


class PinholeCamera(NamedTuple):
    """Intrinsics of a rectified pinhole camera, for an image of width x height."""

    fx: float
    fy: float
    cx: float
    cy: float
    width: int
    height: int

    @classmethod
    def from_k(cls, k: Sequence[float], width: int, height: int) -> "PinholeCamera":
        """Build the camera from the row-major 3x3 K of a sensor_msgs/CameraInfo."""
        values = [float(v) for v in k]
        if len(values) != 9:
            raise ValueError(f"K must have 9 elements, got {len(values)}")
        fx, cx, fy, cy = values[0], values[2], values[4], values[5]
        if fx <= 0.0 or fy <= 0.0 or width <= 0 or height <= 0:
            raise ValueError("camera_info carries no valid intrinsics (fx, fy or size is zero)")
        return cls(fx, fy, cx, cy, int(width), int(height))

    def scaled_to(self, width: int, height: int) -> "PinholeCamera":
        """Return the intrinsics for the same camera at another image resolution."""
        if (width, height) == (self.width, self.height):
            return self
        sx = width / self.width
        sy = height / self.height
        return PinholeCamera(
            self.fx * sx, self.fy * sy, self.cx * sx, self.cy * sy, int(width), int(height)
        )


def box_depth(
    depth: np.ndarray,
    box: Sequence[float],
    roi_fraction: float = 0.4,
    percentile: float = 50.0,
    min_depth: float = 0.1,
    max_depth: float = 20.0,
    min_valid: int = 5,
) -> float:
    """
    Return a robust depth in metres of the object inside a box, or NaN.

    ``depth`` is a 2-D float array in metres (NaN or inf where invalid); ``box``
    is x1, y1, x2, y2 in pixels of that array. The depth is the given
    percentile of the valid values in the central ``roi_fraction`` of the box.
    NaN is returned when fewer than ``min_valid`` valid values remain (capped
    at the number of pixels of the region, so that small boxes are usable).
    """
    rows, cols = depth.shape[:2]
    x1, y1, x2, y2 = (float(v) for v in box)
    frac = min(max(float(roi_fraction), 0.0), 1.0)
    cx, cy = 0.5 * (x1 + x2), 0.5 * (y1 + y2)
    half_w = 0.5 * (x2 - x1) * frac
    half_h = 0.5 * (y2 - y1) * frac
    c0 = min(max(int(math.floor(cx - half_w)), 0), cols - 1)
    r0 = min(max(int(math.floor(cy - half_h)), 0), rows - 1)
    c1 = min(max(int(math.ceil(cx + half_w)), c0 + 1), cols)
    r1 = min(max(int(math.ceil(cy + half_h)), r0 + 1), rows)
    roi = np.asarray(depth[r0:r1, c0:c1], dtype=np.float32)
    with np.errstate(invalid="ignore"):
        valid = roi[np.isfinite(roi) & (roi >= min_depth) & (roi <= max_depth)]
    if valid.size < min(int(min_valid), roi.size) or valid.size == 0:
        return math.nan
    return float(np.percentile(valid, percentile))


def back_project(u: float, v: float, z: float, cam: PinholeCamera) -> np.ndarray:
    """Return the point (x right, y down, z forward) of pixel (u, v) at depth z."""
    return np.array([(u - cam.cx) * z / cam.fx, (v - cam.cy) * z / cam.fy, z], dtype=np.float64)


def metric_extent(box: Sequence[float], z: float, cam: PinholeCamera) -> Tuple[float, float]:
    """Return the width and height in metres that a box spans at depth z."""
    x1, y1, x2, y2 = (float(v) for v in box)
    return (x2 - x1) * z / cam.fx, (y2 - y1) * z / cam.fy


def quaternion_matrix(x: float, y: float, z: float, w: float) -> np.ndarray:
    """Return the 3x3 rotation matrix of a quaternion (normalised first)."""
    q = np.array([x, y, z, w], dtype=np.float64)
    norm = np.linalg.norm(q)
    if norm < 1e-12:
        raise ValueError("zero quaternion")
    x, y, z, w = q / norm
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ]
    )
