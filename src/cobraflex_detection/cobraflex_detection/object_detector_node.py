#!/usr/bin/env python3
"""
Object detector on the ZED Mini: vehicles and traffic signs.

Subscribes to the rectified left (RGB) image of the ZED Mini, its camera_info
and the depth map registered to that image, runs a YOLO-family detector
(yolo.py, backends.py) and publishes:

    detections                   vision_msgs/Detection2DArray    image pixels
    detections_3d                vision_msgs/Detection3DArray    metres, target_frame
    detections/markers           visualization_msgs/MarkerArray  boxes and labels
    detections/image/compressed  sensor_msgs/CompressedImage     annotated JPEG

The node serves both platforms with the same code: the topics of the ZED
wrapper on the robot and those of the rgbd_camera of urdf/robot.gazebo in
simulation; launch/object_detection.launch.py selects them (platform:=).

``detections`` holds every published detection with its box in image pixels;
the class_id of a hypothesis is the label of the model ("car", "stop sign").
``detections_3d`` holds the detections with a valid depth: the box centre is
the point of the visible surface at the box centre (geometry.py), expressed
in ``target_frame`` (default base_footprint; empty keeps the optical frame of
the camera). Sizes in base_footprint: x 0 (extent along the viewing direction
not observed), y width, z height; in the optical frame: x width, y height,
z 0. No tracking: the id fields are empty.

The node does not publish /cmd_vel. A frame that arrives while inference runs
is dropped, the subscriptions keep only the newest message, and max_rate_hz
caps the inference rate, so that the detector never queues stale frames and
leaves GPU and CPU time to the rest of the stack.
"""

import array
import math
import os
import time
from typing import List, NamedTuple, Optional, Tuple

from ament_index_python.packages import get_package_share_directory
import cv2
from geometry_msgs.msg import Point
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
import rclpy.time
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import (
    Detection2D,
    Detection2DArray,
    Detection3D,
    Detection3DArray,
    ObjectHypothesisWithPose,
)
from visualization_msgs.msg import Marker, MarkerArray

from .backends import make_backend
from .class_map import ClassMap, load_class_map
from .geometry import (
    back_project,
    box_depth,
    metric_extent,
    PinholeCamera,
    quaternion_matrix,
)
from .yolo import letterbox, postprocess, resolve_format, to_input_tensor


_CHANNELS = {
    "bgr8": 3,
    "rgb8": 3,
    "bgra8": 4,
    "rgba8": 4,
    "mono8": 1,
    "8uc1": 1,
    "8uc3": 3,
    "8uc4": 4,
}


class DetectedObject(NamedTuple):
    """One detection of a frame, with its metric data when depth is valid."""

    label: str
    category: str
    score: float
    box: np.ndarray
    point: Optional[np.ndarray]
    extent: Optional[Tuple[float, float]]

    @property
    def distance(self) -> float:
        """Return the distance from the camera in metres, or NaN without depth."""
        return float(np.linalg.norm(self.point)) if self.point is not None else math.nan


def image_to_bgr(msg: Image) -> np.ndarray:
    """Return an HxWx3 uint8 BGR array of a sensor_msgs/Image (rows padded by step)."""
    encoding = msg.encoding.lower()
    if encoding not in _CHANNELS:
        raise ValueError(f"unsupported image encoding {msg.encoding!r}")
    channels = _CHANNELS[encoding]
    step = msg.step or msg.width * channels
    flat = np.frombuffer(msg.data, dtype=np.uint8)
    pixels = flat.reshape(msg.height, step)[:, :msg.width * channels]
    pixels = pixels.reshape(msg.height, msg.width, channels)
    if encoding in ("bgr8", "8uc3"):
        return np.ascontiguousarray(pixels)  # a copy only if the rows are padded
    if encoding == "rgb8":
        return np.ascontiguousarray(pixels[:, :, ::-1])
    if encoding in ("bgra8", "8uc4"):
        return np.ascontiguousarray(pixels[:, :, :3])
    if encoding == "rgba8":
        return np.ascontiguousarray(pixels[:, :, 2::-1])
    return np.ascontiguousarray(np.repeat(pixels, 3, axis=2))


def depth_to_metres(msg: Image) -> np.ndarray:
    """Return a float32 depth array in metres; 32FC1 metres or 16UC1 millimetres."""
    encoding = msg.encoding.upper()
    if encoding == "32FC1":
        dtype, scale = np.dtype(">f4" if msg.is_bigendian else "<f4"), 1.0
    elif encoding in ("16UC1", "MONO16"):
        dtype, scale = np.dtype(">u2" if msg.is_bigendian else "<u2"), 0.001
    else:
        raise ValueError(f"unsupported depth encoding {msg.encoding!r}")
    per_row = (msg.step // dtype.itemsize) if msg.step else msg.width
    depth = np.frombuffer(msg.data, dtype=dtype).reshape(msg.height, per_row)[:, :msg.width]
    if scale != 1.0:
        metres = depth.astype(np.float32) * np.float32(scale)
        metres[depth == 0] = np.nan  # 0 marks an invalid pixel in millimetre images
        return metres
    return depth.astype(np.float32, copy=False)


def stamp_seconds(stamp) -> float:
    """Return a builtin_interfaces/Time as float seconds."""
    return float(stamp.sec) + 1e-9 * float(stamp.nanosec)


def draw_detections(image: np.ndarray, objects: List[DetectedObject], class_map: ClassMap):
    """Draw boxes and labels on a BGR image, in place."""
    scale = max(0.35, image.shape[1] / 1600.0)
    thickness = max(1, int(round(image.shape[1] / 640.0)))
    for obj in objects:
        r, g, b = class_map.color(obj.category)
        color = (int(255 * b), int(255 * g), int(255 * r))
        x1, y1, x2, y2 = (int(round(v)) for v in obj.box)
        cv2.rectangle(image, (x1, y1), (x2, y2), color, thickness)
        text = f"{obj.label} {obj.score:.2f}"
        if obj.point is not None:
            text += f" {obj.distance:.2f} m"
        (tw, th), base = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, scale, 1)
        top = max(0, y1 - th - base - 2)
        cv2.rectangle(image, (x1, top), (x1 + tw + 2, top + th + base + 2), color, cv2.FILLED)
        cv2.putText(
            image, text, (x1 + 1, top + th + 1), cv2.FONT_HERSHEY_SIMPLEX, scale,
            (255, 255, 255), 1, cv2.LINE_AA,
        )


class ObjectDetector(Node):
    """Run the detector on each camera frame and publish the results."""

    def __init__(self):
        """Load the model and the class map, then create the ROS interfaces."""
        super().__init__("object_detector")
        share = get_package_share_directory("cobraflex_detection")
        p = self._declare_parameters(os.path.join(share, "config", "coco_traffic.yaml"))

        model_path = os.path.expanduser(os.path.expandvars(p["model_path"]))
        if not model_path:
            raise ValueError("parameter model_path is empty; see README.md of cobraflex_detection")
        if not os.path.isfile(model_path):
            raise FileNotFoundError(
                f"model not found: {model_path}. The model is not part of the repository; "
                "README.md of cobraflex_detection describes the export of yolo11n.onnx"
            )
        providers = [s.strip() for s in p["providers"].split(",") if s.strip()]
        self._backend = make_backend(
            model_path,
            providers=providers,
            intra_op_threads=p["intra_op_threads"],
            cache_dir=os.path.expanduser(p["trt_cache_dir"]),
            input_size=p["input_size"],
        )
        class_map_path = os.path.expanduser(p["class_map_file"])
        self._class_map = load_class_map(class_map_path, self._backend.labels)
        if self._backend.labels and self._backend.labels != self._class_map.labels:
            self.get_logger().warn(
                f"the labels of {class_map_path} differ from the class names in the model; "
                "the class map is used"
            )
        self._allowed = self._class_map.allowed_mask()

        # Warm-up: the first inference initialises CUDA and, with the
        # TensorRT execution provider of ONNX Runtime, builds the engine
        # (minutes on a Jetson, cached in trt_cache_dir afterwards). The output
        # shape also fixes the output layout once.
        in_h, in_w = self._backend.input_hw
        self.get_logger().info(f"loading {model_path} ({self._backend.description})")
        start = time.perf_counter()
        output = self._backend.infer(np.zeros((1, 3, in_h, in_w), dtype=self._backend.input_dtype))
        warmup_ms = 1000.0 * (time.perf_counter() - start)
        self._format = resolve_format(
            output.shape, self._class_map.num_classes, p["output_format"]
        )

        self._p = p
        self._camera: Optional[PinholeCamera] = None
        self._depth: Optional[np.ndarray] = None
        self._depth_stamp = -math.inf
        self._last_run = -math.inf
        self._min_period = 1.0 / p["max_rate_hz"] if p["max_rate_hz"] > 0.0 else 0.0
        self._stats = {"frames": 0, "pre": 0.0, "infer": 0.0, "post": 0.0, "objects": 0}
        self._stats_start = time.monotonic()

        self._tf_buffer = None
        if p["target_frame"]:
            self._tf_buffer = Buffer()
            self._tf_listener = TransformListener(self._tf_buffer, self)

        # Newest message only: a frame that waits behind a running inference
        # is stale by the time it would be processed. BEST_EFFORT matches the
        # reliable publishers of the ZED wrapper and of the Gazebo bridge.
        sensor_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.BEST_EFFORT
        )
        # RELIABLE output matches both reliable subscribers (RViz default) and
        # best-effort ones.
        image_out_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE
        )
        self._pub_2d = self.create_publisher(Detection2DArray, "detections", 10)
        self._pub_3d = self.create_publisher(Detection3DArray, "detections_3d", 10)
        self._pub_markers = self.create_publisher(MarkerArray, "detections/markers", 10)
        self._pub_jpeg = None
        self._pub_raw = None
        if p["publish_annotated"]:
            self._pub_jpeg = self.create_publisher(
                CompressedImage, "detections/image/compressed", image_out_qos
            )
        if p["publish_annotated_raw"]:
            self._pub_raw = self.create_publisher(Image, "detections/image", image_out_qos)

        # Depth and camera_info are subscribed before the image, so that when
        # all three are ready in one executor cycle the depth of the same
        # frame is stored before the image callback reads it.
        if p["depth_topic"]:
            self.create_subscription(Image, p["depth_topic"], self._on_depth, sensor_qos)
        self.create_subscription(CameraInfo, p["camera_info_topic"], self._on_info, sensor_qos)
        if p["compressed_input"]:
            self.create_subscription(
                CompressedImage, p["image_topic"], self._on_compressed, sensor_qos
            )
        else:
            self.create_subscription(Image, p["image_topic"], self._on_image, sensor_qos)

        self.get_logger().info(
            f"input {in_w}x{in_h}, output {tuple(output.shape)} ({self._format}), warm-up "
            f"{warmup_ms:.0f} ms; publishing {self._class_map.published_labels()}; "
            f"image {p['image_topic']}, depth {p['depth_topic'] or 'disabled'}, "
            f"3-D frame {p['target_frame'] or 'camera optical frame'}"
        )

    def _declare_parameters(self, default_class_map: str) -> dict:
        """Declare all parameters and return their values."""
        defaults = {
            "model_path": "",
            "class_map_file": default_class_map,
            "output_format": "auto",
            "input_size": [0, 0],
            "confidence_threshold": 0.35,
            "iou_threshold": 0.45,
            "max_detections": 50,
            "providers": "",
            "intra_op_threads": 0,
            "trt_cache_dir": "~/.cache/cobraflex_detection",
            "max_rate_hz": 10.0,
            "image_topic": "/zed/zed_node/rgb/color/rect/image",
            "camera_info_topic": "/zed/zed_node/rgb/color/rect/camera_info",
            "depth_topic": "/zed/zed_node/depth/depth_registered",
            "compressed_input": False,
            "depth_max_age": 0.15,
            "depth_roi_fraction": 0.4,
            "depth_percentile": 50.0,
            "min_depth": 0.1,
            "max_depth": 15.0,
            "target_frame": "base_footprint",
            "publish_annotated": True,
            "publish_annotated_raw": False,
            "annotated_jpeg_quality": 80,
            "marker_lifetime": 0.5,
            "log_period": 10.0,
        }
        values = {}
        for name, default in defaults.items():
            self.declare_parameter(name, default)
            values[name] = self.get_parameter(name).value
        if not values["class_map_file"]:
            values["class_map_file"] = default_class_map
        values["target_frame"] = values["target_frame"].lstrip("/")
        return values

    # ---------------------------------------------------------------- inputs
    def _on_info(self, msg: CameraInfo) -> None:
        """Store the intrinsics of the colour image."""
        try:
            self._camera = PinholeCamera.from_k(msg.k, msg.width, msg.height)
        except ValueError as exc:
            self.get_logger().warn(f"camera_info ignored: {exc}", throttle_duration_sec=10.0)

    def _on_depth(self, msg: Image) -> None:
        """Store the newest depth map, in metres."""
        try:
            self._depth = depth_to_metres(msg)
            self._depth_stamp = stamp_seconds(msg.header.stamp)
        except ValueError as exc:
            self.get_logger().warn(f"depth ignored: {exc}", throttle_duration_sec=10.0)

    def _on_compressed(self, msg: CompressedImage) -> None:
        """Decode a compressed frame and process it."""
        if not self._due():
            return
        image = cv2.imdecode(np.frombuffer(msg.data, dtype=np.uint8), cv2.IMREAD_COLOR)
        if image is None:
            self.get_logger().warn("undecodable compressed frame", throttle_duration_sec=5.0)
            return
        self._process(image, msg.header)

    def _on_image(self, msg: Image) -> None:
        """Convert a raw frame and process it."""
        if not self._due():
            return
        try:
            image = image_to_bgr(msg)
        except ValueError as exc:
            self.get_logger().warn(str(exc), throttle_duration_sec=5.0)
            return
        self._process(image, msg.header)

    def _due(self) -> bool:
        """Apply max_rate_hz: return True if a frame is to be processed now."""
        now = time.monotonic()
        if now - self._last_run < self._min_period:
            return False
        self._last_run = now
        return True

    # ------------------------------------------------------------ processing
    def _process(self, image: np.ndarray, header) -> None:
        """Detect, localise and publish the objects of one frame."""
        p = self._p
        t0 = time.perf_counter()
        in_h, in_w = self._backend.input_hw
        canvas, geo = letterbox(image, in_h, in_w)
        tensor = to_input_tensor(canvas, self._backend.input_dtype)
        t1 = time.perf_counter()
        output = self._backend.infer(tensor)
        t2 = time.perf_counter()
        dets = postprocess(
            output,
            geo,
            image.shape[0],
            image.shape[1],
            self._class_map.num_classes,
            self._format,
            p["confidence_threshold"],
            p["iou_threshold"],
            self._allowed,
            p["max_detections"],
        )
        objects = self._localise(dets, header, image.shape)
        self._publish(objects, header, image)
        t3 = time.perf_counter()
        self._record(t1 - t0, t2 - t1, t3 - t2, len(objects))

    def _localise(self, dets, header, shape) -> List[DetectedObject]:
        """Attach label, category and, with a valid depth, the metric position."""
        p = self._p
        height, width = shape[:2]
        camera = self._camera.scaled_to(width, height) if self._camera is not None else None
        depth = self._depth
        if depth is not None:
            age = abs(stamp_seconds(header.stamp) - self._depth_stamp)
            if age > p["depth_max_age"]:
                depth = None
        objects = []
        for i in range(dets.count):
            class_id = int(dets.class_ids[i])
            box = dets.boxes[i]
            point = extent = None
            if camera is not None and depth is not None:
                sx = depth.shape[1] / width
                sy = depth.shape[0] / height
                z = box_depth(
                    depth,
                    (box[0] * sx, box[1] * sy, box[2] * sx, box[3] * sy),
                    roi_fraction=p["depth_roi_fraction"],
                    percentile=p["depth_percentile"],
                    min_depth=p["min_depth"],
                    max_depth=p["max_depth"],
                )
                if math.isfinite(z):
                    u = 0.5 * (box[0] + box[2])
                    v = 0.5 * (box[1] + box[3])
                    point = back_project(u, v, z, camera)
                    extent = metric_extent(box, z, camera)
            objects.append(
                DetectedObject(
                    label=self._class_map.label(class_id),
                    category=self._class_map.category(class_id) or "other",
                    score=float(dets.scores[i]),
                    box=box,
                    point=point,
                    extent=extent,
                )
            )
        if dets.count and (camera is None or depth is None):
            missing = "camera_info" if camera is None else "depth map within depth_max_age"
            if p["depth_topic"] or camera is None:
                self.get_logger().warn(
                    f"no {missing}: detections without 3-D position", throttle_duration_sec=10.0
                )
        return objects

    def _camera_to_target(self, source_frame: str):
        """Return (frame, R, t) that map optical-frame points to the output frame."""
        target = self._p["target_frame"]
        if not target or target == source_frame:
            return source_frame, None, None
        try:
            tf = self._tf_buffer.lookup_transform(target, source_frame, rclpy.time.Time())
        except TransformException as exc:
            self.get_logger().warn(
                f"no transform {source_frame} -> {target}: {exc}", throttle_duration_sec=10.0
            )
            return None, None, None
        q = tf.transform.rotation
        t = tf.transform.translation
        return target, quaternion_matrix(q.x, q.y, q.z, q.w), np.array([t.x, t.y, t.z])

    # ------------------------------------------------------------ publishing
    def _publish(self, objects: List[DetectedObject], header, image: np.ndarray) -> None:
        """Publish the 2-D and 3-D detections, the markers and the annotated image."""
        p = self._p
        array_2d = Detection2DArray()
        array_2d.header = header
        for obj in objects:
            det = Detection2D()
            det.header = header
            x1, y1, x2, y2 = (float(v) for v in obj.box)
            det.bbox.center.position.x = 0.5 * (x1 + x2)
            det.bbox.center.position.y = 0.5 * (y1 + y2)
            det.bbox.size_x = x2 - x1
            det.bbox.size_y = y2 - y1
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = obj.label
            hyp.hypothesis.score = obj.score
            det.results.append(hyp)
            array_2d.detections.append(det)
        self._pub_2d.publish(array_2d)

        source_frame = header.frame_id.lstrip("/")
        frame, rotation, translation = self._camera_to_target(source_frame)
        if frame is not None:
            array_3d, markers = self._metric_messages(
                objects, header, frame, rotation, translation
            )
            self._pub_3d.publish(array_3d)
            self._pub_markers.publish(markers)

        jpeg_wanted = self._pub_jpeg is not None and self._pub_jpeg.get_subscription_count() > 0
        raw_wanted = self._pub_raw is not None and self._pub_raw.get_subscription_count() > 0
        if jpeg_wanted or raw_wanted:
            annotated = np.array(image, copy=True)
            draw_detections(annotated, objects, self._class_map)
            if jpeg_wanted:
                ok, jpeg = cv2.imencode(
                    ".jpg", annotated, [cv2.IMWRITE_JPEG_QUALITY, int(p["annotated_jpeg_quality"])]
                )
                if ok:
                    msg = CompressedImage()
                    msg.header = header
                    msg.format = "jpeg"
                    # array.array('B', ...) is the fast path of the rclpy setter
                    # of uint8[] fields; bytes or numpy input is checked element
                    # by element in Python (see csi_camera_node).
                    msg.data = array.array("B", jpeg.tobytes())
                    self._pub_jpeg.publish(msg)
            if raw_wanted:
                msg = Image()
                msg.header = header
                msg.height, msg.width = annotated.shape[:2]
                msg.encoding = "bgr8"
                msg.is_bigendian = False
                msg.step = int(annotated.strides[0])
                msg.data = array.array("B", annotated.tobytes())
                self._pub_raw.publish(msg)

    def _metric_messages(self, objects, header, frame, rotation, translation):
        """Build the Detection3DArray and the MarkerArray in the output frame."""
        in_optical = rotation is None
        array_3d = Detection3DArray()
        array_3d.header.stamp = header.stamp
        array_3d.header.frame_id = frame
        markers = MarkerArray()
        clear = Marker()
        clear.header = array_3d.header
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)
        lifetime = Duration(seconds=float(self._p["marker_lifetime"])).to_msg()

        for index, obj in enumerate(o for o in objects if o.point is not None):
            point = obj.point if in_optical else rotation @ obj.point + translation
            width, height = obj.extent
            if in_optical:
                size = (width, height, 0.0)
            else:
                size = (0.0, width, height)

            det = Detection3D()
            det.header = array_3d.header
            det.bbox.center.position.x = float(point[0])
            det.bbox.center.position.y = float(point[1])
            det.bbox.center.position.z = float(point[2])
            det.bbox.center.orientation.w = 1.0
            det.bbox.size.x, det.bbox.size.y, det.bbox.size.z = (float(s) for s in size)
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = obj.label
            hyp.hypothesis.score = obj.score
            hyp.pose.pose = det.bbox.center
            det.results.append(hyp)
            array_3d.detections.append(det)

            r, g, b = self._class_map.color(obj.category)
            box = Marker()
            box.header = array_3d.header
            box.ns = "detections"
            box.id = 2 * index
            box.type = Marker.CUBE
            box.action = Marker.ADD
            box.pose = det.bbox.center
            # A flat box has no volume in RViz; 3 cm of thickness keeps it visible.
            box.scale.x = max(size[0], 0.03)
            box.scale.y = max(size[1], 0.03)
            box.scale.z = max(size[2], 0.03)
            box.color.r, box.color.g, box.color.b, box.color.a = r, g, b, 0.45
            box.lifetime = lifetime
            markers.markers.append(box)

            text = Marker()
            text.header = array_3d.header
            text.ns = "labels"
            text.id = 2 * index + 1
            text.type = Marker.TEXT_VIEW_FACING
            text.action = Marker.ADD
            text.pose.orientation.w = 1.0
            above = Point()
            above.x, above.y, above.z = (float(v) for v in point)
            text_height = max(0.03, 0.25 * height)
            if in_optical:
                above.y -= 0.5 * height + text_height  # optical y points down
            else:
                above.z += 0.5 * height + text_height
            text.pose.position = above
            text.scale.z = text_height
            text.color.r = text.color.g = text.color.b = text.color.a = 1.0
            text.text = f"{obj.label} {obj.score:.2f} | {obj.distance:.2f} m"
            text.lifetime = lifetime
            markers.markers.append(text)
        return array_3d, markers

    def _record(self, pre: float, infer: float, post: float, count: int) -> None:
        """Accumulate timings and log a summary every log_period seconds."""
        stats = self._stats
        stats["frames"] += 1
        stats["pre"] += pre
        stats["infer"] += infer
        stats["post"] += post
        stats["objects"] += count
        elapsed = time.monotonic() - self._stats_start
        if elapsed < self._p["log_period"]:
            return
        n = max(stats["frames"], 1)
        self.get_logger().info(
            f"{stats['frames'] / elapsed:.1f} Hz | pre {1000 * stats['pre'] / n:.1f} ms, "
            f"inference {1000 * stats['infer'] / n:.1f} ms, post {1000 * stats['post'] / n:.1f} ms"
            f" | {stats['objects'] / n:.1f} objects per frame"
        )
        self._stats = {"frames": 0, "pre": 0.0, "infer": 0.0, "post": 0.0, "objects": 0}
        self._stats_start = time.monotonic()

    def destroy_node(self) -> bool:
        """Release the inference runtime, then the node."""
        try:
            self._backend.close()
        except Exception:  # noqa: BLE001 - release must never mask the shutdown
            pass
        return super().destroy_node()


def main(args=None):
    """Run the object detector node."""
    rclpy.init(args=args)
    node = None
    try:
        node = ObjectDetector()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        # Under `ros2 launch`, Ctrl-C arrives as ExternalShutdownException
        # instead of KeyboardInterrupt; catching it gives exit status 0.
        pass
    except (FileNotFoundError, ImportError, RuntimeError, ValueError) as exc:
        # Configuration errors (model, class map, runtime) as one readable
        # line instead of a traceback; the exit status stays non-zero.
        rclpy.logging.get_logger("object_detector").fatal(str(exc))
        raise SystemExit(1)
    finally:
        if node is not None:
            node.destroy_node()
        # After an external shutdown the context is already down; a second
        # shutdown() call raises an exception.
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
