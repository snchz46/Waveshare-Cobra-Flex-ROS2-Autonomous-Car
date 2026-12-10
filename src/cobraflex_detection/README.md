# cobraflex_detection

Object detection on the ZED Mini of the CobraFlex: vehicles and traffic signs.
A detector of the YOLO family processes the rectified left image; the metric
position of each detection comes from the depth map registered to that image.
The same node runs on the ZED Mini simulated in Gazebo and on the physical one.

```mermaid
flowchart LR
    Z["ZED Mini<br/>zed_wrapper or Gazebo"] -- "image, camera_info,<br/>depth" --> D["object_detector"]
    D -- "detections<br/>detections_3d" --> C["consumers"]
    D -- "detections/markers<br/>detections/image/compressed" --> R["RViz on the PC"]
```

The node does not publish `/cmd_vel` and can run next to any application of
layer 3 (teleoperation, Nav2, lane keeping).

## Separate package

Like `cobraflex_teleop_gui`, the package is separate to keep the inference
runtime out of the dependencies of `cobraflex`. No package of the workspace
depends on it.

| Machine | Runtime | Model |
| --- | --- | --- |
| Lab PC (Jazzy) | ONNX Runtime (CPU, `pip`) | `.onnx` |
| Robot (Jetson, Humble) | TensorRT of JetPack (GPU) | `.engine`, built on the Jetson itself |
| Robot without TensorRT | ONNX Runtime (CPU) | `.onnx`; loads the CPU that the ZED wrapper and the EKF use |

`backends.py` chooses the runtime by the file extension. The TensorRT engine
runs with the Python bindings of JetPack and `libcudart` through `ctypes`,
without additional packages. GPU builds of ONNX Runtime for JetPack 6 are only
distributed on third-party pip indexes.

## Model

The model is not part of the repository. Export of YOLO11n pretrained on COCO,
once, on the PC (in a virtual environment of its own; Ultralytics is not needed
to run the detector):

```bash
python3 -m venv ~/venvs/yolo && source ~/venvs/yolo/bin/activate
pip install ultralytics
mkdir -p ~/models && cd ~/models
python3 -c "from ultralytics import YOLO; YOLO('yolo11n.pt').export(format='onnx', imgsz=(384, 640), opset=17)"
deactivate
```

`imgsz=(384, 640)` (height, width) fits the 16:9 images of the ZED: a square
640x640 input spends 44 % of its pixels on padding. `opset=17` is the highest
that TensorRT 8.6 of JetPack 6.0 accepts; without it, the export uses the
latest opset of the installed PyTorch version. The file
`~/models/yolo11n.onnx` carries the class names and the input size in its
metadata.

Licence: the Ultralytics YOLO weights are distributed under AGPL-3.0. The
detector does not import Ultralytics and accepts other models with the same
output format (`output_format` in `yolo.py`); the choice of the model and of
its licence rests with the user.

TensorRT engine on the robot, with the `.onnx` copied to `~/models` on the
Jetson:

```bash
/usr/src/tensorrt/bin/trtexec --onnx=$HOME/models/yolo11n.onnx \
  --saveEngine=$HOME/models/yolo11n.engine --fp16
```

The build takes several minutes. The engine depends on the GPU and on the
TensorRT version: it is rebuilt after a JetPack update.

## Running

Simulation, one command (Gazebo with `traffic_objects.world`, detector and
RViz):

```bash
ros2 launch cobraflex_detection object_detection_gazebo.launch.py
ros2 launch cobraflex_teleop_gui teleop_gui.launch.py max_linear:=0.2   # drive through the scene
```

The robot starts in the right lane. Two of the vehicles move: one ahead in
the same lane, moving away, and one oncoming in the left lane
([traffic scenario of cobraflex](../cobraflex/README.md#traffic-scenario-in-simulation));
`traffic:=false` keeps the scene static.

Robot, with layers 1 and 2 running
([3_ROBOT_OPERATION.md](../../docs/3_ROBOT_OPERATION.md#76-object-detection)):

```bash
# [C3] on the robot
ros2 launch cobraflex_detection object_detection.launch.py model:=$HOME/models/yolo11n.engine
# [PC]
rviz2 -d $(ros2 pkg prefix cobraflex_detection)/share/cobraflex_detection/rviz/object_detection.rviz
```

Detector on the PC on the compressed image of the robot, without depth (no
`detections_3d`):

```bash
ros2 launch cobraflex_detection object_detection.launch.py \
  image_topic:=/zed/zed_node/rgb/color/rect/image/compressed \
  compressed_input:=true use_depth:=false
```

Launch arguments: `platform` (`robot`, `sim`), `model`, `class_map`,
`params_file`, `image_topic`, `camera_info_topic`, `depth_topic`, `use_depth`,
`compressed_input`, `target_frame`, `use_sim_time`, `rviz`. An empty topic
takes the value of the platform:

| Platform | Image | Depth | Clock |
| --- | --- | --- | --- |
| `robot` | `/zed/zed_node/rgb/color/rect/image` | `/zed/zed_node/depth/depth_registered` | System |
| `sim` | `/camera/left/image` | `/camera/left/depth_image` | `/clock` |

The robot topic names are those of the ZED wrapper from version 5.1 on; an
older wrapper publishes `rgb/image_rect_color`, set with `image_topic:=` and
`camera_info_topic:=`. Check: `ros2 topic list | grep zed_node`.

## Output topics

| Topic | Type | Content |
| --- | --- | --- |
| `detections` | `vision_msgs/Detection2DArray` | All detections; box in image pixels; `class_id` = label of the model (`car`, `stop sign`) |
| `detections_3d` | `vision_msgs/Detection3DArray` | Detections with a valid depth, in `target_frame` (default `base_footprint`) |
| `detections/markers` | `visualization_msgs/MarkerArray` | Boxes and labels with the distance, for RViz |
| `detections/image/compressed` | `sensor_msgs/CompressedImage` | Annotated image in JPEG; encoded only when it has subscribers |

In `detections_3d` the centre of the box is the point of the visible surface at
the centre of the image box: the median of the depth over the central area of
the box (`depth_roi_fraction`), back-projected with the `camera_info`. Size in
`base_footprint`: `x` 0 (the extent along the viewing direction is not
observed), `y` width, `z` height. No tracking between images: the `id` fields
are empty. `vision_msgs` is at version 4.1.1 on Humble and on Jazzy, so the
messages are identical on the robot and on the PC.

## Parameters

`config/object_detector.yaml`; the main ones:

| Parameter | Default | Effect |
| --- | --- | --- |
| `confidence_threshold` | 0.35 | Minimum score of a published detection |
| `iou_threshold` | 0.45 | Overlap above which two boxes of the same class are merged |
| `max_rate_hz` | 10.0 | Maximum inference rate; the images in between are dropped |
| `output_format` | `auto` | `ultralytics`, `yolov5` or `end2end`; `auto` infers it from the shape of the output |
| `intra_op_threads` | 0 | CPU threads of ONNX Runtime; 2 to 3 on the Jetson without TensorRT |
| `depth_roi_fraction` | 0.4 | Central fraction of the box used for the depth |
| `min_depth` / `max_depth` | 0.1 / 15.0 m | Valid depths |
| `target_frame` | `base_footprint` | Frame of `detections_3d`; empty = optical frame of the camera |

## Classes

`config/coco_traffic.yaml` selects from the 80 COCO classes:

| Category | Classes |
| --- | --- |
| `vehicle` | `bicycle`, `car`, `motorcycle`, `bus`, `truck` |
| `traffic_sign` | `stop sign` |
| `traffic_light` | `traffic light` |

COCO contains a single traffic sign, `stop sign`. Classes not listed are
discarded even when they are the best class of a box.

## Custom model

The vehicles of the lab (other CobraFlex robots) and signs other than STOP
require a model trained on them:

1. **Images.** Recording of the compressed topic on the robot, with layer 2
   running: `ros2 bag record /zed/zed_node/rgb/color/rect/image/compressed`;
   extraction of one image out of every few to avoid duplicates.
2. **Labelling** in YOLO format (CVAT, Label Studio or another tool), under the
   lighting conditions and at the distances of use.
3. **Training and export** on the PC, starting from the COCO weights:

   ```bash
   yolo detect train data=lab.yaml model=yolo11n.pt imgsz=640 epochs=100
   python3 -c "from ultralytics import YOLO; YOLO('runs/detect/train/weights/best.pt').export(format='onnx', imgsz=(384, 640), opset=17)"
   ```

4. **Class map** with the labels of the model, for example `lab.yaml` next to
   the model, and `class_map:=` in the launch:

   ```yaml
   categories:
     vehicle: [cobraflex]
     traffic_sign: [stop, give_way, priority_road, speed_limit_30]
   ```

   The `labels` list is omitted for an Ultralytics `.onnx`, which carries the
   names in its metadata; for an `.engine` it is mandatory, in the output order
   of the model. A class map whose number of labels differs from that of the
   model stops the node at startup.

## Limitations

- Range: a vehicle 0.2 m wide spans about 30 pixels at 2 m in the 640x360
  image of the ZED; reliable detection of lab-scale objects is limited to about
  2 m.
- The depth of the ZED Mini is valid from about 0.1 m; textureless or
  reflective surfaces leave holes, and the detection then has no 3D position.
- No tracking: each image is processed independently.
- The `traffic_objects.world` world downloads its models from Gazebo Fuel on
  the first start.

## Tests

```bash
colcon test --packages-select cobraflex_detection
colcon test-result --verbose
```

`test_yolo.py`, `test_class_map.py` and `test_geometry.py` require neither ROS
nor an inference runtime; `test_image_conversion.py` requires `rclpy` and
OpenCV.
