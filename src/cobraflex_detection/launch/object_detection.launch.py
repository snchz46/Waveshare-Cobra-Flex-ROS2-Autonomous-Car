"""
Object detector on the ZED Mini images: vehicles and traffic signs.

platform:=robot   topics of the ZED wrapper, started by layer 2
                  (cobraflex_sensors.launch.xml); wall clock. Runs on the
                  Jetson, next to the camera, so that raw images do not cross
                  the Wi-Fi.
platform:=sim     simulated ZED Mini of urdf/robot.gazebo (camera/left/*);
                  simulation clock.

A topic argument left empty takes the value of the platform. The ZED wrapper
uses the topic names of release 5.1 and later (rgb/color/rect/image); an older
wrapper publishes rgb/image_rect_color and is selected with image_topic:= and
camera_info_topic:=.

compressed_input:=true subscribes to a sensor_msgs/CompressedImage instead,
for a detector on the lab PC fed by the compressed stream of the robot; the
depth map is not transmitted then, and use_depth:=false is set with it.

The model is not part of the repository: README.md of this package describes
the export of yolo11n.onnx and the TensorRT engine of the Jetson.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


PLATFORMS = {
    "robot": {
        "image_topic": "/zed/zed_node/rgb/color/rect/image",
        "camera_info_topic": "/zed/zed_node/rgb/color/rect/camera_info",
        "depth_topic": "/zed/zed_node/depth/depth_registered",
        "use_sim_time": "false",
    },
    "sim": {
        "image_topic": "/camera/left/image",
        "camera_info_topic": "/camera/left/camera_info",
        "depth_topic": "/camera/left/depth_image",
        "use_sim_time": "true",
    },
}


def _truthy(value: str) -> bool:
    """Return True for the launch-argument spellings of true."""
    return value.strip().lower() in ("true", "1", "yes")


def _launch_setup(context):
    """Resolve the platform defaults and create the detector (and RViz)."""
    platform = LaunchConfiguration("platform").perform(context)
    if platform not in PLATFORMS:
        raise RuntimeError(f"platform must be one of {sorted(PLATFORMS)}, got {platform!r}")
    defaults = PLATFORMS[platform]

    def value(name):
        """Return a launch argument, or the platform default when it is empty."""
        text = LaunchConfiguration(name).perform(context)
        return text if text else defaults[name]

    use_sim_time = _truthy(value("use_sim_time"))
    use_depth = _truthy(LaunchConfiguration("use_depth").perform(context))
    overrides = {
        "model_path": LaunchConfiguration("model").perform(context),
        "image_topic": value("image_topic"),
        "camera_info_topic": value("camera_info_topic"),
        "depth_topic": value("depth_topic") if use_depth else "",
        "compressed_input": _truthy(LaunchConfiguration("compressed_input").perform(context)),
        "target_frame": LaunchConfiguration("target_frame").perform(context),
        "use_sim_time": use_sim_time,
    }
    class_map = LaunchConfiguration("class_map").perform(context)
    if class_map:
        overrides["class_map_file"] = class_map

    actions = [
        Node(
            package="cobraflex_detection",
            executable="object_detector_node",
            name="object_detector",
            output="screen",
            parameters=[LaunchConfiguration("params_file").perform(context), overrides],
        )
    ]
    if _truthy(LaunchConfiguration("rviz").perform(context)):
        share = get_package_share_directory("cobraflex_detection")
        actions.append(
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz_detection",
                arguments=["-d", os.path.join(share, "rviz", "object_detection.rviz")],
                parameters=[{"use_sim_time": use_sim_time}],
                output="log",
            )
        )
    return actions


def generate_launch_description():
    """Build the launch description of the object detector."""
    share = get_package_share_directory("cobraflex_detection")
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "platform",
                default_value="robot",
                description="robot (ZED wrapper topics, wall clock) or sim (Gazebo, /clock).",
            ),
            DeclareLaunchArgument(
                "model",
                default_value="~/models/yolo11n.onnx",
                description="Model file: .onnx (ONNX Runtime) or .engine (TensorRT, Jetson).",
            ),
            DeclareLaunchArgument(
                "class_map",
                default_value="",
                description="Class map YAML; empty = config/coco_traffic.yaml.",
            ),
            DeclareLaunchArgument(
                "params_file",
                default_value=os.path.join(share, "config", "object_detector.yaml"),
                description="Parameter file of the detector.",
            ),
            DeclareLaunchArgument(
                "image_topic",
                default_value="",
                description="Colour image; empty = default of the platform.",
            ),
            DeclareLaunchArgument(
                "camera_info_topic",
                default_value="",
                description="camera_info of the colour image; empty = default of the platform.",
            ),
            DeclareLaunchArgument(
                "depth_topic",
                default_value="",
                description="Depth map registered to the image; empty = default of the platform.",
            ),
            DeclareLaunchArgument(
                "use_depth",
                default_value="true",
                description="Metric position from the depth map (detections_3d, markers).",
            ),
            DeclareLaunchArgument(
                "compressed_input",
                default_value="false",
                description="image_topic is a sensor_msgs/CompressedImage (detector on the PC).",
            ),
            DeclareLaunchArgument(
                "target_frame",
                default_value="base_footprint",
                description="Frame of detections_3d; empty keeps the optical frame of the camera.",
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="",
                description="Empty = default of the platform (sim: true, robot: false).",
            ),
            DeclareLaunchArgument(
                "rviz",
                default_value="false",
                description="Open RViz with rviz/object_detection.rviz (not on the robot).",
            ),
            OpaqueFunction(function=_launch_setup),
        ]
    )
