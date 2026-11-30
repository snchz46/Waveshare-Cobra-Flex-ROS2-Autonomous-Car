"""
Object detection in Gazebo: traffic_objects.world, the robot and the detector.

Starts gazebo.launch.py of cobraflex on worlds/traffic_objects.world (straight
road with scaled vehicles and stop signs), without its own RViz and without
the depth point cloud, which the detector does not use; then the detector with
platform:=sim and RViz with rviz/object_detection.rviz.

The robot stands still at the start of the road with the first vehicle and
the first stop sign in view of the ZED Mini; the teleoperation window drives
it along the scene:

    ros2 launch cobraflex_teleop_gui teleop_gui.launch.py max_linear:=0.2

The first start downloads the props of the world from Gazebo Fuel.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    """Build the Gazebo object-detection launch description."""
    cobraflex_share = get_package_share_directory("cobraflex")
    detection_share = get_package_share_directory("cobraflex_detection")

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(cobraflex_share, "launch", "gazebo.launch.py")
        ),
        launch_arguments={
            "world": LaunchConfiguration("world"),
            "rviz": "false",
            "depth_cloud": "false",
        }.items(),
    )
    detector = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(detection_share, "launch", "object_detection.launch.py")
        ),
        launch_arguments={
            "platform": "sim",
            "model": LaunchConfiguration("model"),
            "class_map": LaunchConfiguration("class_map"),
            "rviz": LaunchConfiguration("rviz"),
        }.items(),
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "world",
                default_value=os.path.join(cobraflex_share, "worlds", "traffic_objects.world"),
                description="Full path of the world file.",
            ),
            DeclareLaunchArgument(
                "model",
                default_value="~/models/yolo11n.onnx",
                description="Model file of the detector (.onnx on the PC).",
            ),
            DeclareLaunchArgument(
                "class_map",
                default_value="",
                description="Class map YAML; empty = config/coco_traffic.yaml.",
            ),
            DeclareLaunchArgument(
                "rviz",
                default_value="true",
                description="Open RViz with the detection layout.",
            ),
            gazebo,
            detector,
        ]
    )
