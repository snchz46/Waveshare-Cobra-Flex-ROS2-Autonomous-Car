"""
Object detection in Gazebo: traffic_objects.world, the robot and the detector.

Starts gazebo.launch.py of cobraflex on worlds/traffic_objects.world (straight
road with scaled vehicles and stop signs), without its own RViz and without
the depth point cloud, which the detector does not use; then the detector with
platform:=sim and RViz with rviz/object_detection.rviz. With traffic:=true,
the default, traffic_scenario.launch.py of cobraflex moves two of the
vehicles: one ahead of the robot in its lane, moving away, and one oncoming
in the left lane.

The robot starts in the right lane at the start of the road, (0, -0.15), with
the first vehicle and the first stop sign in view of the ZED Mini; the
teleoperation window drives it along the scene:

    ros2 launch cobraflex_teleop_gui teleop_gui.launch.py max_linear:=0.2

The first start downloads the props of the world from Gazebo Fuel.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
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
            # Centre of the right lane of traffic_objects.world. At y = 0 the
            # body of the robot would reach into the path of the oncoming
            # vehicle.
            "spawn_y": "-0.15",
        }.items(),
    )
    traffic = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(cobraflex_share, "launch", "traffic_scenario.launch.py")
        ),
        condition=IfCondition(LaunchConfiguration("traffic")),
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
            DeclareLaunchArgument(
                "traffic",
                default_value="true",
                description="Move two of the vehicles (traffic_scenario.launch.py of "
                            "cobraflex); false keeps the scene static.",
            ),
            gazebo,
            traffic,
            detector,
        ]
    )
