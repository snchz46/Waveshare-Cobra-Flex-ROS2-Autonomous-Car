"""
Moving vehicles of traffic_objects.world: bridge and scenario node.

Starts a parameter_bridge for the topics of the vehicles
(config/gz_bridge_traffic.yaml) and traffic_scenario_node with
config/traffic_objects_scenario.yaml. A simulation of traffic_objects.world
must be running; object_detection_gazebo.launch.py of cobraflex_detection
includes this file. Next to gazebo.launch.py, with the robot in the right
lane:

    ros2 launch cobraflex gazebo.launch.py spawn_y:=-0.15 world:=<path of the world>
    ros2 launch cobraflex traffic_scenario.launch.py

The path of the world is <prefix>/share/cobraflex/worlds/traffic_objects.world,
with <prefix> as printed by `ros2 pkg prefix cobraflex`.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Build the traffic scenario launch description."""
    package_share = get_package_share_directory("cobraflex")
    bridge_params = os.path.join(package_share, "config", "gz_bridge_traffic.yaml")
    scenario_params = os.path.join(package_share, "config", "traffic_objects_scenario.yaml")
    use_sim_time = LaunchConfiguration("use_sim_time")

    # Second bridge with its own node name: the bridge of gazebo.launch.py
    # keeps the default one.
    traffic_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="traffic_bridge",
        arguments=[
            "--ros-args",
            "-p",
            f"config_file:={bridge_params}",
        ],
        output="screen",
    )

    scenario_node = Node(
        package="cobraflex",
        executable="traffic_scenario_node",
        name="traffic_scenario",
        output="screen",
        parameters=[LaunchConfiguration("scenario"), {"use_sim_time": use_sim_time}],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "scenario",
                default_value=scenario_params,
                description="Parameter file with the lanes, runs and speeds of the vehicles.",
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="true",
                description="Use simulation time if true.",
            ),
            traffic_bridge,
            scenario_node,
        ]
    )
