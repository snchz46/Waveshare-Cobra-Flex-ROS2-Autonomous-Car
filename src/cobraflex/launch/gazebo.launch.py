"""Launch Gazebo simulation for CobraFlex."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Build the Gazebo simulation launch description."""
    package_name = "cobraflex"
    package_share = get_package_share_directory(package_name)

    world = LaunchConfiguration("world")
    rviz = LaunchConfiguration("rviz")
    use_sim_time = LaunchConfiguration("use_sim_time")
    depth_cloud = LaunchConfiguration("depth_cloud")

    # Default world: closed maze room for the SLAM and Nav2 exercises; the
    # default spawn pose (origin) lies in its start hall. The former default,
    # obstacles.world, remains available through world:=<path>.
    world_path = os.path.join(package_share, "worlds", "maze.world")
    urdf_path = os.path.join(package_share, "urdf", "my_robot_gazebo.urdf")
    bridge_params = os.path.join(package_share, "config", "gz_bridge.yaml")
    rviz_config = os.path.join(package_share, "rviz", "bot.rviz")

    rsp = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(package_share, "launch", "rsp.launch.py")
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "urdf": urdf_path,
        }.items(),
    )

    gazebo_server = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("ros_gz_sim"),
                "launch",
                "gz_sim.launch.py",
            )
        ),
        launch_arguments={
            "gz_args": ["-r -s -v1 ", world],
            "on_exit_shutdown": "true",
        }.items(),
    )

    gazebo_client = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("ros_gz_sim"),
                "launch",
                "gz_sim.launch.py",
            )
        ),
        launch_arguments={"gz_args": "-g "}.items(),
    )

    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-topic",
            "robot_description",
            "-name",
            "cobraflex_robot",
            "-x",
            LaunchConfiguration("spawn_x"),
            "-y",
            LaunchConfiguration("spawn_y"),
            "-z",
            LaunchConfiguration("spawn_z"),
            "-Y",
            LaunchConfiguration("spawn_yaw"),
        ],
        output="screen",
    )

    ros_gz_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "--ros-args",
            "-p",
            f"config_file:={bridge_params}",
        ],
        output="screen",
    )

    # /scan with the minimum range of the RPLIDAR A2M8: returns below 0.15 m
    # become inf, as sllidar_ros2 publishes them on the hardware. The bridge
    # delivers the raw gpu_lidar scan on scan_gz (see gz_bridge.yaml).
    scan_min_range_node = Node(
        package="cobraflex",
        executable="scan_min_range_node",
        name="scan_min_range",
        output="screen",
        parameters=[{"use_sim_time": use_sim_time}],
    )

    # /camera/left/points, reprojected from the depth image instead of being
    # bridged from Gazebo. The reason (a frame-convention mismatch) is
    # documented in zed_depth_cloud.launch.py, next to the node.
    depth_cloud_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(package_share, "launch", "zed_depth_cloud.launch.py")
        ),
        condition=IfCondition(depth_cloud),
        launch_arguments={"use_sim_time": use_sim_time}.items(),
    )

    rviz_node = GroupAction(
        condition=IfCondition(rviz),
        actions=[
            Node(
                package="rviz2",
                executable="rviz2",
                arguments=["-d", rviz_config],
                output="screen",
            )
        ],
    )

    ekf_node = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        output="screen",
        parameters=[
            os.path.join(package_share, "config", "ekf_gazebo.yaml"),
            {"use_sim_time": use_sim_time},
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "world",
                default_value=world_path,
                description="Full path to the world file to load.",
            ),
            DeclareLaunchArgument(
                "rviz",
                default_value="true",
                description="Open RViz alongside Gazebo.",
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="true",
                description="Use simulation time if true.",
            ),
            # Same names as in gazebo_mesh.launch.py. object_detection_gazebo
            # of cobraflex_detection sets spawn_y to the right lane of
            # traffic_objects.world.
            DeclareLaunchArgument(
                "spawn_x",
                default_value="0.0",
                description="Robot spawn X position in Gazebo.",
            ),
            DeclareLaunchArgument(
                "spawn_y",
                default_value="0.0",
                description="Robot spawn Y position in Gazebo.",
            ),
            DeclareLaunchArgument(
                "spawn_z",
                default_value="0.2",
                description="Robot spawn Z position in Gazebo; the robot drops onto the ground.",
            ),
            DeclareLaunchArgument(
                "spawn_yaw",
                default_value="0.0",
                description="Robot spawn yaw in radians.",
            ),
            DeclareLaunchArgument(
                "depth_cloud",
                default_value="true",
                description="Reproject the ZED depth image into "
                            "/camera/left/points for RViz. Costs roughly a "
                            "fifth of a core, which this stack can afford and "
                            "gazebo_mesh.launch.py cannot.",
            ),
            rsp,
            gazebo_server,
            gazebo_client,
            ros_gz_bridge,
            scan_min_range_node,
            spawn_robot,
            ekf_node,
            depth_cloud_node,
            rviz_node,
        ]
    )
