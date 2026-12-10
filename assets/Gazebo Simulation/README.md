# Gazebo simulation fundamentals

Overview of the elements of the Cobra Flex simulation in Gazebo Harmonic and of
the files that implement them.

| Element | Description | Implementation |
| --- | --- | --- |
| Robot description | Links, joints, inertial, collision and visual properties | [`urdf/`](../../src/cobraflex/urdf/) |
| Gazebo plugins | DiffDrive, OdometryPublisher, LiDAR, cameras, IMU | [`urdf/robot.gazebo`](../../src/cobraflex/urdf/robot.gazebo) |
| Worlds | SDF worlds with lane textures and obstacles | [`worlds/`](../../src/cobraflex/worlds/README.md) |
| ROS bridge | Gazebo ↔ ROS 2 topic mapping | [`config/gz_bridge.yaml`](../../src/cobraflex/config/gz_bridge.yaml); vehicles of `traffic_objects.world`: [`config/gz_bridge_traffic.yaml`](../../src/cobraflex/config/gz_bridge_traffic.yaml) |
| LiDAR minimum range | 0.15 m minimum range of the RPLIDAR A2M8, applied between the bridge (`scan_gz`) and `/scan` | [`cobraflex/scan_min_range_node.py`](../../src/cobraflex/cobraflex/scan_min_range_node.py) |
| Moving vehicles | Dynamic vehicles of `traffic_objects.world` (`VelocityControl`, `OdometryPublisher`), driven along their lanes and placed back with `set_pose` | [`cobraflex/traffic_scenario_node.py`](../../src/cobraflex/cobraflex/traffic_scenario_node.py), [`config/traffic_objects_scenario.yaml`](../../src/cobraflex/config/traffic_objects_scenario.yaml) |
| Spawning | Robot spawn and bridge start-up | [`launch/gazebo.launch.py`](../../src/cobraflex/launch/gazebo.launch.py), [`launch/gazebo_mesh.launch.py`](../../src/cobraflex/launch/gazebo_mesh.launch.py) |

## Procedure for model changes

1. Build or modify the URDF with correct frames and inertial properties.
2. Test the model in a minimal world (`empty.world`).
3. Add one sensor plugin at a time.
4. Verify topics, frame IDs and update rates.
5. Integrate the spawn into the launch files.

## References

- [Building a robot](https://gazebosim.org/docs/latest/building_robot/)
- [SDF worlds](https://gazebosim.org/docs/latest/sdf_worlds/)
- [Sensors](https://gazebosim.org/docs/latest/sensors/)
- [Spawn URDF](https://gazebosim.org/docs/latest/spawn_urdf/)
