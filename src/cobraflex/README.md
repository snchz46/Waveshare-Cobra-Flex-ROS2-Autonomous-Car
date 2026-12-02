# cobraflex

ROS 2 integration of the CobraFlex 4WD chassis:

- JSON driver over the serial port
- Obstacle avoidance with the LiDAR
- Lane keeping with the CSI camera
- Sensor bringup, robot description and simulation

## Installation

```bash
cd ~/ros2_ws
colcon build --packages-select cobraflex
source install/setup.bash
```

Python dependencies:

```bash
sudo apt install python3-serial python3-numpy python3-opencv
```

## Nodes

### Chassis driver

Converts `/cmd_vel` into JSON commands for the CobraFlex chassis.

```bash
ros2 run cobraflex cobraflex_ros_driver
```

Parameters:

| Parameter | Description |
| --- | --- |
| `port` | Serial port, for example `/dev/ttyACM1` |
| `baud` | Baud rate; default `115200` |
| `max_linear` | Maximum linear velocity in m/s |
| `max_angular` | Maximum angular velocity in rad/s |
| `turn_threshold` | Turn threshold for the lights |
| `cmd_timeout` | Safety timer (deadman): seconds without `/cmd_vel` before the robot is stopped; default `0.5` |
| `min_angular_in_place` | Minimum angular velocity of a turn in place, in rad/s, to overcome static friction; default `0.0` (disabled). `0.2` with Nav2 and teleoperation, `0.0` when the safety cage or the RL policy drives. Launch argument of the same name in `cobraflex_bringup.launch.xml` |

The node resends the last command every 50 ms, so the firmware timeout never
expires. `cmd_timeout` is therefore the only mechanism that stops the robot if
the publishing node fails. The value `0.0` disables it and is only admissible
on a test bench.

### LiDAR avoidance

Subscribes to `/scan` and publishes `/cmd_vel` with obstacle avoidance.

```bash
ros2 run cobraflex lidar_avoidance_node
```

Parameters:

| Parameter | Description |
| --- | --- |
| `front_angle_deg` | Half-angle of the front sector in degrees |
| `side_sample_deg` | Half-angle of the side sectors |
| `front_offset_deg` | Direction of the forward axis in the scan frame; default `180.0`, since the LiDAR is mounted rotated by half a turn (`lidar_joint` with yaw = pi) |
| `safe_distance` | Minimum safety distance in metres |
| `hard_stop_distance` | Stopping distance |
| `forward_speed` | Forward linear velocity |
| `scan_timeout` | Safety timer: seconds without `/scan` before the robot is stopped; default `0.5` |

The node requires a 360-degree LiDAR: the sectors are indexed with modular
wrap-around over the ring of rays. If the scan covers less than ~360 degrees,
the node issues a warning and keeps the robot stopped.

### Lane keeping

CSI camera of the Jetson, classical histogram-based controller:

```bash
ros2 run cobraflex lane_keeper_node
```

With launch file and RViz:

```bash
ros2 launch cobraflex cobraflex_lane_keeper.launch.py
```

Gazebo version (calibrated CV estimator and pure pursuit from `cobraflex_rl`):

```bash
ros2 launch cobraflex lane_keeper_gazebo.launch.py
```

### Minimum LiDAR range in simulation

`scan_min_range_node` receives the Gazebo scan on `scan_gz` and republishes it
on `/scan` with `range_min = 0.15`; shorter readings become `inf`, as
`sllidar_ros2` publishes them with the real RPLIDAR A2M8. The `gpu_lidar`
still renders from 0.015 m so that the robot itself occludes the rear sector;
with a near clip of 0.15 m that sector would become transparent.
`gazebo.launch.py` and `gazebo_mesh.launch.py` start it.

| Parameter | Description |
| --- | --- |
| `range_min` | Minimum range in metres; default `0.15` |
| `input_topic` | Gazebo scan; default `scan_gz` |
| `output_topic` | Published scan; default `scan` |

## Launch files

| Function | Command |
| --- | --- |
| Sensors | `ros2 launch cobraflex cobraflex_sensors.launch.xml` |
| Robot description and driver | `ros2 launch cobraflex cobraflex_bringup.launch.xml` |
| Automatic mode with avoidance | `ros2 launch cobraflex cobraflex_automatic.launch.xml` |
| Gazebo simulation | `ros2 launch cobraflex gazebo.launch.py` |
| Mapping in simulation | `ros2 launch cobraflex mapping.launch.py` |
| Mapping on hardware | `ros2 launch cobraflex cobraflex_mapping.launch.py` |
| Autonomous navigation in simulation | `ros2 launch cobraflex navigation.launch.py` |

Navigation requires a saved map ([maps/README.md](maps/README.md)) and uses
`config/nav2_params.yaml`, configured with the geometry of the robot
(footprint of 0.270 x 0.188 m with the V5.1 body, circumscribed radius
0.152 m, `base_footprint`).
Alternative map or parameters:

```bash
ros2 launch cobraflex navigation.launch.py map:=/path/to/map.yaml params_file:=/path/to/params.yaml
```

Complete procedure on the real robot (power-up, bringup, applications,
shutdown): [docs/3_ROBOT_OPERATION.md](../../docs/3_ROBOT_OPERATION.md).

## Executables

Executables registered in `setup.py`; they are the only valid ones for
`ros2 run cobraflex ...`:

| Executable | Module |
| --- | --- |
| `cobraflex_ros_driver` | `cobraflex.cobraflex_ros_driver` |
| `lidar_avoidance_node` | `cobraflex.lidar_avoidance_node` |
| `lane_keeper_node` | `cobraflex.lane_keeper_node` |
| `lane_keeper_gazebo_node` | `cobraflex.lane_keeper_gazebo_node` |
| `scan_min_range_node` | `cobraflex.scan_min_range_node` |
