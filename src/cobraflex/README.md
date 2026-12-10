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

### Traffic scenario in simulation

`traffic_scenario_node` moves the dynamic vehicles of `traffic_objects.world`:
`car_ahead`, ahead of the robot in the right lane, and `suv_oncoming`, in the
left lane in the opposite direction. Each vehicle carries the gz-sim systems
`VelocityControl`, which imposes the body-frame twist received on
`/model/<name>/cmd_vel`, and `OdometryPublisher`, which reports its world pose
on `/model/<name>/odometry`. The node drives each vehicle along its lane from
`x_start` to `x_end` and places it back at `x_start` with the `set_pose`
service of the world.

A vehicle stops while the robot (`/odom_truth`, a disc of radius
`robot_radius`) is in its path, from the centre of the vehicle to `stop_gap`
ahead of its front: the velocity is imposed at every physics step, so a
vehicle that did not stop would push the robot aside. A vehicle is placed
back only when the robot is clear of its body at the start pose and of the
path from there. All vehicles hold while a pose is older than
`pose_timeout`. `VelocityControl` has no timeout and keeps the last command.
The node sends zero velocities on exit only while its ROS context is still
valid; otherwise the vehicles keep moving, and a restarted node places back
every vehicle found past the end of its run.

```bash
ros2 launch cobraflex traffic_scenario.launch.py   # next to a running traffic_objects.world
```

`object_detection_gazebo.launch.py` of `cobraflex_detection` includes it
(`traffic:=false` keeps the scene static) and spawns the robot in the right
lane with `spawn_y:=-0.15` of `gazebo.launch.py`. Lanes, runs and speeds are
set in `config/traffic_objects_scenario.yaml`; `config/gz_bridge_traffic.yaml`
bridges the topics of the vehicles, separately from `gz_bridge.yaml`.

| Parameter | Description |
| --- | --- |
| `vehicles` | Model names; each has a block with `lane_y`, `direction` (`1` towards +x, `-1` towards -x), `speed`, `x_start`, `x_end`, `half_length` and `half_width` |
| `robot_odom_topic` | Ground-truth pose of the robot; default `/odom_truth` |
| `robot_radius` | Radius of the disc that represents the robot; default `0.152` m |
| `stop_gap` | Free distance kept ahead of a vehicle; default `0.30` m |
| `pose_timeout` | Age after which a pose counts as unknown and the vehicles hold; default `1.0` s |
| `max_acceleration` | Limit of the speed ramp; default `0.5` m/s² |
| `lateral_gain`, `heading_gain`, `max_yaw_rate` | Lane keeping of the vehicles; defaults `8.0`, `2.0`, `1.0` |
| `spawn_z` | Height at which `set_pose` places a vehicle, the road surface; default `0.006` m |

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
| Moving vehicles in `traffic_objects.world` | `ros2 launch cobraflex traffic_scenario.launch.py` |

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
| `traffic_scenario_node` | `cobraflex.traffic_scenario_node` |
