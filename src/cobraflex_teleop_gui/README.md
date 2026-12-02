# cobraflex_teleop_gui

Qt window for driving the CobraFlex by hand. Three modes on the same node:

- **Buttons**: 3x3 grid; the robot moves while a button is held down and stops
  when it is released.
- **Virtual joystick**: the robot follows the position of the knob and stops
  when it is released.
- **Sliders**: linear and angular velocity in SI units, held until the next
  change or until STOP is pressed.

```bash
ros2 launch cobraflex_teleop_gui teleop_gui.launch.py
```

Arguments: `cmd_vel_topic`, `max_linear`, `max_angular`, `ui_watchdog`.

## Separate package

The package is separate to keep PyQt5 out of the dependencies of `cobraflex`,
which is installed on every machine of the stack, the Jetson included. No
package of the workspace depends on it; a robot without manual driving does
not need to build it.

## Output topic

The node publishes on `/cmd_vel`: `linear.x` in m/s and `angular.z` in rad/s,
the format that `cobraflex_ros_driver` and the DiffDrive plugin read.

**`/raw_action` is not a valid target.** The safety cage chain uses another
format: the cage reads `linear.x` as throttle in [-1, 1] and `angular.z` as
normalised steering, and `vehicle_control_node` converts them back to m/s and
rad/s. A value of 0.3 on that topic means 30 % throttle, not 0.3 m/s. In
addition, the cage decides on `/state_obs` (lateral deviation from the lane),
which carries no information about manual driving.

In this mode, protection comes from the `cmd_timeout` of the driver and the
interface watchdog described below.

## Limits

The default values (0.35 m/s, 2.0 rad/s) are the planning envelope of the rest
of the stack: `max_vel_x` and `max_vel_theta` of `nav2_params.yaml`. The driver
limits to 0.53 m/s and 6.0 rad/s. With the default values, the interface offers
no velocity that the driver would clip.

The status bar shows the command **published by the node**, not the value
requested by the widget; clipping at a limit is visible there.

## Interface watchdog

A blocked Qt event loop does not stop the ROS thread. Without additional
protection, the timer would keep publishing the last velocity with the window
frozen, and the `cmd_timeout` of the driver would not trigger because commands
keep arriving.

The window therefore emits a heartbeat from its own event loop at 10 Hz. If the
node does not receive it for more than `ui_watchdog` seconds (0.5 by default),
it publishes zero velocity and logs a warning. The mechanism and the default
value match `safe_action_timeout_s` of `vehicle_control_node`.

## Single publisher

No node arbitrates `/cmd_vel`. This window must not run at the same time as the
lane keeper, Nav2 or `lidar_avoidance_node`: both would publish on the same
topic and the robot would execute the time average of the two commands. The
other controller is stopped first, or the window is pointed at another topic
with `cmd_vel_topic`.

## Origin

Adapted from `axioma_teleop_gui`
(https://github.com/MrDavidAlv/Axioma_robot, Apache-2.0). Changes from the
original:

- Limits and topic as parameters instead of constants.
- A single throttle percentage that scales each axis to its own limit, instead
  of a common value in m/s for both.
- Interface watchdog.
- Shutdown pattern of the repository (`ExternalShutdownException` and
  `if rclpy.ok()`).
- Sign of the angular slider corrected; in the original it was inverted in that
  mode only and turned the opposite way to the joystick.
