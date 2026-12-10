#!/usr/bin/env python3
"""
Moving vehicles of traffic_objects.world.

The world gives car_ahead and suv_oncoming the gz-sim systems VelocityControl
(body-frame twist on /model/<name>/cmd_vel) and OdometryPublisher (world pose
on /model/<name>/odometry); config/gz_bridge_traffic.yaml bridges both. This
node drives each vehicle along its lane at constant speed from x_start to
x_end and then places it back at x_start with the set_pose service of the
world, so that the scene repeats for as long as the simulation runs. Lanes,
runs and speeds: config/traffic_objects_scenario.yaml.

A vehicle stops while the robot is in its path, i.e. while the disc of the
circumscribed radius of the robot intersects the box that extends from the
centre of the vehicle to stop_gap ahead of its front. VelocityControl imposes
the commanded velocity at every physics step: a vehicle that did not stop
would push the robot aside instead of being stopped by it. A vehicle is
placed back only when the robot is clear of its body at the start pose and of
its path from there, and every vehicle holds while the pose of the robot or
its own pose is older than pose_timeout. Vehicles do not yield to each other;
each lane carries one vehicle.

The command consists of the forward speed, ramped with max_acceleration, and
a yaw rate from a proportional law on the lateral and heading errors, which
returns a vehicle to its lane after a contact has displaced it.

VelocityControl has no timeout and keeps the last command. The node sends
zero velocities when it stops while its context is still valid; otherwise the
vehicles keep moving, and a restarted node places back every vehicle found
past the end of its run.
"""

from dataclasses import dataclass, fields
from functools import partial
import math
import subprocess
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


DRIVE = "drive"
WAIT_CLEAR = "wait_clear"
PLACING = "placing"
SETTLING = "settling"

# Parameters of each vehicle, declared as <vehicle>.<key>.
RUN_KEYS = ("lane_y", "direction", "speed", "x_start", "x_end", "half_length", "half_width")


def wrap_angle(angle):
    """Wrap an angle in rad to [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quaternion(q):
    """Return the yaw in rad of a quaternion with fields x, y, z and w."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def disc_in_box(pose, ahead_min, ahead_max, half_width, robot_xy, robot_radius):
    """
    Return True if the robot disc intersects a box attached to a vehicle.

    pose is the (x, y, yaw) of the centre of the vehicle. The box extends from
    ahead_min to ahead_max along the heading of the vehicle and half_width to
    either side of it. robot_xy is the centre of the disc.
    """
    x, y, yaw = pose
    dx = robot_xy[0] - x
    dy = robot_xy[1] - y
    ahead = math.cos(yaw) * dx + math.sin(yaw) * dy
    across = math.cos(yaw) * dy - math.sin(yaw) * dx
    nearest_ahead = min(max(ahead, ahead_min), ahead_max)
    nearest_across = min(max(across, -half_width), half_width)
    return math.hypot(ahead - nearest_ahead, across - nearest_across) < robot_radius


def lane_yaw_rate(pose, lane_y, direction, lateral_gain, heading_gain, max_yaw_rate):
    """
    Return the yaw rate in rad/s that steers a vehicle towards its lane.

    The lane is the line y = lane_y, travelled towards +x (direction 1) or -x
    (direction -1). The lateral error e is positive to the left of the lane,
    seen in the direction of travel. At speed v the linearised error dynamics
    are e'' + heading_gain e' + lateral_gain v e = 0.
    """
    heading = 0.0 if direction > 0 else math.pi
    lateral_error = direction * (pose[1] - lane_y)
    heading_error = wrap_angle(pose[2] - heading)
    yaw_rate = -heading_gain * heading_error - lateral_gain * lateral_error
    return min(max(yaw_rate, -max_yaw_rate), max_yaw_rate)


def ramp(value, target, max_step):
    """Move value towards target by at most max_step."""
    return value + min(max(target - value, -max_step), max_step)


def set_pose_request(name, x, y, z, yaw):
    """Return the gz.msgs.Pose request, in text format, for a model at a planar pose."""
    return (
        f'name: "{name}" '
        f"position {{ x: {x:.6f} y: {y:.6f} z: {z:.6f} }} "
        f"orientation {{ z: {math.sin(0.5 * yaw):.6f} w: {math.cos(0.5 * yaw):.6f} }}"
    )


@dataclass
class Settings:
    """Parameters shared by the runs of all vehicles; lengths in m, times in s."""

    robot_radius: float = 0.152
    stop_gap: float = 0.30
    lateral_gain: float = 8.0
    heading_gain: float = 2.0
    max_yaw_rate: float = 1.0
    max_acceleration: float = 0.5
    start_tolerance: float = 0.05
    settle_timeout: float = 2.0
    retry_delay: float = 2.0


class VehicleRun:
    """
    Lane, run and state of one vehicle, independent of ROS and Gazebo.

    The state is DRIVE while the vehicle travels from x_start to x_end,
    WAIT_CLEAR from the end of the run until the robot is clear of the start
    position, PLACING while a set_pose request is pending, and SETTLING until
    the odometry reports the start pose.
    """

    def __init__(self, name, lane_y, direction, speed, x_start, x_end, half_length, half_width):
        """Validate and store the run; lengths in m, speed in m/s, direction 1 or -1."""
        if direction not in (1, -1):
            raise ValueError(f"{name}: direction must be 1 (+x) or -1 (-x), not {direction}")
        if speed <= 0.0:
            raise ValueError(f"{name}: speed must be positive, not {speed}")
        if (x_end - x_start) * direction <= 0.0:
            raise ValueError(f"{name}: x_end must lie ahead of x_start in the direction of travel")
        if half_length <= 0.0 or half_width <= 0.0:
            raise ValueError(f"{name}: half_length and half_width must be positive")
        self.name = name
        self.lane_y = lane_y
        self.direction = direction
        self.speed = speed
        self.x_start = x_start
        self.x_end = x_end
        self.half_length = half_length
        self.half_width = half_width
        self.state = DRIVE
        self.speed_command = 0.0
        self.retry_time = -math.inf
        self.settle_deadline = math.inf

    def start_pose(self):
        """Return the (x, y, yaw) at which a run starts."""
        return (self.x_start, self.lane_y, 0.0 if self.direction > 0 else math.pi)

    def blocked(self, pose, robot_xy, settings):
        """
        Return True if the robot is in the path of the vehicle at pose.

        The path extends from the centre of the vehicle to stop_gap ahead of
        its front. A robot behind the vehicle does not stop it: the vehicle
        moves away from it.
        """
        return disc_in_box(pose, 0.0, self.half_length + settings.stop_gap, self.half_width,
                           robot_xy, settings.robot_radius)

    def start_occupied(self, robot_xy, settings):
        """Return True if the robot is on the start pose of the vehicle or in its path."""
        return disc_in_box(self.start_pose(), -self.half_length,
                           self.half_length + settings.stop_gap, self.half_width,
                           robot_xy, settings.robot_radius)

    def update(self, now, pose, robot_xy, settings, dt, placement=None):
        """
        Advance the run by one control period of dt seconds.

        now is the simulation time in s. pose, the (x, y, yaw) of the vehicle,
        and robot_xy, the position of the robot, are None when unknown or
        stale. placement is the result of the set_pose request completed since
        the previous call, or None. The return value is (speed, yaw_rate,
        place): the body-frame command, and whether a set_pose request for
        start_pose() is to be sent.
        """
        target = 0.0
        place = False
        if self.state == DRIVE:
            if pose is not None and robot_xy is not None:
                if self.direction * (pose[0] - self.x_end) >= 0.0:
                    self.state = WAIT_CLEAR
                elif not self.blocked(pose, robot_xy, settings):
                    target = self.speed
        elif self.state == WAIT_CLEAR:
            if robot_xy is not None and now >= self.retry_time:
                if not self.start_occupied(robot_xy, settings):
                    self.state = PLACING
                    place = True
        elif self.state == PLACING:
            if placement is True:
                self.state = SETTLING
                self.settle_deadline = now + settings.settle_timeout
            elif placement is False:
                self.state = WAIT_CLEAR
                self.retry_time = now + settings.retry_delay
        elif self.state == SETTLING:
            x0, y0, _ = self.start_pose()
            offset = math.inf if pose is None else math.hypot(pose[0] - x0, pose[1] - y0)
            if offset < settings.start_tolerance:
                self.state = DRIVE
            elif now >= self.settle_deadline:
                self.state = WAIT_CLEAR
                self.retry_time = now + settings.retry_delay

        self.speed_command = ramp(self.speed_command, target, settings.max_acceleration * dt)
        yaw_rate = 0.0
        if self.speed_command > 0.0 and pose is not None:
            yaw_rate = lane_yaw_rate(pose, self.lane_y, self.direction, settings.lateral_gain,
                                     settings.heading_gain, settings.max_yaw_rate)
        return self.speed_command, yaw_rate, place


class TrafficScenario(Node):
    """Drive the dynamic vehicles of traffic_objects.world through their runs."""

    def __init__(self):
        """Read the parameters and create the ROS interfaces."""
        super().__init__("traffic_scenario")
        # Numbers are accepted as integers or floats alike.
        number = ParameterDescriptor(dynamic_typing=True)
        self.declare_parameter("world_name", "traffic_objects")
        self.declare_parameter("vehicles", ["car_ahead", "suv_oncoming"])
        self.declare_parameter("robot_odom_topic", "/odom_truth")
        self.declare_parameter("control_rate", 20.0, number)
        self.declare_parameter("spawn_z", 0.006, number)
        self.declare_parameter("pose_timeout", 1.0, number)
        self.declare_parameter("service_timeout_ms", 3500, number)
        for field in fields(Settings):
            self.declare_parameter(field.name, field.default, number)

        self.settings = Settings(**{
            field.name: float(self.get_parameter(field.name).value) for field in fields(Settings)
        })
        self.world_name = str(self.get_parameter("world_name").value)
        self.robot_topic = str(self.get_parameter("robot_odom_topic").value)
        self.spawn_z = float(self.get_parameter("spawn_z").value)
        self.pose_timeout = float(self.get_parameter("pose_timeout").value)
        self.service_timeout_ms = int(self.get_parameter("service_timeout_ms").value)
        self.period = 1.0 / float(self.get_parameter("control_rate").value)

        self.runs = []
        for name in self.get_parameter("vehicles").value:
            values = {}
            for key in RUN_KEYS:
                self.declare_parameter(f"{name}.{key}", 0.0, number)
                values[key] = float(self.get_parameter(f"{name}.{key}").value)
            values["direction"] = int(values["direction"])
            self.runs.append(VehicleRun(name, **values))

        self.poses = {}
        self.robot = None
        self.processes = {}
        self.start_errors = set()
        self.cmd_publishers = {}
        for run in self.runs:
            self.cmd_publishers[run.name] = self.create_publisher(
                Twist, f"/model/{run.name}/cmd_vel", 10)
            self.create_subscription(
                Odometry, f"/model/{run.name}/odometry",
                partial(self._on_vehicle_odometry, run.name), 10)
        self.create_subscription(Odometry, self.robot_topic, self._on_robot_odometry, 10)
        self.timer = self.create_timer(self.period, self._tick)

        self.get_logger().info(
            f"Traffic scenario on /world/{self.world_name}: " + ", ".join(
                f"{run.name} at {run.speed:.2f} m/s in the lane y = {run.lane_y:.2f} m"
                for run in self.runs))

    def _now(self):
        """Return the time of the node clock in s (simulation time with use_sim_time)."""
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_vehicle_odometry(self, name, msg):
        """Store the planar pose of a vehicle and its time of arrival."""
        pose = msg.pose.pose
        self.poses[name] = (
            (pose.position.x, pose.position.y, yaw_from_quaternion(pose.orientation)),
            self._now(),
        )

    def _on_robot_odometry(self, msg):
        """Store the position of the robot and its time of arrival."""
        position = msg.pose.pose.position
        self.robot = ((position.x, position.y), self._now())

    def _tick(self):
        """Advance every run by one control period and publish the commands."""
        now = self._now()
        robot_xy = None
        if self.robot is not None and now - self.robot[1] <= self.pose_timeout:
            robot_xy = self.robot[0]
        missing = []
        held = []
        for run in self.runs:
            entry = self.poses.get(run.name)
            pose = None
            if entry is not None and now - entry[1] <= self.pose_timeout:
                pose = entry[0]
            else:
                missing.append(run.name)
            previous = run.state
            speed, yaw_rate, place = run.update(
                now, pose, robot_xy, self.settings, self.period, self._poll_placement(run.name))
            if run.state != previous:
                self._report(run, previous)
            if place:
                self._start_placement(run)
            if robot_xy is not None and self._held_by_robot(run, pose, robot_xy):
                held.append(run.name)
            command = Twist()
            command.linear.x = speed
            command.angular.z = yaw_rate
            self.cmd_publishers[run.name].publish(command)

        logger = self.get_logger()
        if robot_xy is None:
            logger.warning(
                f"No recent pose of the robot on {self.robot_topic}; the vehicles hold",
                throttle_duration_sec=5.0)
        if missing:
            logger.warning(
                "No recent odometry of " + ", ".join(missing) + " on /model/<name>/odometry; "
                "traffic_objects.world and the traffic bridge must be running",
                throttle_duration_sec=5.0)
        if held:
            logger.info(
                "Robot in the path or at the start position of " + ", ".join(held),
                throttle_duration_sec=5.0)

    def _held_by_robot(self, run, pose, robot_xy):
        """Return True if the robot keeps a vehicle from driving or from being placed back."""
        if run.state == DRIVE and pose is not None:
            return run.blocked(pose, robot_xy, self.settings)
        if run.state == WAIT_CLEAR:
            return run.start_occupied(robot_xy, self.settings)
        return False

    def _report(self, run, previous):
        """Log the state change of a run."""
        logger = self.get_logger()
        if run.state == WAIT_CLEAR and previous == DRIVE:
            logger.info(f"{run.name}: end of the run at x = {run.x_end:.2f} m")
        elif run.state == WAIT_CLEAR:
            logger.warning(
                f"{run.name}: not placed back; new attempt in "
                f"{self.settings.retry_delay:.1f} s")
        elif run.state == SETTLING:
            logger.info(f"{run.name}: placed back at x = {run.x_start:.2f} m")
        elif run.state == DRIVE:
            logger.info(f"{run.name}: run from x = {run.x_start:.2f} to {run.x_end:.2f} m")

    def _start_placement(self, run):
        """
        Send the set_pose request for the start pose of a run, without waiting for it.

        The gz CLI performs service discovery on every call, which takes from a
        fraction of a second to several seconds; a blocking call would suspend
        the commands of the other vehicles for that time.
        """
        x, y, yaw = run.start_pose()
        command = [
            "gz", "service",
            "-s", f"/world/{self.world_name}/set_pose",
            "--reqtype", "gz.msgs.Pose",
            "--reptype", "gz.msgs.Boolean",
            "--timeout", str(self.service_timeout_ms),
            "--req", set_pose_request(run.name, x, y, self.spawn_z, yaw),
        ]
        try:
            process = subprocess.Popen(
                command, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        except OSError as exc:
            self.get_logger().error(f"{run.name}: gz service could not be started: {exc}")
            self.start_errors.add(run.name)
            return
        self.processes[run.name] = (process, time.monotonic())

    def _poll_placement(self, name):
        """Return the result of the completed set_pose request of a vehicle, or None."""
        if name in self.start_errors:
            self.start_errors.discard(name)
            return False
        entry = self.processes.get(name)
        if entry is None:
            return None
        process, started = entry
        if process.poll() is None:
            # The CLI ends after its own timeout; the margin covers discovery.
            if time.monotonic() - started < 2.0 * self.service_timeout_ms / 1000.0:
                return None
            process.kill()
        output, errors = process.communicate()
        del self.processes[name]
        if process.returncode == 0 and "data: true" in output:
            return True
        detail = (errors or output or f"exit status {process.returncode}").strip()
        self.get_logger().warning(f"{name}: set_pose failed: {detail[:200]}")
        return False

    def stop_vehicles(self):
        """Publish a zero twist to every vehicle."""
        for publisher in self.cmd_publishers.values():
            publisher.publish(Twist())

    def end_placements(self):
        """Terminate the pending set_pose requests."""
        for process, _ in self.processes.values():
            process.kill()
            process.communicate()
        self.processes.clear()


def main(args=None):
    """Run the traffic scenario node."""
    rclpy.init(args=args)
    node = None
    try:
        node = TrafficScenario()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        # Under `ros2 launch`, Ctrl-C arrives as ExternalShutdownException
        # instead of KeyboardInterrupt; catching it gives exit status 0.
        pass
    finally:
        if node is not None:
            node.end_placements()
            # VelocityControl keeps the last command. Zero velocities can only
            # be sent while the context is still valid.
            if rclpy.ok():
                node.stop_vehicles()
            node.destroy_node()
        # After an external shutdown the context is already down; a second
        # shutdown() call raises an exception.
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
