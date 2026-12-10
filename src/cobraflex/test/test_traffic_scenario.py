"""Unit test of the run logic of traffic_scenario_node, without ROS or Gazebo."""

import math
from types import SimpleNamespace

from cobraflex import traffic_scenario_node as scenario
import pytest


SETTINGS = scenario.Settings()
DT = 0.05
ROBOT_AT_SPAWN = (0.0, -0.15)


def car_ahead(**overrides):
    """Return the run of car_ahead of config/traffic_objects_scenario.yaml."""
    values = dict(name="car_ahead", lane_y=-0.15, direction=1, speed=0.10, x_start=1.3,
                  x_end=4.5, half_length=0.20, half_width=0.085)
    values.update(overrides)
    return scenario.VehicleRun(**values)


def suv_oncoming():
    """Return the run of suv_oncoming of config/traffic_objects_scenario.yaml."""
    return scenario.VehicleRun("suv_oncoming", 0.15, -1, 0.15, 4.5, -0.6, 0.23, 0.095)


def simulate(run, pose, robot_xy, duration, settle_time=0.0):
    """
    Drive a run on a unicycle model; placements take effect at once.

    Returns the number of placements, the largest lateral offset from the lane
    while driving after settle_time, and the states in order of appearance.
    """
    x, y, yaw = pose
    placements = 0
    placement = None
    largest_offset = 0.0
    states = [run.state]
    for step in range(int(duration / DT)):
        speed, yaw_rate, place = run.update(step * DT, (x, y, yaw), robot_xy, SETTINGS, DT,
                                            placement)
        placement = None
        if place:
            x, y, yaw = run.start_pose()
            placements += 1
            placement = True
        x += speed * math.cos(yaw) * DT
        y += speed * math.sin(yaw) * DT
        yaw += yaw_rate * DT
        if run.state == scenario.DRIVE and step * DT >= settle_time:
            largest_offset = max(largest_offset, abs(y - run.lane_y))
        if run.state != states[-1]:
            states.append(run.state)
    return placements, largest_offset, states


def test_robot_ahead_within_the_gap_blocks():
    run = car_ahead()
    pose = (1.3, -0.15, 0.0)
    # Front at x = 1.5, gap up to 1.8, disc of 0.152 m.
    assert run.blocked(pose, (1.94, -0.15), SETTINGS)
    assert not run.blocked(pose, (1.96, -0.15), SETTINGS)


def test_robot_behind_does_not_block_but_occupies_the_start():
    run = car_ahead()
    # Disc touching the rear of the vehicle, which lies at x = 1.1.
    assert not run.blocked(run.start_pose(), (1.0, -0.15), SETTINGS)
    assert run.start_occupied((1.0, -0.15), SETTINGS)
    assert not run.start_occupied((0.9, -0.15), SETTINGS)


def test_oncoming_vehicle_and_robot_in_the_right_lane_pass_each_other():
    run = suv_oncoming()
    pose = (0.5, 0.15, math.pi)
    assert not run.blocked(pose, ROBOT_AT_SPAWN, SETTINGS)
    # In the middle of the road the robot is in the path.
    assert run.blocked(pose, (0.0, 0.0), SETTINGS)


def test_lane_keeping_steers_towards_the_lane_in_both_directions():
    # Left of a lane travelled towards +x: turn right.
    assert scenario.lane_yaw_rate((2.0, -0.10, 0.0), -0.15, 1, 8.0, 2.0, 1.0) < 0.0
    # Travelling towards -x at larger y, i.e. right of the lane: turn left.
    assert scenario.lane_yaw_rate((2.0, 0.20, math.pi), 0.15, -1, 8.0, 2.0, 1.0) > 0.0
    # On the lane with its heading (-pi and pi are the same heading).
    assert scenario.lane_yaw_rate((2.0, 0.15, -math.pi), 0.15, -1, 8.0, 2.0, 1.0) == (
        pytest.approx(0.0))
    assert scenario.lane_yaw_rate((2.0, 1.0, 0.0), -0.15, 1, 8.0, 2.0, 1.0) == -1.0


def test_ramp_limits_the_step():
    assert scenario.ramp(0.0, 0.10, 0.025) == pytest.approx(0.025)
    assert scenario.ramp(0.09, 0.10, 0.025) == pytest.approx(0.10)
    assert scenario.ramp(0.10, 0.0, 0.025) == pytest.approx(0.075)


def test_yaw_from_quaternion():
    q = SimpleNamespace(x=0.0, y=0.0, z=math.sin(1.0), w=math.cos(1.0))
    assert scenario.yaw_from_quaternion(q) == pytest.approx(2.0)


def test_set_pose_request_of_a_vehicle_facing_minus_x():
    request = scenario.set_pose_request("suv_oncoming", 4.5, 0.15, 0.006, math.pi)
    assert request.startswith('name: "suv_oncoming" ')
    assert "position { x: 4.500000 y: 0.150000 z: 0.006000 }" in request
    assert "orientation { z: 1.000000 w: 0.000000 }" in request


@pytest.mark.parametrize(
    "overrides", [{"direction": 0}, {"speed": 0.0}, {"x_end": 1.0}, {"half_width": 0.0}])
def test_invalid_runs_are_rejected(overrides):
    with pytest.raises(ValueError):
        car_ahead(**overrides)


def test_vehicle_holds_without_the_pose_of_the_robot():
    run = car_ahead()
    assert run.update(0.0, (1.3, -0.15, 0.0), None, SETTINGS, DT) == (0.0, 0.0, False)
    assert run.state == scenario.DRIVE


def test_speed_ramps_down_when_the_robot_enters_the_path():
    run = car_ahead()
    pose = (1.3, -0.15, 0.0)
    for _ in range(10):
        speed, _, _ = run.update(0.0, pose, ROBOT_AT_SPAWN, SETTINGS, DT)
    assert speed == pytest.approx(0.10)
    speed, _, _ = run.update(0.0, pose, (1.8, -0.15), SETTINGS, DT)
    assert speed == pytest.approx(0.075)


def test_end_of_run_placement_and_new_run():
    run = car_ahead()
    _, _, place = run.update(10.0, (4.5, -0.15, 0.0), ROBOT_AT_SPAWN, SETTINGS, DT)
    assert run.state == scenario.WAIT_CLEAR and not place
    _, _, place = run.update(10.05, (4.52, -0.15, 0.0), ROBOT_AT_SPAWN, SETTINGS, DT)
    assert run.state == scenario.PLACING and place
    run.update(10.1, (4.53, -0.15, 0.0), ROBOT_AT_SPAWN, SETTINGS, DT)
    assert run.state == scenario.PLACING
    # Request completed; the odometry still reports the old pose.
    run.update(10.4, (4.53, -0.15, 0.0), ROBOT_AT_SPAWN, SETTINGS, DT, placement=True)
    run.update(10.45, (4.53, -0.15, 0.0), ROBOT_AT_SPAWN, SETTINGS, DT)
    assert run.state == scenario.SETTLING
    run.update(10.5, (1.3, -0.15, 0.0), ROBOT_AT_SPAWN, SETTINGS, DT)
    assert run.state == scenario.DRIVE


def test_placement_waits_while_the_robot_occupies_the_start():
    run = car_ahead()
    run.update(10.0, (4.5, -0.15, 0.0), (1.2, -0.15), SETTINGS, DT)
    _, _, place = run.update(10.05, (4.5, -0.15, 0.0), (1.2, -0.15), SETTINGS, DT)
    assert run.state == scenario.WAIT_CLEAR and not place
    _, _, place = run.update(10.1, (4.5, -0.15, 0.0), ROBOT_AT_SPAWN, SETTINGS, DT)
    assert run.state == scenario.PLACING and place


def test_failed_or_ineffective_placement_is_repeated_after_the_delay():
    run = car_ahead()
    pose = (4.5, -0.15, 0.0)
    run.update(10.0, pose, ROBOT_AT_SPAWN, SETTINGS, DT)
    run.update(10.05, pose, ROBOT_AT_SPAWN, SETTINGS, DT)
    run.update(10.1, pose, ROBOT_AT_SPAWN, SETTINGS, DT, placement=False)
    assert run.state == scenario.WAIT_CLEAR
    assert not run.update(11.0, pose, ROBOT_AT_SPAWN, SETTINGS, DT)[2]
    assert run.update(12.2, pose, ROBOT_AT_SPAWN, SETTINGS, DT)[2]
    # Placement reported, but the odometry never shows the start pose.
    run.update(12.3, pose, ROBOT_AT_SPAWN, SETTINGS, DT, placement=True)
    assert run.state == scenario.SETTLING
    run.update(14.4, pose, ROBOT_AT_SPAWN, SETTINGS, DT)
    assert run.state == scenario.WAIT_CLEAR


def test_oncoming_vehicle_stops_for_a_robot_in_the_middle_of_the_road():
    run = suv_oncoming()
    pose = (0.6, 0.15, math.pi)
    for _ in range(10):
        speed, _, _ = run.update(0.0, pose, (0.0, 0.0), SETTINGS, DT)
    assert speed == 0.0
    for _ in range(10):
        speed, _, _ = run.update(0.0, pose, ROBOT_AT_SPAWN, SETTINGS, DT)
    assert speed == pytest.approx(0.15)


def test_closed_loop_runs_return_to_the_lane_and_repeat():
    # Start 5 cm left of the lane and turned by 0.1 rad, as after a contact.
    start = (1.3, -0.10, 0.1)
    _, largest_offset, _ = simulate(car_ahead(), start, ROBOT_AT_SPAWN, 120.0)
    assert largest_offset < 0.07
    placements, settled_offset, states = simulate(car_ahead(), start, ROBOT_AT_SPAWN, 120.0,
                                                  settle_time=10.0)
    assert settled_offset < 0.002
    # 3.2 m at 0.10 m/s: a run takes about 32 s.
    assert placements == 3
    assert states[:5] == [scenario.DRIVE, scenario.WAIT_CLEAR, scenario.PLACING,
                          scenario.SETTLING, scenario.DRIVE]


def test_closed_loop_oncoming_vehicle_passes_the_robot_at_its_spawn_pose():
    placements, largest_offset, _ = simulate(suv_oncoming(), (2.2, 0.15, math.pi),
                                             ROBOT_AT_SPAWN, 25.0)
    # 2.8 m at 0.15 m/s: the first run ends after about 19 s.
    assert placements == 1
    assert largest_offset < 1e-6
