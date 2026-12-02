"""Unit tests of requirements, conflicts, live instances and recording presets."""

from pathlib import Path

from cobraflex_launch_gui.deps import conflict_reason, parse_requires, plan_run
from cobraflex_launch_gui.discovery import detect_gazebo
from cobraflex_launch_gui.meta import LaunchMeta
from cobraflex_launch_gui.model import Launch
from cobraflex_launch_gui.processes import build_instances, classify, ProcRecord


def _launch(key, state="stopped", **kw):
    pkg, name = key.split("/")
    return Launch(pkg=pkg, name=name, file_path=Path(f"/x/{name}.launch.py"), state=state, **kw)


def _robot(**states):
    """Return the robot launches of launches.yaml, with the given states."""
    s = {k: states.get(k, "stopped") for k in ("bringup", "sensors", "automatic", "mapping",
                                               "lane", "driver")}
    return [
        _launch("cobraflex/cobraflex_bringup", s["bringup"]),
        _launch("cobraflex/cobraflex_sensors", s["sensors"],
                requires=[["cobraflex/cobraflex_bringup"]]),
        _launch("cobraflex/cobraflex_automatic", s["automatic"], moves_robot=True,
                requires=[["cobraflex/cobraflex_bringup"]],
                conflicts=["cobraflex/cobraflex_sensors"]),
        _launch("cobraflex/cobraflex_mapping", s["mapping"],
                requires=parse_requires(["cobraflex/cobraflex_bringup",
                                         "cobraflex/cobraflex_sensors | "
                                         "cobraflex/cobraflex_automatic"])),
        _launch("cobraflex/cobraflex_lane_keeper", s["lane"], moves_robot=True,
                requires=[["cobraflex/cobraflex_bringup"]]),
        _launch("cobraflex/cobraflex_driver", s["driver"],
                conflicts=["cobraflex/cobraflex_bringup"]),
    ]


def _names(launches):
    return [la.name for la in launches]


def test_requires_alternatives_are_parsed():
    """Entries are keys, "a | b" strings or lists; empty ones are dropped."""
    assert parse_requires(["a/x", "a/y | b/z", ["c/u", "c/v"], "", None]) == \
        [["a/x"], ["a/y", "b/z"], ["c/u", "c/v"]]


def test_plan_starts_the_layers_in_order():
    """An application on a cold robot starts layer 1, then layer 2, then itself."""
    launches = _robot()
    plan = plan_run(launches[3], launches)
    assert _names(plan.start) == ["cobraflex_bringup", "cobraflex_sensors"]
    assert not plan.stop and not plan.unavailable


def test_plan_accepts_a_running_alternative():
    """A running cobraflex_automatic includes layer 2 and satisfies the mapping."""
    launches = _robot(bringup="running", automatic="running")
    assert plan_run(launches[3], launches).clean


def test_plan_stops_declared_and_implicit_conflicts():
    """A declared conflict and two drivers of /cmd_vel are both stopped first."""
    launches = _robot(bringup="running", sensors="running", lane="running")
    plan = plan_run(launches[2], launches)
    assert [(la.name, r) for la, r in plan.stop] == [
        ("cobraflex_sensors", "declared incompatible in launches.yaml"),
        ("cobraflex_lane_keeper", "both publish /cmd_vel")]
    assert conflict_reason(launches[5], launches[0]) == "declared incompatible in launches.yaml"


def test_plan_reports_missing_requirements():
    """A requirement that no discovered launch satisfies is reported, not invented."""
    lone = _launch("p/app", requires=[["p/absent | q/absent"]])
    assert plan_run(lone, [lone]).unavailable == ["p/absent | q/absent"]


_TABLE = [
    ProcRecord(1, 0, "systemd", ["/sbin/init"]),
    ProcRecord(10, 1, "systemd", ["/usr/lib/systemd/systemd", "--user"]),
    # Orphaned Gazebo server: its sh wrapper and ros2 launch are gone.
    ProcRecord(20, 10, "ruby", ["ruby", "/usr/bin/gz", "sim", "-r", "-s", "/w/maze.world"],
               age_s=80000),
    ProcRecord(30, 10, "python3", ["python3", "/opt/ros/jazzy/bin/_ros2_daemon"]),
    # A terminal launch with a node and Gazebo behind an sh wrapper.
    ProcRecord(40, 10, "bash", ["bash"]),
    ProcRecord(41, 40, "python3", ["python3", "/opt/ros/jazzy/bin/ros2", "launch", "cobraflex",
                                   "gazebo.launch.py"]),
    ProcRecord(42, 41, "sh", ["/bin/sh", "-c", "ruby $(which gz) sim -s maze.world"]),
    ProcRecord(43, 42, "ruby", ["ruby", "/usr/bin/gz", "sim", "-s", "maze.world"]),
    ProcRecord(44, 41, "ekf_node", ["/opt/ros/jazzy/lib/robot_localization/ekf_node",
                                    "--ros-args", "-r", "__node:=ekf_filter_node"]),
    # A launch of this window (its own session through setsid) and the window.
    ProcRecord(50, 10, "python3", ["python3", "launch_gui"]),
    ProcRecord(60, 50, "python3", ["python3", "/opt/ros/jazzy/bin/ros2", "launch", "cobraflex",
                                   "cobraflex_mapping.launch.py"], pgid=60, sid=60),
    ProcRecord(61, 60, "python3", ["python3", "/w/lib/slam/async_slam_toolbox_node",
                                   "--ros-args"], pgid=60, sid=60),
    ProcRecord(70, 40, "vim", ["vim", "notes.txt"]),
]


def test_instances_group_processes_and_find_orphans():
    """Trees of ROS processes become instances; wrappers are skipped, the window is not listed."""
    table = {r.pid: r for r in _TABLE}
    instances = build_instances(table, {50}, {60: "cobraflex/cobraflex_mapping.launch.py"})
    by_root = {i.root.pid: i for i in instances}
    assert [i.origin for i in instances] == ["orphan", "terminal", "here", "daemon"]
    assert by_root[20].has_gazebo and by_root[20].parent == "systemd"
    assert by_root[41].pids == [41, 43, 44] and by_root[41].has_gazebo
    assert by_root[60].launch_uid == "cobraflex/cobraflex_mapping.launch.py"
    assert by_root[60].pids == [60, 61]


def test_process_labels():
    """Labels name the Gazebo role and world, the ros2 subcommand and the node."""
    assert classify("ruby", ["ruby", "/usr/bin/gz", "sim", "-r", "-s", "/w/maze.world"]) == \
        ("gazebo", "gz sim server · maze.world")
    assert classify("python3", ["python3", "/opt/ros/jazzy/bin/ros2", "bag", "record", "-a"]) \
        == ("bag", "ros2 bag record")
    assert classify("ekf_node", ["/x/ekf_node", "--ros-args", "-r", "__node:=ekf"]) == \
        ("node", "ekf")
    assert classify("python3", ["python3", "/w/lib/pkg/my_node", "--ros-args"]) == \
        ("node", "my_node")
    assert classify("vim", ["vim"]) is None


def test_gazebo_detection_ignores_docstrings(tmp_path: Path):
    """An include of gazebo_mesh.launch.py counts; a docstring that names it does not."""
    yes = tmp_path / "a.launch.py"
    yes.write_text('"""Starts gazebo.launch.py."""\nX = ["launch", "gazebo_mesh.launch.py"]\n')
    no = tmp_path / "b.launch.py"
    no.write_text('"""Shared by gazebo.launch.py and gazebo_mesh.launch.py."""\nX = 1\n')
    xml = tmp_path / "c.launch.xml"
    xml.write_text('<launch><include file="$(find-pkg-share p)/gz_sim.launch.py"/></launch>')
    assert detect_gazebo(yes, "py") and not detect_gazebo(no, "py")
    assert detect_gazebo(xml, "xml")


def test_recording_presets_need_topics_or_all():
    """Entries without a name, or without topics and all, are dropped."""
    meta = LaunchMeta({"recordings": [
        {"name": "Scan", "topics": ["/scan", "not_a_topic"]},
        {"name": "Every", "all": True, "topics": ["/x"]},
        {"name": "Empty"}, {"topics": ["/scan"]}, "junk"]})
    assert meta.recording_presets() == [
        {"name": "Scan", "topics": ["/scan"], "all": False, "help": ""},
        {"name": "Every", "topics": [], "all": True, "help": ""}]
