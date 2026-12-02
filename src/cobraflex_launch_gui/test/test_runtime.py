"""Timer-driven behaviour: run in order, Stop motion and leftovers of a launch.

The tests run a Qt event loop with shortened timings. The leftover test
starts real processes and needs Linux with setsid.
"""

import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time

from PyQt5.QtCore import QTimer
from PyQt5.QtWidgets import QApplication
import pytest

from cobraflex_launch_gui import backend as backend_mod
from cobraflex_launch_gui import sequence as sequence_mod
from cobraflex_launch_gui.model import Launch
from cobraflex_launch_gui.processes import alive
from cobraflex_launch_gui.sequence import MotionHold, RunSequence, Step


@pytest.fixture(scope="module")
def qapp():
    # Without a display (colcon test over SSH, CI): the tests draw nothing.
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    return QApplication.instance() or QApplication([])


@pytest.fixture
def fast(monkeypatch):
    """Shorten the timings of the sequence and of Stop motion."""
    for name, value in (("SEQUENCE_POLL_MS", 10), ("SEQUENCE_MIN_READY_S", 0.05),
                        ("SEQUENCE_STEP_TIMEOUT_S", 5.0), ("KILL_GRACE_MS", 150),
                        ("STOP_MOTION_PERIOD_MS", 10), ("STOP_MOTION_MIN_MS", 60),
                        ("STOP_MOTION_MAX_MS", 400)):
        monkeypatch.setattr(sequence_mod, name, value)


def _wait(app, predicate, timeout_s: float) -> bool:
    end = time.monotonic() + timeout_s
    while time.monotonic() < end:
        app.processEvents()
        if predicate():
            return True
        time.sleep(0.005)
    return predicate()


def _launch(name, state="stopped", **kw):
    return Launch(pkg="cobraflex", name=name, file_path=Path(f"/x/{name}.launch.py"),
                  state=state, **kw)


class _Ros:
    def __init__(self, ready=True, publishers=(), fail=False):
        self.ready = ready
        self.publishers = list(publishers)
        self.fail = fail
        self.sent = 0

    def has_publishers(self, topics):
        return self.ready

    def publishers_of(self, topic):
        return self.publishers

    def publish_stop(self):
        if self.fail:
            raise RuntimeError("context is shut down")
        self.sent += 1


class _Backend:
    """Stops a launch 50 ms after stop(), as a launch that exits quickly."""

    def __init__(self):
        self.stopped = []

    def stop(self, launch):
        launch.state = "stopping"
        self.stopped.append(launch.name)
        QTimer.singleShot(50, lambda: setattr(launch, "state", "stopped"))


class _Run:
    """Collects finished(ok, msg) and the order of the started launches."""

    def __init__(self, steps, ros, backend=None, start=None):
        self.started = []
        self.result = None
        self.seq = RunSequence(steps, backend or _Backend(), ros, None, start or self._start)
        self.seq.finished.connect(lambda ok, msg: setattr(self, "result", (ok, msg)))

    def _start(self, launch):
        launch.state = "running"
        self.started.append(launch.name)
        return True


# --- RunSequence ------------------------------------------------------------


def test_sequence_waits_for_ready_topics_before_the_next_step(qapp, fast):
    ros = _Ros(ready=False)
    bringup = _launch("bringup", ready_topics=["/cobraflex/battery"])
    sensors = _launch("sensors")
    mapping = _launch("mapping")
    run = _Run([Step("start", bringup), Step("start", sensors),
                Step("start", mapping, wait_ready=False)], ros)
    run.seq.begin()
    _wait(qapp, lambda: False, 0.3)
    assert run.started == ["bringup"] and run.result is None
    ros.ready = True
    assert _wait(qapp, lambda: run.result is not None, 3.0)
    assert run.result == (True, "")
    assert run.started == ["bringup", "sensors", "mapping"]


def test_sequence_ends_when_a_requirement_exits(qapp, fast):
    bringup = _launch("bringup")
    mapping = _launch("mapping")

    def start(launch):
        launch.state, launch.last_error = "running", None
        QTimer.singleShot(20, lambda: setattr(launch, "state", "failed"))
        return True

    run = _Run([Step("start", bringup), Step("start", mapping, wait_ready=False)],
               _Ros(), start=start)
    run.seq.begin()
    assert _wait(qapp, lambda: run.result is not None, 3.0)
    ok, msg = run.result
    assert not ok and "bringup exited" in msg
    assert mapping.state == "stopped"


def test_sequence_gives_up_without_publishers(qapp, fast, monkeypatch):
    monkeypatch.setattr(sequence_mod, "SEQUENCE_STEP_TIMEOUT_S", 0.3)
    sensors = _launch("sensors", ready_topics=["/scan"])
    mapping = _launch("mapping")
    run = _Run([Step("start", sensors), Step("start", mapping, wait_ready=False)],
               _Ros(ready=False))
    run.seq.begin()
    assert _wait(qapp, lambda: run.result is not None, 3.0)
    ok, msg = run.result
    assert not ok and "no publisher on /scan" in msg
    assert run.started == ["sensors"]


def test_sequence_stops_a_conflict_before_starting(qapp, fast):
    backend = _Backend()
    sensors = _launch("sensors", state="running")
    automatic = _launch("automatic")
    run = _Run([Step("stop", sensors, label="declared incompatible"),
                Step("start", automatic, wait_ready=False)], _Ros(), backend=backend)
    run.seq.begin()
    assert backend.stopped == ["sensors"] and run.started == []
    assert _wait(qapp, lambda: run.result is not None, 3.0)
    assert run.result == (True, "") and sensors.state == "stopped"
    assert run.started == ["automatic"]


def test_sequence_cancel_keeps_started_launches(qapp, fast):
    bringup = _launch("bringup", ready_topics=["/cobraflex/battery"])
    mapping = _launch("mapping")
    run = _Run([Step("start", bringup), Step("start", mapping, wait_ready=False)],
               _Ros(ready=False))
    run.seq.begin()
    assert run.seq.involves(mapping)
    run.seq.cancel("Stop all")
    assert run.result == (False, "Stop all")
    assert bringup.state == "running" and mapping.state == "stopped"


@pytest.mark.skipif(not sys.platform.startswith("linux"), reason="needs /proc")
def test_sequence_kills_a_process_that_ignores_sigterm(qapp, fast):
    code = ("import signal, sys, time; signal.signal(signal.SIGTERM, signal.SIG_IGN); "
            "print('ready', flush=True); time.sleep(30)")
    proc = subprocess.Popen([sys.executable, "-c", code], stdout=subprocess.PIPE, text=True)
    try:
        assert proc.stdout.readline().strip() == "ready"
        target = _launch("gazebo")
        run = _Run([Step("kill", pids=[proc.pid], label="gz sim server"),
                    Step("start", target, wait_ready=False)], _Ros())
        run.seq.begin()
        assert _wait(qapp, lambda: run.result is not None, 3.0)
        assert run.result == (True, "")
        assert proc.wait(timeout=1) == -signal.SIGKILL
        assert run.started == ["gazebo"]
    finally:
        proc.kill()
        proc.wait()


# --- MotionHold -------------------------------------------------------------


class _Hold:
    def __init__(self, ros, movers):
        self.publishers = None
        self.error = None
        self.hold = MotionHold(ros, movers)
        self.hold.finished.connect(lambda p: setattr(self, "publishers", p))
        self.hold.failed.connect(lambda m: setattr(self, "error", m))


def test_motion_hold_publishes_until_the_movers_have_exited(qapp, fast):
    ros = _Ros(publishers=["/teleop_gui"])
    lane = _launch("lane_keeper", state="stopping", moves_robot=True)
    h = _Hold(ros, [lane])
    began = time.monotonic()
    h.hold.begin()
    assert ros.sent == 1
    QTimer.singleShot(150, lambda: setattr(lane, "state", "stopped"))
    assert _wait(qapp, lambda: h.publishers is not None, 2.0)
    elapsed = time.monotonic() - began
    assert 0.15 <= elapsed < 0.4
    assert ros.sent >= 5
    assert h.publishers == ["/teleop_gui"] and h.error is None


def test_motion_hold_lasts_the_minimum_without_movers(qapp, fast):
    ros = _Ros()
    h = _Hold(ros, [])
    began = time.monotonic()
    h.hold.begin()
    assert _wait(qapp, lambda: h.publishers is not None, 2.0)
    assert time.monotonic() - began >= 0.06
    assert h.publishers == []


def test_motion_hold_ends_at_the_maximum(qapp, fast):
    ros = _Ros()
    stuck = _launch("automatic", state="stopping", moves_robot=True)
    h = _Hold(ros, [stuck])
    began = time.monotonic()
    h.hold.begin()
    assert _wait(qapp, lambda: h.publishers is not None, 2.0)
    assert time.monotonic() - began >= 0.4


def test_motion_hold_reports_a_publish_error_once(qapp, fast):
    h = _Hold(_Ros(fail=True), [])
    h.hold.begin()
    _wait(qapp, lambda: False, 0.1)
    assert h.error == "context is shut down"
    assert h.publishers is None and not h.hold.active


# --- Leftovers of a launch that exits on its own ----------------------------


@pytest.mark.skipif(not sys.platform.startswith("linux") or not shutil.which("setsid"),
                    reason="needs Linux and setsid")
def test_leftovers_of_a_launch_that_exits_on_its_own_are_terminated(qapp, tmp_path,
                                                                    monkeypatch):
    monkeypatch.setattr(backend_mod, "LEFTOVER_GRACE_MS", 100)
    pidfile = tmp_path / "pid"
    # sh exits at once and leaves sleep in its process group, as ros2 launch
    # leaves the gz sim server behind its wrappers when Gazebo is closed.
    launch = Launch(pkg="test", name="leftover", file_path=tmp_path / "leftover",
                    argv=["sh", "-c", f"sleep 30 & echo $! > {pidfile}"])
    be = backend_mod.RosBackend()
    be.run(launch)
    assert launch.state == "running"
    assert _wait(qapp, lambda: launch.state != "running" and pidfile.exists(), 5.0)
    pid = int(pidfile.read_text())
    try:
        assert alive([pid])
        assert _wait(qapp, lambda: not alive([pid]), 5.0)
        assert any("SIGTERM sent" in e.msg for e in launch.logs)
    finally:
        try:
            os.kill(pid, signal.SIGKILL)
        except OSError:
            pass
