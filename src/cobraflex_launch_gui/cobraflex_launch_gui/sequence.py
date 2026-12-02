"""Run in order: stop conflicts, kill leftovers, start requirements, then the launch.

A RunSequence executes the steps of a resolved run one after the other and
waits for each: a stopped launch until it has exited, killed processes until
they are gone (SIGKILL after KILL_GRACE_MS), a started requirement until it
is ready, that is running for SEQUENCE_MIN_READY_S with a publisher on each
of its ready_topics. Any step that fails or times out ends the sequence and
leaves what already runs untouched.

MotionHold, the timed part of Stop motion, lives here for the same reason:
both are timer-driven and tested without the window.
"""

from dataclasses import dataclass, field
import signal
import time
from typing import Callable, List, Optional

from PyQt5.QtCore import pyqtSignal, QObject, QTimer

from cobraflex_launch_gui.constants import (
    FORCE_KILL_TIMEOUT_MS,
    KILL_GRACE_MS,
    SEQUENCE_MIN_READY_S,
    SEQUENCE_POLL_MS,
    SEQUENCE_STEP_TIMEOUT_S,
    SIGKILL_TIMEOUT_MS,
    STOP_MOTION_MAX_MS,
    STOP_MOTION_MIN_MS,
    STOP_MOTION_PERIOD_MS,
)
from cobraflex_launch_gui.model import Launch
from cobraflex_launch_gui.processes import still_alive, terminate


@dataclass
class Step:
    """One step of a sequence: stop a launch, kill processes or start a launch."""

    kind: str
    launch: Optional[Launch] = None
    pids: List[int] = field(default_factory=list)
    label: str = ""
    #: start only: wait until ready before the next step.
    wait_ready: bool = True


class RunSequence(QObject):
    """Execute steps one by one; emits progress(kind, title, subtitle) and finished(ok, msg)."""

    progress = pyqtSignal(str, str, str)
    finished = pyqtSignal(bool, str)

    def __init__(self, steps: List[Step], backend, ros, scanner,
                 start: Callable[[Launch], bool], parent=None):
        """Prepare the sequence; start(launch) runs a launch and returns False if it cannot."""
        super().__init__(parent)
        self.steps = steps
        self._backend = backend
        self._ros = ros
        self._scanner = scanner
        self._start = start
        self._index = -1
        self._began = 0.0
        self._running_since: Optional[float] = None
        self._issued = False
        self._killed = False
        self._timer = QTimer(self)
        self._timer.timeout.connect(self._poll)
        self.active = False

    @property
    def target(self) -> Optional[Launch]:
        """Return the launch the sequence ends with."""
        return self.steps[-1].launch if self.steps else None

    def begin(self) -> None:
        """Start the first step."""
        self.active = True
        self._advance()

    def cancel(self, reason: str) -> None:
        """Stop waiting; launches already started keep running."""
        if self.active:
            self._end(False, reason)

    def involves(self, launch: Launch) -> bool:
        """Return whether a launch is one of the steps still to come or running."""
        return any(s.launch is launch for s in self.steps[max(self._index, 0):])

    # Steps ------------------------------------------------------------------

    def _advance(self) -> None:
        self._index += 1
        if self._index >= len(self.steps):
            self._end(True, "")
            return
        step = self.steps[self._index]
        self._began = time.monotonic()
        self._running_since = None
        self._issued = False
        self._killed = False
        n, total = self._index + 1, len(self.steps)
        if step.kind == "stop":
            self.progress.emit("stop", f"Step {n}/{total}: stopping {step.launch.name}",
                               step.label)
            if step.launch.state == "running":
                self._backend.stop(step.launch)
        elif step.kind == "kill":
            self.progress.emit("stop", f"Step {n}/{total}: killing {step.label}",
                               f"SIGTERM to {len(step.pids)} process(es)")
            terminate(self._scanner, step.pids, signal.SIGTERM)
        elif step.kind == "start" and step.wait_ready:
            topics = ", ".join(step.launch.ready_topics)
            self.progress.emit("info", f"Step {n}/{total}: starting {step.launch.name}",
                               f"waiting for {topics}" if topics else "")
        self._timer.start(SEQUENCE_POLL_MS)
        self._poll()

    def _poll(self) -> None:
        if not self.active:
            return
        step = self.steps[self._index]
        elapsed = time.monotonic() - self._began
        handler = {"stop": self._poll_stop, "kill": self._poll_kill, "start": self._poll_start}
        handler[step.kind](step, elapsed)

    def _poll_stop(self, step: Step, elapsed: float) -> None:
        if step.launch.state in ("stopped", "failed"):
            self._advance()
        elif elapsed > (FORCE_KILL_TIMEOUT_MS + SIGKILL_TIMEOUT_MS) / 1000.0 + 3.0:
            self._end(False, f"{step.launch.name} did not stop")

    def _poll_kill(self, step: Step, elapsed: float) -> None:
        left = still_alive(self._scanner, step.pids)
        if not left:
            self._advance()
        elif not self._killed and elapsed * 1000.0 >= KILL_GRACE_MS:
            self._killed = True
            terminate(self._scanner, left, signal.SIGKILL)
        elif elapsed * 1000.0 >= KILL_GRACE_MS + 3000:
            self._end(False, f"{len(left)} process(es) of {step.label} survived SIGKILL")

    def _poll_start(self, step: Step, elapsed: float) -> None:
        la = step.launch
        if not self._issued:
            if la.state == "stopping":
                return
            if la.state != "running":
                if not self._start(la):
                    self._end(False, f"{la.name} could not start")
                    return
            self._issued = True
            self._began = time.monotonic()
            return
        if la.state in ("stopped", "failed"):
            self._end(False, f"{la.name} exited" + (f": {la.last_error}" if la.last_error else ""))
            return
        if la.died:
            self._end(False, f"{la.name}: {la.died} process(es) died"
                      + (f": {la.last_error}" if la.last_error else ""))
            return
        if la.state != "running":
            return
        if not step.wait_ready:
            self._advance()
            return
        if self._running_since is None:
            self._running_since = time.monotonic()
        settled = time.monotonic() - self._running_since >= SEQUENCE_MIN_READY_S
        if settled and (not la.ready_topics or self._ros.has_publishers(la.ready_topics)):
            self._advance()
        elif elapsed > SEQUENCE_STEP_TIMEOUT_S:
            topics = ", ".join(la.ready_topics)
            self._end(False, f"{la.name} not ready after {SEQUENCE_STEP_TIMEOUT_S:.0f} s"
                      + (f" (no publisher on {topics})" if topics else ""))

    def _end(self, ok: bool, msg: str) -> None:
        self.active = False
        self._timer.stop()
        self.finished.emit(ok, msg)


class MotionHold(QObject):
    """Publish zero velocities on /cmd_vel while the stopped movers exit.

    Every STOP_MOTION_PERIOD_MS for at least STOP_MOTION_MIN_MS, then until
    none of the launches is running or stopping, and at most
    STOP_MOTION_MAX_MS. finished(publishers) lists the nodes that still
    publish on /cmd_vel at the end; failed(msg) reports a publish error.
    """

    finished = pyqtSignal(list)
    failed = pyqtSignal(str)

    def __init__(self, ros, movers: List[Launch], parent=None):
        """Prepare the hold; begin() sends the first zero command."""
        super().__init__(parent)
        self._ros = ros
        self._movers = list(movers)
        self._started = 0.0
        self._timer = QTimer(self)
        self._timer.timeout.connect(self._tick)
        self.active = False

    def begin(self) -> None:
        """Send the first zero command and start the timer."""
        self.active = True
        self._started = time.monotonic()
        self._timer.start(STOP_MOTION_PERIOD_MS)
        self._tick()

    def cancel(self) -> None:
        """Stop publishing without emitting a signal."""
        self.active = False
        self._timer.stop()

    def _tick(self) -> None:
        if not self.active:
            return
        try:
            self._ros.publish_stop()
        except Exception as exc:  # rclpy raises several types once shut down
            self.cancel()
            self.failed.emit(str(exc))
            return
        elapsed = (time.monotonic() - self._started) * 1000.0
        moving = any(la.state in ("running", "stopping") for la in self._movers)
        if elapsed >= STOP_MOTION_MAX_MS or (elapsed >= STOP_MOTION_MIN_MS and not moving):
            self.cancel()
            self.finished.emit(list(self._ros.publishers_of("/cmd_vel")))
