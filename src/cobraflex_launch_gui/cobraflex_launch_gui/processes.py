"""Live ROS 2 and Gazebo processes of this user, grouped into instances.

An instance is a tree of related processes: a ros2 launch with its nodes, a
gz sim server, a node started with ros2 run. Its origin says who owns it:

- here: a launch started by this window (its Stop button applies);
- terminal: started from a shell or another program that is still alive;
- orphan: its parent exited and systemd (or init) adopted it. A gz sim
  server left behind by a stopped launch ends up here, and the next Gazebo
  then fails or spawns the robot into the old world;
- daemon: the ros2cli daemon, orphaned by design.

The classification is Qt-free and reads a process table, so that it is
testable without /proc. ProcessScanner reads /proc (Linux only);
MockProcessScanner returns a fixed table for the mock mode.
"""

from dataclasses import dataclass, field
import os
import signal
import time
from typing import Dict, Iterable, List, Optional, Set, Tuple

#: Parents that adopt orphaned processes: init, and systemd --user, which
#: desktop sessions run as a subreaper.
_ADOPTERS = {"systemd", "init"}

#: Subcommands of the ros2 CLI that are shown with their own kind.
_CLI_KINDS = {"launch": "launch", "bag": "bag", "run": "run"}

#: Sort order of the origins: what needs attention first.
ORIGIN_ORDER = {"orphan": 0, "terminal": 1, "here": 2, "daemon": 3}


@dataclass
class ProcRecord:
    """One row of the process table: what /proc says about a process."""

    pid: int
    ppid: int
    comm: str
    argv: List[str]
    pgid: int = 0
    sid: int = 0
    #: Seconds since the process started.
    age_s: float = 0.0
    #: CPU use since the previous scan, in percent of one core.
    cpu: float = 0.0


@dataclass
class Proc:
    """A classified ROS 2 or Gazebo process."""

    record: ProcRecord
    #: gazebo, launch, bag, run, cli, node, rviz or daemon.
    kind: str
    label: str

    @property
    def pid(self) -> int:
        """Return the PID of the process."""
        return self.record.pid


@dataclass
class Instance:
    """A tree of ROS 2 or Gazebo processes and who owns it."""

    root: Proc
    procs: List[Proc] = field(default_factory=list)
    #: here, terminal, orphan or daemon.
    origin: str = "terminal"
    #: uid of the launch of this window that owns the instance ("here").
    launch_uid: str = ""
    #: Name of the parent process of the root ("bash", "systemd").
    parent: str = ""

    @property
    def pids(self) -> List[int]:
        """Return the PIDs of every process of the instance."""
        return [p.pid for p in self.procs]

    @property
    def has_gazebo(self) -> bool:
        """Return whether a Gazebo process belongs to the instance."""
        return any(p.kind == "gazebo" for p in self.procs)

    @property
    def cpu(self) -> float:
        """Return the summed CPU use of the instance, in percent of one core."""
        return sum(p.record.cpu for p in self.procs)


def _base(arg: str) -> str:
    return arg.rsplit("/", 1)[-1]


def _arg_value(argv: List[str], prefix: str) -> str:
    return next((a[len(prefix):] for a in argv if a.startswith(prefix)), "")


def classify(comm: str, argv: List[str]) -> Optional[Tuple[str, str]]:
    """Return (kind, label) of a ROS 2 or Gazebo process, None for any other."""
    if not argv:
        return None
    if any("_ros2_daemon" in a for a in argv):
        return "daemon", "ROS 2 daemon"
    for i, a in enumerate(argv[:3]):
        if _base(a) == "gz" and i + 1 < len(argv) and argv[i + 1] == "sim":
            rest = argv[i + 2:]
            role = " server" if "-s" in rest else " GUI" if "-g" in rest else ""
            world = next((_base(x) for x in rest if x.endswith((".world", ".sdf"))), "")
            return "gazebo", f"gz sim{role}" + (f" · {world}" if world else "")
    if comm in ("gzserver", "gzclient"):
        return "gazebo", comm
    for i, a in enumerate(argv[:3]):
        if _base(a) == "ros2" and i + 1 < len(argv):
            sub = argv[i + 1]
            words = [w for w in argv[i + 1:i + 4] if not w.startswith("-")]
            return _CLI_KINDS.get(sub, "cli"), "ros2 " + " ".join(words)
    if comm == "rviz2" or _base(argv[0]) == "rviz2":
        return "rviz", "rviz2"
    if "--ros-args" in argv:
        name = _arg_value(argv, "__node:=")
        if not name:
            exe = argv[1] if _base(argv[0]).startswith("python") and len(argv) > 1 else argv[0]
            name = _base(exe)
        return "node", name
    return None


def build_instances(table: Dict[int, ProcRecord], own: Set[int],
                    launch_pids: Dict[int, str]) -> List[Instance]:
    """Group the ROS 2 and Gazebo processes of a table into instances.

    own holds the PIDs of this window and its ancestors, which are never
    listed. launch_pids maps the PID of each running launch of this window
    (the leader of its own session, through setsid) to the launch uid. A
    process joins the instance of its nearest classified ancestor; processes
    in between (sh -c wrappers) are skipped.
    """
    procs: Dict[int, Proc] = {}
    for pid, rec in table.items():
        if pid in own:
            continue
        kind = classify(rec.comm, rec.argv)
        if kind is not None:
            procs[pid] = Proc(rec, *kind)

    def ros_ancestor(pid: int) -> Optional[int]:
        seen = set()
        ppid = table[pid].ppid
        while ppid > 1 and ppid in table and ppid not in seen:
            if ppid in procs:
                return ppid
            seen.add(ppid)
            ppid = table[ppid].ppid
        return None

    roots: Dict[int, int] = {}

    def root_of(pid: int) -> int:
        if pid not in roots:
            up = ros_ancestor(pid)
            roots[pid] = pid if up is None else root_of(up)
        return roots[pid]

    instances: Dict[int, Instance] = {}
    for pid in sorted(procs):
        r = root_of(pid)
        inst = instances.get(r)
        if inst is None:
            inst = instances[r] = Instance(procs[r])
        inst.procs.append(procs[pid])

    for r, inst in instances.items():
        rec = table[r]
        parent = table.get(rec.ppid)
        inst.parent = parent.comm if parent is not None else ("init" if rec.ppid <= 1 else "")
        owner = launch_pids.get(r) or launch_pids.get(rec.sid) or launch_pids.get(rec.pgid)
        if owner:
            inst.origin, inst.launch_uid = "here", owner
        elif inst.root.kind == "daemon":
            inst.origin = "daemon"
        elif rec.ppid <= 1 or inst.parent in _ADOPTERS:
            inst.origin = "orphan"
        else:
            inst.origin = "terminal"
        # The root first, then its processes in PID order.
        inst.procs.sort(key=lambda p: (p.pid != r, p.pid))
    return sorted(instances.values(),
                  key=lambda i: (ORIGIN_ORDER[i.origin], -i.root.record.age_s))


def own_lineage(pid: Optional[int] = None) -> Set[int]:
    """Return a PID and its ancestors (this window and the ros2 run above it)."""
    pid = os.getpid() if pid is None else pid
    out: Set[int] = set()
    while pid > 1 and pid not in out:
        out.add(pid)
        try:
            with open(f"/proc/{pid}/stat") as fh:
                stat = fh.read()
            pid = int(stat[stat.rfind(")") + 2:].split()[1])
        except (OSError, ValueError, IndexError):
            break
    return out


def format_age(seconds: float) -> str:
    """Return an age as "42 s", "7 min" or "23 h 4 min"."""
    s = int(seconds)
    if s < 60:
        return f"{s} s"
    if s < 3600:
        return f"{s // 60} min"
    return f"{s // 3600} h {s % 3600 // 60} min"


def signal_pids(pids: Iterable[int], sig: int) -> List[int]:
    """Send a signal to each PID; return those that received it."""
    hit = []
    for pid in pids:
        try:
            os.kill(pid, sig)
            hit.append(pid)
        except OSError:
            continue
    return hit


def alive(pids: Iterable[int]) -> List[int]:
    """Return the PIDs that still exist (zombies excluded)."""
    out = []
    for pid in pids:
        try:
            with open(f"/proc/{pid}/stat") as fh:
                stat = fh.read()
            if stat[stat.rfind(")") + 2:].split()[0] != "Z":
                out.append(pid)
        except (OSError, IndexError):
            continue
    return out


class ProcessScanner:
    """Read the process table of this user from /proc."""

    is_mock = False

    def __init__(self):
        """Prepare the CPU bookkeeping; the first scan reports 0 % CPU."""
        self._uid = os.getuid()
        self._tick = os.sysconf("SC_CLK_TCK")
        self._own = own_lineage()
        self._previous: Dict[int, Tuple[int, float]] = {}

    def table(self) -> Dict[int, ProcRecord]:
        """Return the processes of this user, with age and CPU use."""
        try:
            with open("/proc/uptime") as fh:
                uptime = float(fh.read().split()[0])
            entries = list(os.scandir("/proc"))
        except OSError:
            return {}
        now = time.monotonic()
        out: Dict[int, ProcRecord] = {}
        previous, self._previous = self._previous, {}
        for entry in entries:
            if not entry.name.isdigit():
                continue
            pid = int(entry.name)
            try:
                if entry.stat().st_uid != self._uid:
                    continue
                with open(f"{entry.path}/stat") as fh:
                    stat = fh.read()
                with open(f"{entry.path}/cmdline", "rb") as fh:
                    argv = [a.decode("utf-8", "replace") for a in fh.read().split(b"\0") if a]
            except OSError:
                continue
            comm = stat[stat.find("(") + 1:stat.rfind(")")]
            f = stat[stat.rfind(")") + 2:].split()
            try:
                ppid, pgid, sid = int(f[1]), int(f[2]), int(f[3])
                ticks = int(f[11]) + int(f[12])
                age = max(0.0, uptime - int(f[19]) / self._tick)
            except (ValueError, IndexError):
                continue
            cpu = 0.0
            if pid in previous:
                last_ticks, last_t = previous[pid]
                if now > last_t:
                    cpu = 100.0 * (ticks - last_ticks) / self._tick / (now - last_t)
            self._previous[pid] = (ticks, now)
            out[pid] = ProcRecord(pid, ppid, comm, argv, pgid, sid, age, max(0.0, cpu))
        return out

    def scan(self, launch_pids: Dict[int, str]) -> List[Instance]:
        """Return the instances alive now."""
        return build_instances(self.table(), self._own, launch_pids)


class MockProcessScanner:
    """Fixed process table for the mock mode: an orphaned Gazebo and a terminal."""

    is_mock = True

    def __init__(self):
        """Seed the table with the processes that outlive the window's launches."""
        self._started = time.monotonic()
        self._killed: Set[int] = set()

    def _table(self, launch_pids: Dict[int, str]) -> Dict[int, ProcRecord]:
        up = time.monotonic() - self._started
        rows = [
            ProcRecord(1, 0, "systemd", ["/sbin/init"]),
            ProcRecord(1800, 1, "systemd", ["/usr/lib/systemd/systemd", "--user"]),
            ProcRecord(2100, 1800, "python3",
                       ["/usr/bin/python3", "/opt/ros/jazzy/bin/_ros2_daemon",
                        "--rmw-implementation", "rmw_fastrtps_cpp"], age_s=86000 + up),
            ProcRecord(4321, 1800, "ruby", ["ruby", "/usr/bin/gz", "sim", "-r", "-s",
                                            "/home/user/ros2_ws/install/cobraflex/share/"
                                            "cobraflex/worlds/maze.world"],
                       age_s=83000 + up, cpu=44.8),
            ProcRecord(5000, 1800, "gnome-terminal-", ["gnome-terminal-server"]),
            ProcRecord(5010, 5000, "bash", ["bash"]),
            ProcRecord(5020, 5010, "python3", ["/usr/bin/python3", "/opt/ros/jazzy/bin/ros2",
                                               "run", "rqt_graph", "rqt_graph"],
                       age_s=600 + up, cpu=0.4),
            ProcRecord(5021, 5020, "rqt_graph", ["/opt/ros/jazzy/lib/rqt_graph/rqt_graph",
                                                 "--ros-args"], age_s=600 + up, cpu=1.2),
        ]
        for pid, uid in launch_pids.items():
            if uid.startswith("ros2 bag/"):
                rows.append(ProcRecord(pid, 900, "python3", ["/usr/bin/python3",
                                                             "/opt/ros/jazzy/bin/ros2", "bag",
                                                             "record", "-o", uid[9:]],
                                       pid, pid, 30.0, 2.0))
                continue
            rows.append(ProcRecord(pid, 900, "python3", ["/usr/bin/python3",
                                                         "/opt/ros/jazzy/bin/ros2", "launch",
                                                         *uid.split("/", 1)], pid, pid, 30.0))
            rows.append(ProcRecord(pid + 1, pid, uid.split("/")[-1].split(".")[0],
                                   [uid, "--ros-args", "-r",
                                    f"__node:={uid.split('/')[-1].split('.')[0]}_node"],
                                   pid, pid, 30.0, 3.0))
        return {r.pid: r for r in rows if r.pid not in self._killed}

    def scan(self, launch_pids: Dict[int, str]) -> List[Instance]:
        """Return the instances of the fixed table, without those killed."""
        return build_instances(self._table(launch_pids), {900}, launch_pids)

    def kill(self, pids: Iterable[int]) -> None:
        """Remove processes from the fixed table, as if they had exited."""
        self._killed.update(pids)


def terminate(scanner, pids: List[int], sig: int = signal.SIGTERM) -> List[int]:
    """Signal processes (or drop them from a mock table); return those signalled."""
    if getattr(scanner, "is_mock", False):
        scanner.kill(pids)
        return list(pids)
    return signal_pids(pids, sig)


def still_alive(scanner, pids: List[int]) -> List[int]:
    """Return the processes of a list that have not exited."""
    if getattr(scanner, "is_mock", False):
        return []
    return alive(pids)
