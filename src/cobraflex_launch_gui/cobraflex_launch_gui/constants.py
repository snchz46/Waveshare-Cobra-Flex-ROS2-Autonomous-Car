"""Timing values, buffer sizes and colour tables shared by the widgets."""

#: Lifetime of a toast notification, in milliseconds.
TOAST_DURATION_MS = 4200

#: Time between SIGINT and the SIGTERM sent by the window. ros2 launch escalates
#: on its own after SIGINT (SIGTERM after 5 s, SIGKILL after 5 s more); this
#: value lets that sequence run first and acts only as a backstop.
FORCE_KILL_TIMEOUT_MS = 8000

#: Time between the window's SIGTERM and SIGKILL.
SIGKILL_TIMEOUT_MS = 3000

#: When ros2 launch exits on its own (not through Stop), the processes still
#: alive in its group after this time receive SIGTERM, and SIGKILL after
#: SIGKILL_TIMEOUT_MS. ros2 launch signals only its direct children: closing
#: the Gazebo window ends gazebo.launch.py and leaves the gz sim server behind
#: its sh and ruby wrappers running.
LEFTOVER_GRACE_MS = 3000

#: QProcess.waitForStarted timeout.
PROCESS_START_TIMEOUT_MS = 3000

#: Log buffer per launch; older entries are evicted first.
LOGS_MAX_PER_LAUNCH = 2000

#: Command palette size. This and the sizes below are those of the desktop
#: density; density.py holds the touch values.
PALETTE_WIDTH = 560
PALETTE_HEIGHT = 420

#: Maximum height of the log panel pinned to the bottom of the launch list.
LOGS_PANEL_MAX_HEIGHT = 280

#: Window size. The minimum fits a 1366 x 768 lab monitor.
DEFAULT_WINDOW_WIDTH = 1240
DEFAULT_WINDOW_HEIGHT = 860
MIN_WINDOW_WIDTH = 960
MIN_WINDOW_HEIGHT = 640

#: Tick intervals, in milliseconds.
UPTIME_TICK_MS = 1000
MOCK_LOG_TICK_MS = 2200
GRAPH_REFRESH_MS = 2000
TF_REFRESH_MS = 1000

#: A dynamic transform without an update for this long is drawn as stale.
TF_STALE_S = 2.0

#: Window over which two parents of one frame count as a conflict, and over
#: which the publication rate of a transform is averaged.
TF_WINDOW_S = 5.0

#: Topics never drawn: present on every node and carry no structure.
GRAPH_ALWAYS_HIDDEN_TOPICS = frozenset({"/rosout", "/parameter_events"})

#: Topics hidden by the "infrastructure" toggle: in simulation every node
#: subscribes to /clock, and /tf has a publisher or subscriber in most nodes.
#: Both would collapse the drawing into two hubs; the TF tab covers /tf.
GRAPH_INFRASTRUCTURE_TOPICS = frozenset({"/clock", "/tf", "/tf_static"})

#: Credit of the footer (desktop) and of the end of the launch list (touch).
APP_AUTHOR = "Ing. Samuel Sanchez"
APP_AFFILIATION = "Hochschule Esslingen"
APP_LICENSE = "MIT License"

#: Filter chips (tag, label), in display order. "Other" collects launches
#: without a tag, so that no discovered launch file is ever unreachable.
FILTER_CHIPS = (
    ("Sim", "Simulation"),
    ("Hardware", "Robot"),
    ("RL", "RL / evaluation"),
    ("Lab", "Lab"),
    ("Tools", "Tools"),
    ("Other", "Other"),
)
UNTAGGED = "Other"

#: Chip labels of the touch density, whose filter bar has less room.
FILTER_CHIPS_SHORT = {"Sim": "Sim", "RL": "RL"}

#: Layers of the physical robot (layer in launches.yaml), started in this
#: order: 1 brings up the platform (model and serial driver), 2 the sensors,
#: 3 one application on top. A launch with a layer is listed under it
#: instead of under its package.
LAYERS = {1: "Bringup", 2: "Sensors", 3: "Application"}

#: Press duration that starts a launch flagged moves_robot on the touch page.
HOLD_TO_RUN_MS = 1000

#: Battery of the motors, published in volts by the serial driver (layer 1).
#: A 3S Li-ion pack: 12.6 V when full, recharged at about 10.5 V (3.5 V per
#: cell, docs/3_ROBOT_OPERATION.md). A reading older than BATTERY_STALE_S
#: hides the indicator: the robot or its driver is gone.
BATTERY_TOPIC = "/cobraflex/battery"
BATTERY_FULL_V = 12.6
BATTERY_LOW_V = 10.5
BATTERY_STALE_S = 5.0
BATTERY_REFRESH_MS = 1000

#: Stop motion: zero velocities on /cmd_vel at this period, for at least
#: STOP_MOTION_MIN_MS and until the stopped launches have exited (at most
#: STOP_MOTION_MAX_MS). The driver also stops on its own 0.5 s after the last
#: /cmd_vel (cmd_timeout).
STOP_MOTION_PERIOD_MS = 100
STOP_MOTION_MIN_MS = 1500
STOP_MOTION_MAX_MS = 10000

#: Run in order: how often a sequence checks its step, how long a launch
#: must run before it counts as ready without ready_topics, and how long a
#: step may take before the sequence gives up (the ZED wrapper takes several
#: seconds to open the camera before it creates its publishers).
SEQUENCE_POLL_MS = 500
SEQUENCE_MIN_READY_S = 2.0
SEQUENCE_STEP_TIMEOUT_S = 60.0

#: Live processes: refresh of the System tab while visible, check for
#: orphans in the background, and the time between SIGTERM and SIGKILL when
#: an instance is killed (orphaned gz sim servers often ignore SIGTERM).
PROCESS_REFRESH_MS = 2000
ORPHAN_CHECK_MS = 5000
KILL_GRACE_MS = 3000

#: Views tab: how often the windows of the display are listed while a launch
#: of this window runs or the tab is open, to dock new RViz, Gazebo and rqt
#: windows. Each scan runs xprop once, plus once per new window; a new window
#: shows on the desktop for at most this long before it is taken.
DOCK_SCAN_MS = 500

#: A window to dock is first released by the window manager: checked at this
#: period, given up after DOCK_RELEASE_TIMEOUT_S.
DOCK_RELEASE_POLL_MS = 100
DOCK_RELEASE_TIMEOUT_S = 3.0

#: A docked window that the window manager takes back (it shows in its client
#: list again) is docked again at most this many times.
DOCK_MAX_ESCAPES = 2

#: Recordings (ros2 bag record) are written below this directory.
BAG_DIR_ENV = "COBRAFLEX_BAG_DIR"
BAG_DIR_DEFAULT = "~/bags"

#: Log levels offered by the log panel filter. Their colours, and those of
#: the graph, are in theme.py.
LOG_LEVELS = ("ALL", "INFO", "WARN", "ERROR")
