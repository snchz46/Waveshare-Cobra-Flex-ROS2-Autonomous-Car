"""Main window: environment strip, header, and the Launches, ROS Graph, TF and System tabs."""

import os
from pathlib import Path
import re
import signal
import socket
import time
from typing import Dict, List, Optional, Set, Tuple

from PyQt5.QtCore import QEvent, Qt, QTimer
from PyQt5.QtGui import QGuiApplication, QKeySequence
from PyQt5.QtWidgets import (
    QFrame,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMainWindow,
    QMessageBox,
    QPushButton,
    QScrollArea,
    QShortcut,
    QStackedWidget,
    QVBoxLayout,
    QWidget,
)

from cobraflex_launch_gui.backend import Backend
from cobraflex_launch_gui.constants import (
    BAG_DIR_DEFAULT,
    BAG_DIR_ENV,
    BATTERY_REFRESH_MS,
    DOCK_SCAN_MS,
    FILTER_CHIPS,
    KILL_GRACE_MS,
    ORPHAN_CHECK_MS,
    PROCESS_REFRESH_MS,
    UPTIME_TICK_MS,
)
from cobraflex_launch_gui.density import current as active_density, margins, px, size
from cobraflex_launch_gui.deps import plan_run
from cobraflex_launch_gui.dock import candidates, WindowFinder, Xcb, XWindow
from cobraflex_launch_gui.graph_view import RosGraphPage, TfTreePage
from cobraflex_launch_gui.icons import pixmap
from cobraflex_launch_gui.meta import credit_lines, load_meta
from cobraflex_launch_gui.model import Launch, list_sections, LogEntry, missing_required
from cobraflex_launch_gui.processes import (
    alive,
    format_age,
    Instance,
    MockProcessScanner,
    ProcessScanner,
    still_alive,
    terminate,
)
from cobraflex_launch_gui.sequence import MotionHold, RunSequence, Step
from cobraflex_launch_gui.state import UserState
from cobraflex_launch_gui.system_page import BatteryPill, SystemPage
from cobraflex_launch_gui.theme import PALETTE
from cobraflex_launch_gui.touch_page import TouchLaunchesPage
from cobraflex_launch_gui.views_page import ViewsPage
from cobraflex_launch_gui.widgets import (
    CommandPalette,
    enable_kinetic_scroll,
    LaunchCard,
    LogsPanel,
    make_running_mark,
    restyle,
    SectionHeader,
    set_icon,
    set_letter_spacing,
    Toast,
)

_DOMAIN_RULE = "Lab rule: each robot and its PC use their own ROS_DOMAIN_ID (1-N), never 0."


class LaunchGui(QMainWindow):
    """Launch manager window."""

    def __init__(self, backend: Backend, launches: List[Launch], ros, state: UserState,
                 workspaces: List[str], scanner=None,
                 recording_presets: Optional[List[dict]] = None):
        """Build the window around a backend, the discovered launches and a ROS interface.

        scanner lists the live processes (ProcessScanner, or the mock table
        when ros is the mock); recording_presets are the topic sets of the
        recorder, read from launches.yaml when omitted.
        """
        super().__init__()
        self.setWindowTitle("CobraFlex · Launch Manager")
        self._density = active_density()
        self.setMinimumSize(*self._density.minimum_size)
        self.resize(*self._density.window_size)

        self.backend = backend
        self.backend.on_state_changed = self._on_backend_state
        self.backend.on_log_line = self._on_backend_log
        self.launches = launches
        self.state = state
        self._workspaces = workspaces
        self.query = ""
        self.active_chips: Set[str] = {tag for tag, _l in FILTER_CHIPS}
        self.selected_id = launches[0].uid if launches else ""
        self.card_widgets: Dict[str, LaunchCard] = {}
        self._toasts: List[Toast] = []
        self._palette: Optional[CommandPalette] = None
        self._previous_state: Dict[str, str] = {la.uid: la.state for la in launches}
        self._force_close = False
        self._ros = ros
        if scanner is None:
            real = not getattr(ros, "is_mock", True) and Path("/proc/self/stat").exists()
            scanner = ProcessScanner() if real else MockProcessScanner()
        self.scanner = scanner
        self.instances: List[Instance] = []
        #: Recordings of this session: pseudo-launches that run ros2 bag record.
        self.recordings: List[Launch] = []
        self.sequence: Optional[RunSequence] = None
        self._motion_hold: Optional[MotionHold] = None
        if recording_presets is None:
            recording_presets = load_meta().recording_presets()
        self._bag_dir = Path(os.environ.get(BAG_DIR_ENV) or BAG_DIR_DEFAULT).expanduser()

        root = QWidget()
        root.setObjectName("root")
        self.setCentralWidget(root)
        outer = QVBoxLayout(root)
        outer.setContentsMargins(0, 0, 0, 0)
        outer.setSpacing(0)
        # The touch screen has 600 px of height: the environment strip and the
        # header give way, and the tab bar carries their status widgets.
        if not self._density.touch:
            outer.addWidget(self._build_env_strip())
            outer.addWidget(self._build_header())
        outer.addWidget(self._build_tab_bar())
        if self._density.touch:
            outer.addWidget(self._build_alert_strip())

        if self._density.touch:
            launches_page = self._build_touch_page()
        else:
            launches_page = QWidget()
            launches_page.setObjectName("root")
            lp = QVBoxLayout(launches_page)
            lp.setContentsMargins(0, 0, 0, 0)
            lp.setSpacing(0)
            lp.addWidget(self._build_filter())
            lp.addWidget(self._build_list(), 1)
            self.logs_panel = LogsPanel()
            self.logs_panel.clear_requested.connect(self._clear_logs)
            lp.addWidget(self.logs_panel)

        self.graph_page = RosGraphPage(ros, lambda: self.launches)
        self.tf_page = TfTreePage(ros)
        self.system_page = SystemPage(recording_presets, self._bag_dir, self._launch_title)
        self.system_page.record_requested.connect(self._on_record)
        self.system_page.stop_requested.connect(self._on_stop_any)
        self.system_page.kill_requested.connect(self._on_kill_instances)
        # Docking of RViz, Gazebo and rqt windows: real runs on X11 only.
        if isinstance(self.scanner, ProcessScanner):
            unavailable = WindowFinder.unavailable_reason(QGuiApplication.platformName())
        else:
            unavailable = "No window is docked in mock mode: the mock runs start no process."
        self._window_finder: Optional[WindowFinder] = None
        xcb: Optional[Xcb] = None
        if not unavailable:
            try:
                xcb = Xcb()
                self._window_finder = WindowFinder()
            except OSError as exc:
                unavailable = f"Docking is not available: {exc}"
        #: Windows not docked again on their own: undocked by the user, or
        #: refused by the window manager.
        self._undocked: Set[int] = set()
        self._dock_ticks = 0
        self.views_page = ViewsPage(
            unavailable, self._launch_name, state.auto_dock,
            xcb=xcb,
            released=self._window_finder.withdrawn if self._window_finder else None)
        self.views_page.dock_requested.connect(self._on_dock_request)
        self.views_page.undocked.connect(self._undocked.add)
        self.views_page.auto_dock_changed.connect(state.set_auto_dock)
        self.views_page.dock_preference.connect(state.set_dock_choice)
        self.views_page.docked_window.connect(self._on_window_docked)
        self.views_page.dock_failed.connect(self._on_dock_failed)
        self.stack = QStackedWidget()
        for page in (launches_page, self.graph_page, self.tf_page, self.system_page,
                     self.views_page):
            self.stack.addWidget(page)
        outer.addWidget(self.stack, 1)
        # On the touch screen the credit ends the launch list instead: a
        # footer bar would take height from the 600 px of the screen.
        if not self._density.touch:
            outer.addWidget(self._build_footer())

        self._rebuild_list()
        self._refresh_logs_subject()

        self.uptime_timer = QTimer(self)
        self.uptime_timer.timeout.connect(self._tick_uptime)
        self.uptime_timer.start(UPTIME_TICK_MS)
        self.battery_timer = QTimer(self)
        self.battery_timer.timeout.connect(self._refresh_battery)
        self.battery_timer.start(BATTERY_REFRESH_MS)
        self._refresh_battery()
        # Live processes: a slow background check feeds the orphan badge; the
        # System tab speeds it up while it is visible.
        self.process_timer = QTimer(self)
        self.process_timer.timeout.connect(self._scan_processes)
        self.process_timer.start(ORPHAN_CHECK_MS)
        self._scan_processes()
        self.dock_timer = QTimer(self)
        self.dock_timer.timeout.connect(self._scan_windows)
        if self._window_finder is not None:
            self.dock_timer.start(DOCK_SCAN_MS)
        self._install_shortcuts()

    # Lifecycle --------------------------------------------------------------

    def force_close(self) -> None:
        """Close without asking, stopping every launch (SIGINT, SIGTERM)."""
        self._force_close = True
        self.close()

    def closeEvent(self, event) -> None:  # noqa: N802 - Qt API
        """Ask before closing over running launches, then stop them all."""
        active = [la for la in self.launches + self.recordings
                  if la.state in ("running", "stopping")]
        if active and not self._force_close:
            names = "\n".join(f"  {la.pkg} / {la.name}" for la in active)
            answer = QMessageBox.question(
                self, "Running launches",
                f"{len(active)} launch(es) still running:\n{names}\n\nStop them and quit?",
                QMessageBox.Yes | QMessageBox.Cancel, QMessageBox.Cancel)
            if answer != QMessageBox.Yes:
                event.ignore()
                return
        self.graph_page.set_active(False)
        self.tf_page.set_active(False)
        self.process_timer.stop()
        self.dock_timer.stop()
        if self.sequence is not None:
            self.sequence.cancel("window closed")
        self.backend.shutdown()
        # Windows that outlive the launches (started from a terminal) would
        # be destroyed together with this window.
        self.views_page.undock_all()
        super().closeEvent(event)

    def resizeEvent(self, event) -> None:  # noqa: N802 - Qt API
        """Keep the toasts in the bottom right corner."""
        super().resizeEvent(event)
        self._layout_toasts()

    def changeEvent(self, event) -> None:  # noqa: N802 - Qt API
        """Show the Quit button while the window is full screen, without a title bar."""
        super().changeEvent(event)
        quit_btn = getattr(self, "quit_btn", None)
        if event.type() == QEvent.WindowStateChange and quit_btn is not None:
            quit_btn.setVisible(self.isFullScreen())

    def _toggle_fullscreen(self) -> None:
        if self.isFullScreen():
            self.showNormal()
        else:
            self.showFullScreen()

    # Environment strip and header ------------------------------------------

    def _build_env_strip(self) -> QWidget:
        f = QFrame()
        f.setObjectName("envStrip")
        h = QHBoxLayout(f)
        h.setContentsMargins(*margins(24, 4, 24, 4))
        h.setSpacing(px(8))
        domain = os.environ.get("ROS_DOMAIN_ID", "")
        entries = [
            ("ROS_DISTRO", os.environ.get("ROS_DISTRO", "not sourced"), None),
            ("ROS_DOMAIN_ID", domain or "0 (unset)",
             None if domain not in ("", "0") else _DOMAIN_RULE),
            ("RMW", os.environ.get("RMW_IMPLEMENTATION", "default"), None),
            ("HOST", socket.gethostname(), None),
        ]
        for i, (key, value, warning) in enumerate(entries):
            if i:
                h.addWidget(self._env_label("·", "envSep"))
            h.addWidget(self._env_label(key, "envLabel"))
            lbl = self._env_label(value, "envWarn" if warning else "envValue")
            if warning:
                lbl.setToolTip(warning)
            h.addWidget(lbl)
        h.addStretch()
        h.addWidget(self._env_label("WORKSPACES", "envLabel"))
        h.addWidget(self._env_label(", ".join(self._workspaces) or "none", "envValue"))
        return f

    @staticmethod
    def _env_label(text: str, name: str) -> QLabel:
        lbl = QLabel(text)
        lbl.setObjectName(name)
        return lbl

    def _build_header(self) -> QWidget:
        f = QFrame()
        f.setObjectName("hdr")
        h = QHBoxLayout(f)
        h.setContentsMargins(*margins(24, 14, 24, 12))
        h.setSpacing(px(14))
        left = QVBoxLayout()
        left.setSpacing(px(2))
        distro = os.environ.get("ROS_DISTRO", "")
        eye = self._env_label("COBRAFLEX · ROS 2 " + distro.upper(), "hdrEyebrow")
        set_letter_spacing(eye, 1.6)
        left.addWidget(eye)
        left.addWidget(self._env_label("Launch Manager", "hdrTitle"))
        h.addLayout(left)
        h.addStretch()
        for w in self._build_status_widgets():
            # Centred, so that the badge and the pill keep their own height.
            h.addWidget(w, 0, Qt.AlignVCenter)
        h.addWidget(self._build_stop_motion(), 0, Qt.AlignVCenter)
        return f

    def _build_footer(self) -> QWidget:
        f = QFrame()
        f.setObjectName("footer")
        h = QHBoxLayout(f)
        h.setContentsMargins(*margins(24, 6, 24, 6))
        author, affiliation, build = credit_lines()
        h.addWidget(self._env_label(f"{author} · {affiliation}", "footerText"))
        h.addStretch()
        h.addWidget(self._env_label(build, "footerText"))
        return f

    def _build_alerts(self) -> List[QWidget]:
        """Return the orphan badge and the mode badge (mock runs only)."""
        widgets: List[QWidget] = []
        self.orphan_badge = QPushButton("")
        self.orphan_badge.setObjectName("orphanBadge")
        self.orphan_badge.setCursor(Qt.PointingHandCursor)
        self.orphan_badge.setToolTip("ROS 2 or Gazebo processes whose launch is gone; "
                                     "the System tab lists and kills them")
        self.orphan_badge.clicked.connect(lambda: self._on_tab_changed(3))
        self.orphan_badge.setVisible(False)
        widgets.append(self.orphan_badge)
        if self.backend.mode_label:
            badge = self._env_label(self.backend.mode_label, "modeBadge")
            badge.setToolTip("Simulated runs: no process is started")
            widgets.append(badge)
        return widgets

    def _build_status_widgets(self) -> List[QWidget]:
        """Return the battery and running pills, after the alerts on the desktop."""
        widgets: List[QWidget] = [] if self._density.touch else self._build_alerts()
        self.running_pill = QFrame()
        self.running_pill.setObjectName("hdrRunning")
        rp = QHBoxLayout(self.running_pill)
        rp.setContentsMargins(*margins(10, 4, 12, 4))
        rp.setSpacing(px(6))
        rp.addWidget(make_running_mark(), 0, Qt.AlignVCenter)
        self.running_text = self._env_label("0 running", "hdrRunningText")
        rp.addWidget(self.running_text)
        self.battery_pill = BatteryPill()
        widgets.append(self.battery_pill)
        # On the touch screen Stop all (N) carries the count, and the tab bar
        # has no room for both.
        if not self._density.touch:
            widgets.append(self.running_pill)
        return widgets

    def _build_alert_strip(self) -> QWidget:
        """Touch only: a strip under the tab bar for warnings, shown while one is active.

        The tab bar of the 1024 px screen has no room left for them, and in
        normal use (domain set, no mock, no orphans) the strip takes no height.
        """
        self.alert_strip = QFrame()
        self.alert_strip.setObjectName("alertStrip")
        h = QHBoxLayout(self.alert_strip)
        h.setContentsMargins(*margins(20, 4, 20, 4))
        h.setSpacing(px(8))
        self._alert_widgets: List[QWidget] = []
        warning = self._domain_warning()
        if warning is not None:
            self._alert_widgets.append(warning)
        self._alert_widgets += self._build_alerts()
        for w in self._alert_widgets:
            h.addWidget(w, 0, Qt.AlignVCenter)
        h.addStretch()
        self._refresh_alert_strip()
        return self.alert_strip

    def _refresh_alert_strip(self) -> None:
        strip = getattr(self, "alert_strip", None)
        if strip is not None:
            strip.setVisible(any(not w.isHidden() for w in self._alert_widgets))

    def _build_stop_motion(self) -> QPushButton:
        self.stop_motion_btn = QPushButton("Stop motion")
        self.stop_motion_btn.setObjectName("btnStopMotion")
        set_icon(self.stop_motion_btn, "stop", PALETTE["c_on_dark"], 12)
        self.stop_motion_btn.setCursor(Qt.PointingHandCursor)
        self.stop_motion_btn.setToolTip(
            "Stops every launch that drives the robot and publishes zero velocities on "
            "/cmd_vel; layers 1 and 2 keep running. Not a hardware emergency stop.")
        self.stop_motion_btn.clicked.connect(self._on_stop_motion)
        return self.stop_motion_btn

    def _domain_warning(self) -> Optional[QLabel]:
        """Return a warning chip when ROS_DOMAIN_ID is 0 or unset, else None."""
        domain = os.environ.get("ROS_DOMAIN_ID", "")
        if domain not in ("", "0"):
            return None
        chip = self._env_label("ROS_DOMAIN_ID " + (domain or "unset"), "domainWarn")
        chip.setToolTip(_DOMAIN_RULE)
        return chip

    def _build_tab_bar(self) -> QWidget:
        f = QFrame()
        f.setObjectName("tabBar")
        h = QHBoxLayout(f)
        h.setContentsMargins(*margins(20, 0, 20, 0))
        h.setSpacing(px(2))
        self.tab_buttons: List[QPushButton] = []
        # Short labels on the touch screen, whose tab bar also holds the status.
        labels = (["Launches", "Graph", "TF", "System", "Views"] if self._density.touch
                  else ["Launches", "ROS Graph", "TF Tree", "System", "Views"])
        for i, label in enumerate(labels):
            b = QPushButton(label)
            b.setObjectName("tab")
            b.setCheckable(True)
            b.setCursor(Qt.PointingHandCursor)
            b.setChecked(i == 0)
            b.clicked.connect(lambda _ck, idx=i: self._on_tab_changed(idx))
            self.tab_buttons.append(b)
            h.addWidget(b)
        h.addStretch()
        touch = self._density.touch
        extras: List[QWidget] = []
        if touch:
            extras += self._build_status_widgets()
            # The touch page has no filter bar: Stop all stays in reach here.
            extras.append(self._build_stop_all())
            extras.append(self._build_stop_motion())
        # The command palette also opens from a button: without a keyboard,
        # Ctrl+K is out of reach.
        self.search_btn = QPushButton("" if touch else "Search   Ctrl+K")
        self.search_btn.setObjectName("btnSearch")
        set_icon(self.search_btn, "search", PALETTE["c_tyre"])
        self.search_btn.setCursor(Qt.PointingHandCursor)
        self.search_btn.setToolTip("Run or stop a launch by name (Ctrl+K)")
        self.search_btn.clicked.connect(self._open_palette)
        extras.append(self.search_btn)
        self.quit_btn = QPushButton("Quit")
        self.quit_btn.setObjectName("btnGhost")
        self.quit_btn.setCursor(Qt.PointingHandCursor)
        self.quit_btn.setToolTip("Close the window and stop every launch (full screen has no "
                                 "title bar; F11 leaves full screen)")
        self.quit_btn.clicked.connect(self.close)
        self.quit_btn.setVisible(False)
        extras.append(self.quit_btn)
        for w in extras:
            h.addSpacing(px(8))
            # Centred, so that badges and pills keep their own height.
            h.addWidget(w, 0, Qt.AlignVCenter)
        return f

    def _on_tab_changed(self, idx: int) -> None:
        for i, b in enumerate(self.tab_buttons):
            b.setChecked(i == idx)
        self.stack.setCurrentIndex(idx)
        self.graph_page.set_active(idx == 1)
        self.tf_page.set_active(idx == 2)
        self.process_timer.setInterval(PROCESS_REFRESH_MS if idx == 3 else ORPHAN_CHECK_MS)
        if idx == 3:
            self._scan_processes()
            self.system_page.show_recordings(self.recordings)

    # Filter bar and list ----------------------------------------------------

    def _build_filter(self) -> QWidget:
        f = QFrame()
        f.setObjectName("filterBar")
        h = QHBoxLayout(f)
        h.setContentsMargins(*margins(24, 10, 24, 10))
        h.setSpacing(px(12))

        self.search_wrap = QFrame()
        self.search_wrap.setObjectName("searchWrap")
        self.search_wrap.setProperty("focused", "false")
        self.search_wrap.setFixedHeight(size("search_h"))
        self.search_wrap.setMaximumWidth(size("search_w"))
        sw = QHBoxLayout(self.search_wrap)
        sw.setContentsMargins(*margins(10, 0, 10, 0))
        sw.setSpacing(px(8))
        search_mark = self._env_label("", "searchIcon")
        search_mark.setPixmap(pixmap("search", PALETTE["c_muted"], px(14)))
        sw.addWidget(search_mark)
        self.search_input = QLineEdit()
        self.search_input.setObjectName("searchInput")
        self.search_input.setPlaceholderText("Filter launches…  ( / )")
        self.search_input.textChanged.connect(self._on_query_changed)
        self.search_input.installEventFilter(self)
        sw.addWidget(self.search_input)
        h.addWidget(self.search_wrap)

        self.chip_buttons: Dict[str, QPushButton] = {}
        for tag, label in FILTER_CHIPS:
            count = sum(1 for la in self.launches if tag in la.tags)
            b = QPushButton(f"{label} {count}")
            b.setObjectName("chip")
            b.setCursor(Qt.PointingHandCursor)
            b.setCheckable(True)
            b.setChecked(True)
            b.setVisible(count > 0)
            b.clicked.connect(lambda checked, t=tag: self._on_chip(t, checked))
            self.chip_buttons[tag] = b
            h.addWidget(b)
        h.addStretch()

        h.addWidget(self._build_stop_all())
        self.count_pill = self._env_label("", "countPill")
        h.addWidget(self.count_pill)
        return f

    def _build_stop_all(self) -> QPushButton:
        self.stop_all_btn = QPushButton("Stop all")
        self.stop_all_btn.setObjectName("btnStopAll")
        set_icon(self.stop_all_btn, "stop", PALETTE["c_signal"], 12)
        self.stop_all_btn.setCursor(Qt.PointingHandCursor)
        self.stop_all_btn.clicked.connect(self._on_stop_all)
        self.stop_all_btn.setVisible(False)
        return self.stop_all_btn

    def _build_touch_page(self) -> QWidget:
        # The log panel becomes the Output tab of the detail pane.
        self.logs_panel = LogsPanel(embedded=True)
        self.logs_panel.clear_requested.connect(self._clear_logs)
        self.touch_page = TouchLaunchesPage(self.logs_panel)
        tp = self.touch_page
        tp.selected_signal.connect(self._on_select)
        tp.run_signal.connect(self._on_run)
        tp.stop_signal.connect(self._on_stop)
        tp.restart_signal.connect(self._on_restart)
        tp.star_signal.connect(self._on_star)
        tp.presets_changed.connect(self._on_presets_changed)
        tp.hold_hint.connect(lambda text: self.show_toast("info", text))
        return tp

    def eventFilter(self, obj, ev) -> bool:  # noqa: N802 - Qt API
        """Highlight the search field frame while it has the focus."""
        search = getattr(self, "search_input", None)
        if obj is search and ev.type() in (QEvent.FocusIn, QEvent.FocusOut):
            self.search_wrap.setProperty("focused",
                                         "true" if ev.type() == QEvent.FocusIn else "false")
            restyle(self.search_wrap)
        return super().eventFilter(obj, ev)

    def _build_list(self) -> QWidget:
        self.scroll = QScrollArea()
        self.scroll.setWidgetResizable(True)
        self.list_container = QWidget()
        self.list_container.setObjectName("root")
        self.list_layout = QVBoxLayout(self.list_container)
        self.list_layout.setContentsMargins(*margins(24, 16, 24, 12))
        self.list_layout.setSpacing(px(8))
        self.scroll.setWidget(self.list_container)
        enable_kinetic_scroll(self.scroll.viewport())
        return self.scroll

    def _rebuild_list(self) -> None:
        if self._density.touch:
            self.touch_page.rebuild(self.launches, self.selected_id)
            self._refresh_running_pill()
            return
        while self.list_layout.count():
            w = self.list_layout.takeAt(0).widget()
            if w is not None:
                w.setParent(None)
        self.card_widgets = {}
        filtered = self._filter_launches()
        starred = [la for la in filtered if la.starred]
        rest = [la for la in filtered if not la.starred]
        if not self.launches:
            self._add_empty("No launch files found. Build and source a workspace "
                            "(colcon build, source install/setup.bash) and start again.")
        elif not filtered:
            self._add_empty("No launches match the current filters.")
        else:
            if starred:
                self.list_layout.addWidget(SectionHeader("PINNED", len(starred), "star_filled"))
                for la in starred:
                    self._add_card(la)
                self.list_layout.addSpacing(px(10))
            for title, group in list_sections(rest):
                self.list_layout.addWidget(SectionHeader(title, len(group)))
                for la in group:
                    self._add_card(la)
        self.list_layout.addStretch()
        self.count_pill.setText(f"{len(filtered)} of {len(self.launches)} launches")
        self._refresh_running_pill()

    def _add_empty(self, text: str) -> None:
        empty = self._env_label(text, "empty")
        empty.setAlignment(Qt.AlignCenter)
        empty.setWordWrap(True)
        self.list_layout.addWidget(empty)

    def _add_card(self, launch: Launch) -> None:
        card = LaunchCard(launch)
        card.set_selected(launch.uid == self.selected_id)
        card.selected_signal.connect(self._on_select)
        card.run_signal.connect(self._on_run)
        card.stop_signal.connect(self._on_stop)
        card.restart_signal.connect(self._on_restart)
        card.logs_signal.connect(self._on_logs)
        card.star_signal.connect(self._on_star)
        card.presets_changed.connect(self._on_presets_changed)
        self.card_widgets[launch.uid] = card
        self.list_layout.addWidget(card)

    def _filter_launches(self) -> List[Launch]:
        q = self.query.strip().lower()
        return [la for la in self.launches
                if any(t in self.active_chips for t in la.tags)
                and (not q or q in f"{la.pkg} {la.name} {la.desc}".lower())]

    def _refresh_running_pill(self) -> None:
        n = sum(1 for la in self.launches if la.state == "running")
        self.running_text.setText(f"{n} running")
        self.stop_all_btn.setVisible(n > 0)
        self.stop_all_btn.setText(f"Stop all ({n})")

    # Logs -------------------------------------------------------------------

    def _launch(self, launch_id: str) -> Optional[Launch]:
        return next((la for la in self.launches if la.uid == launch_id), None)

    def _refresh_logs_subject(self) -> None:
        self.logs_panel.set_launch(self._launch(self.selected_id))

    def _clear_logs(self) -> None:
        sel = self._launch(self.selected_id)
        if sel:
            sel.logs.clear()
        self._refresh_logs_subject()

    # Backend callbacks ------------------------------------------------------

    def _on_backend_state(self, launch: Launch) -> None:
        if launch in self.recordings:
            self.system_page.show_recordings(self.recordings)
            self._toast_state(launch)
            return
        if self._density.touch:
            self.touch_page.refresh_launch(launch)
        else:
            card = self.card_widgets.get(launch.uid)
            if card is not None:
                card.refresh()
        self._refresh_running_pill()
        if launch.uid == self.selected_id:
            self.logs_panel.refresh_live_pill()
        self._toast_state(launch)

    def _toast_state(self, launch: Launch) -> None:
        previous = self._previous_state.get(launch.uid)
        if previous != launch.state:
            title = f"{launch.pkg} / {launch.name}"
            if launch.state == "running":
                self.show_toast("ok", f"{title} started", f"PID {launch.pid}")
            elif launch.state == "failed":
                detail = f"exit {launch.exit_code}" if launch.exit_code is not None else ""
                if launch.died:
                    detail = f"{launch.died} process(es) died" + (f", {detail}" if detail else "")
                self.show_toast("err", f"{title} failed", detail or None)
            elif launch.state == "stopped" and previous in ("running", "stopping"):
                self.show_toast("stop", f"{title} stopped")
        self._previous_state[launch.uid] = launch.state

    def _on_backend_log(self, launch: Launch, entry: LogEntry) -> None:
        if launch.uid == self.selected_id:
            self.logs_panel.append_entry(entry)

    # User actions -----------------------------------------------------------

    def _on_query_changed(self, text: str) -> None:
        self.query = text
        self._rebuild_list()

    def _on_chip(self, tag: str, checked: bool) -> None:
        if checked:
            self.active_chips.add(tag)
        else:
            self.active_chips.discard(tag)
        self._rebuild_list()

    def _on_select(self, launch_id: str) -> None:
        if self.selected_id == launch_id:
            return
        if self._density.touch:
            launch = self._launch(launch_id)
            if launch is not None:
                self.selected_id = launch_id
                self.touch_page.select(launch)
                self._refresh_logs_subject()
            return
        previous = self.card_widgets.get(self.selected_id)
        if previous is not None:
            previous.set_selected(False)
        self.selected_id = launch_id
        card = self.card_widgets.get(launch_id)
        if card is not None:
            card.set_selected(True)
        self._refresh_logs_subject()

    def _on_logs(self, launch_id: str) -> None:
        self._on_select(launch_id)
        self.logs_panel.set_collapsed(False)

    def _on_run(self, launch_id: str) -> None:
        launch = self._launch(launch_id)
        if launch is None:
            return
        self._on_select(launch_id)
        missing = missing_required(launch.args)
        if missing:
            card = self.card_widgets.get(launch_id)
            if self._density.touch:
                self.touch_page.show_missing()
            elif card is not None:
                card.toggle_expand(force_open=True)
                card.expandable_section.mark_missing()
            self.show_toast("err", f"{launch.pkg} / {launch.name} not started",
                            "Required argument(s) without a value: " + ", ".join(missing))
            return
        if self.sequence is not None and self.sequence.active:
            # A launch started by hand during a sequence is not checked again.
            self.backend.run(launch)
            return
        plan = plan_run(launch, self.launches)
        leftovers: List[Instance] = []
        if launch.starts_gazebo or any(la.starts_gazebo for la in plan.start):
            leftovers = [i for i in self._scan_processes()
                         if i.has_gazebo and i.origin in ("orphan", "terminal")]
        if plan.clean and not leftovers:
            self.backend.run(launch)
            return
        choice = self._ask_resolve(launch, plan, leftovers)
        if choice == "anyway":
            self.backend.run(launch)
        elif choice == "resolve":
            steps = [Step("stop", la, label=reason) for la, reason in plan.stop]
            steps += [Step("kill", pids=i.pids, label=i.root.label) for i in leftovers]
            steps += [Step("start", la) for la in plan.start]
            steps.append(Step("start", launch, wait_ready=False))
            self._run_sequence(steps)

    def _start_checked(self, launch: Launch) -> bool:
        """Start a launch of a sequence unless a required argument is empty."""
        missing = missing_required(launch.args)
        if missing:
            self.show_toast("err", f"{launch.pkg} / {launch.name} not started",
                            "Required argument(s) without a value: " + ", ".join(missing))
            return False
        self.backend.run(launch)
        return launch.state == "running"

    def _ask_resolve(self, launch: Launch, plan, leftovers: List[Instance]) -> str:
        """Ask how to start a launch whose requirements or conflicts are not met."""
        parts = []
        if plan.stop:
            parts.append("Stop first (conflict):\n" + "\n".join(
                f"  • {la.name}: {reason}" for la, reason in plan.stop))
        if leftovers:
            parts.append("Kill first (Gazebo left over):\n" + "\n".join(
                f"  • {i.root.label}, PID {i.root.pid}, {i.origin}, up "
                f"{format_age(i.root.record.age_s)}" for i in leftovers))
        if plan.start:
            parts.append("Start first, in this order, each until ready:\n" + "\n".join(
                f"  {n}. {la.name}" + (f"  (waits for {', '.join(la.ready_topics)})"
                                       if la.ready_topics else "")
                for n, la in enumerate(plan.start, 1)))
        if plan.unavailable:
            parts.append("Required but not found in the workspaces:\n" + "\n".join(
                f"  • {k}" for k in plan.unavailable))
        box = QMessageBox(self)
        box.setIcon(QMessageBox.Question)
        box.setWindowTitle("Run " + launch.name)
        box.setText(f"{launch.name} needs some changes before it starts.")
        box.setInformativeText("\n\n".join(parts))
        # Wide enough that topic names and process labels stay on one line.
        box.setStyleSheet("QLabel#qt_msgbox_label, QLabel#qt_msgbox_informativelabel "
                          f"{{ min-width: {px(460)}px; }}")
        resolve = None
        if plan.stop or plan.start or leftovers:
            resolve = box.addButton("Run in order", QMessageBox.AcceptRole)
        anyway = box.addButton("Run anyway", QMessageBox.DestructiveRole)
        box.addButton(QMessageBox.Cancel)
        box.setDefaultButton(resolve or anyway)
        box.exec_()
        clicked = box.clickedButton()
        if resolve is not None and clicked is resolve:
            return "resolve"
        return "anyway" if clicked is anyway else ""

    # Sequences ----------------------------------------------------------------

    def _run_sequence(self, steps: List[Step]) -> None:
        if self.sequence is not None:
            self.sequence.cancel("replaced by a new sequence")
        seq = RunSequence(steps, self.backend, self._ros, self.scanner, self._start_checked, self)
        seq.progress.connect(lambda kind, title, sub: self.show_toast(kind, title, sub or None))
        seq.finished.connect(lambda ok, msg, s=seq: self._on_sequence_finished(s, ok, msg))
        self.sequence = seq
        names = " → ".join(st.launch.name if st.launch else "kill " + st.label for st in steps
                           if st.kind != "stop")
        self.show_toast("info", "Run in order", names)
        seq.begin()

    def _on_sequence_finished(self, seq: RunSequence, ok: bool, msg: str) -> None:
        if seq is self.sequence:
            self.sequence = None
        if not ok:
            target = seq.target.name if seq.target is not None else "sequence"
            self.show_toast("err", f"{target} not started: sequence stopped", msg)
        self._scan_processes()

    def _on_stop(self, launch_id: str) -> None:
        launch = self._launch(launch_id)
        if launch is not None:
            if self.sequence is not None and self.sequence.involves(launch):
                self.sequence.cancel(f"{launch.name} stopped by hand")
            self.backend.stop(launch)

    def _on_stop_any(self, uid: str) -> None:
        """Stop a launch or a recording, from the System tab."""
        rec = next((r for r in self.recordings if r.uid == uid), None)
        if rec is not None:
            self.backend.stop(rec)
        else:
            self._on_stop(uid)

    def _launch_name(self, uid: str) -> str:
        la = self._launch(uid)
        return la.name if la is not None else uid

    def _launch_title(self, uid: str) -> str:
        la = self._launch(uid) or next((r for r in self.recordings if r.uid == uid), None)
        return f"{la.pkg} / {la.name}" if la is not None else uid

    def _on_restart(self, launch_id: str) -> None:
        launch = self._launch(launch_id)
        if launch is not None:
            self.backend.restart(launch)
            self.show_toast("info", f"{launch.pkg} / {launch.name} restarting")

    def _on_star(self, launch_id: str) -> None:
        launch = self._launch(launch_id)
        if launch is None:
            return
        launch.starred = not launch.starred
        self.state.set_starred(launch.key, launch.starred)
        self._rebuild_list()

    def _on_presets_changed(self, launch: Launch) -> None:
        self.state.set_presets(launch.key, [p for p in launch.presets if p.get("user")])

    def _on_stop_all(self) -> None:
        if self.sequence is not None:
            self.sequence.cancel("Stop all")
        running = [la for la in self.launches if la.state == "running"]
        for la in running:
            self.backend.stop(la)
        if running:
            self.show_toast("stop", f"Stopping {len(running)} launch(es)")

    # Toasts -----------------------------------------------------------------

    def show_toast(self, kind: str, title: str, subtitle: Optional[str] = None) -> None:
        """Show a notification in the bottom right corner."""
        toast = Toast(kind, title, subtitle, parent=self)
        toast.dismissed.connect(lambda t=toast: self._remove_toast(t))
        self._toasts.append(toast)
        toast.show()
        self._layout_toasts()

    def _remove_toast(self, toast: Toast) -> None:
        if toast in self._toasts:
            self._toasts.remove(toast)
        self._layout_toasts()

    def _layout_toasts(self) -> None:
        y = self.height() - px(16)
        for toast in reversed(self._toasts):
            toast.adjustSize()
            y -= toast.height()
            toast.move(self.width() - toast.width() - px(16), y)
            y -= px(8)
            toast.raise_()

    # Command palette and shortcuts -----------------------------------------

    def _open_palette(self) -> None:
        if self._palette is None:
            self._palette = CommandPalette(self)
            self._palette.triggered.connect(self._on_palette_action)
        self._palette.open_with(self.launches)

    def _on_palette_action(self, data: dict) -> None:
        kind = data.get("kind")
        if kind == "action" and data.get("action_id") == "stop-all":
            self._on_stop_all()
        elif kind == "action" and data.get("action_id") == "clear-logs":
            self._clear_logs()
        elif kind == "run":
            launch = self._launch(data.get("launch_id", ""))
            if launch is not None and launch.moves_robot and self._density.touch:
                # A tap in the palette must not bypass the hold of the detail pane.
                self._on_select(launch.uid)
                self.show_toast("info", f"{launch.name} drives the robot",
                                "Hold its Run button for 1 s to start it")
            elif launch is not None:
                self._on_run(launch.uid)
        elif kind == "stop":
            self._on_stop(data.get("launch_id", ""))

    def _install_shortcuts(self) -> None:
        # Shortcuts carry a modifier: a plain letter would also fire while the
        # read-only log pane has the focus and start a launch by accident.
        QShortcut(QKeySequence("Ctrl+K"), self, activated=self._open_palette)
        QShortcut(QKeySequence("/"), self, activated=self._focus_search)
        QShortcut(QKeySequence("Ctrl+R"), self, activated=self._run_selected)
        QShortcut(QKeySequence("Ctrl+E"), self, activated=self._stop_selected)
        QShortcut(QKeySequence("F11"), self, activated=self._toggle_fullscreen)
        for i in range(5):
            QShortcut(QKeySequence(f"Ctrl+{i + 1}"), self,
                      activated=lambda idx=i: self._on_tab_changed(idx))

    def _focus_search(self) -> None:
        if self._density.touch:
            # The touch page has no search field; the palette searches by name.
            self._open_palette()
        elif self.stack.currentIndex() == 0:
            self.search_input.setFocus()
            self.search_input.selectAll()

    def _run_selected(self) -> None:
        la = self._launch(self.selected_id)
        if la is not None and la.state not in ("running", "stopping"):
            self._on_run(la.uid)

    def _stop_selected(self) -> None:
        la = self._launch(self.selected_id)
        if la is not None and la.state == "running":
            self._on_stop(la.uid)

    def _tick_uptime(self) -> None:
        for rec in self.recordings:
            if rec.state in ("running", "stopping"):
                rec.uptime += 1
        if self.stack.currentIndex() == 3 and self.recordings:
            self.system_page.show_recordings(self.recordings)
        for la in self.launches:
            if la.state in ("running", "stopping"):
                la.uptime += 1
                if self._density.touch:
                    self.touch_page.refresh_launch(la)
                    continue
                card = self.card_widgets.get(la.uid)
                if card is not None:
                    card.refresh()

    # Battery, stop motion -----------------------------------------------------

    def _refresh_battery(self) -> None:
        reading = self._ros.battery() if self._ros is not None else None
        self.battery_pill.set_reading(reading)

    def _on_stop_motion(self) -> None:
        """Stop the launches that drive the robot and hold /cmd_vel at zero."""
        if self.sequence is not None:
            self.sequence.cancel("Stop motion")
        movers = [la for la in self.launches if la.moves_robot
                  and la.state in ("running", "stopping")]
        for la in movers:
            self.backend.stop(la)
        if self._motion_hold is not None:
            self._motion_hold.cancel()
            self._motion_hold.deleteLater()
        hold = MotionHold(self._ros, movers, self)
        hold.failed.connect(lambda msg: self.show_toast("err", "Zero /cmd_vel not sent", msg))
        hold.finished.connect(self._on_motion_hold_finished)
        self._motion_hold = hold
        hold.begin()
        names = ", ".join(la.name for la in movers) or "no launch of this window drives the robot"
        self.show_toast("stop", "Motion stopped", f"{names}; zero /cmd_vel sent")

    def _on_motion_hold_finished(self, others: List[str]) -> None:
        """Warn about /cmd_vel publishers that Stop motion could not stop."""
        if others:
            self.show_toast("err", "/cmd_vel still has publishers",
                            ", ".join(others) + " (not started by this window)")

    # Live processes -----------------------------------------------------------

    def _launch_pids(self) -> Dict[int, str]:
        return {la.pid: la.uid for la in self.launches + self.recordings
                if la.pid and la.state in ("running", "stopping")}

    def _scan_processes(self) -> List[Instance]:
        """Scan the live instances, update the orphan badge and the System tab."""
        try:
            self.instances = self.scanner.scan(self._launch_pids())
        except Exception as exc:
            # /proc unreadable: keep the last result rather than break the window.
            print(f"[launch_gui] process scan failed: {exc}")
            return self.instances
        orphans = [i for i in self.instances if i.origin == "orphan"]
        gz = any(i.has_gazebo for i in orphans)
        self.orphan_badge.setText(f"{len(orphans)} orphan{'s' if len(orphans) != 1 else ''}"
                                  + (" · Gazebo" if gz else ""))
        self.orphan_badge.setVisible(bool(orphans))
        self._refresh_alert_strip()
        if self.stack.currentIndex() == 3:
            self.system_page.show_instances(self.instances)
        return self.instances

    # Docked windows -----------------------------------------------------------

    def _scan_windows(self) -> None:
        """Dock the new windows of running launches; offer the others; drop the gone."""
        finder = self._window_finder
        self._dock_ticks += 1
        for wid in self.views_page.docked_ids():
            d = self.views_page.docked(wid)
            # Docked windows leave the client list of the window manager: the
            # process is checked on every scan, the X window now and then.
            if not alive([d.xw.pid]) or (self._dock_ticks % 5 == 0
                                         and not finder.exists(wid)):
                self.views_page.remove(wid)
        launch_pids = self._launch_pids()
        if not launch_pids and self.stack.currentIndex() != 4:
            return
        offers: List[Tuple[XWindow, str]] = []
        for xw, uid in candidates(finder.windows(), os.getpid(), launch_pids):
            if self.views_page.docked(xw.wid) is not None:
                # In the client list again: the window manager took it back.
                if not self.views_page.taken_back(xw.wid):
                    self._undocked.add(xw.wid)
                    self.show_toast("err", f"{xw.label} not docked",
                                    "the window manager keeps taking it back")
            if self.views_page.is_known(xw.wid):
                continue
            # The tick of a kind of window wins over "Dock new windows".
            choice = self.state.dock_choice(xw.kind)
            wanted = self.state.auto_dock if choice is None else choice
            if uid and wanted and xw.wid not in self._undocked:
                self.views_page.request_dock(xw, uid)
                continue
            offers.append((xw, uid))
        self.views_page.show_offers(offers)

    def _on_dock_request(self, wid: int) -> None:
        # Ticked again: docked again on its own after a later undock-redock.
        self._undocked.discard(wid)

    def _on_window_docked(self, wid: int, title: str) -> None:
        # The window left the desktop: show where it went. No notification,
        # a launch with three windows would raise three.
        self._on_tab_changed(4)

    def _on_dock_failed(self, wid: int, label: str, reason: str) -> None:
        # Left on the desktop and offered, not requested again on every scan.
        self._undocked.add(wid)
        self.show_toast("err", f"{label} not docked", reason)

    def _on_kill_instances(self, instances: List[Instance]) -> None:
        """Kill instances after a confirmation: SIGTERM, then SIGKILL for survivors."""
        if not instances:
            return
        lines = "\n".join(f"  • {i.root.label}, PID {i.root.pid}, {i.origin}, "
                          f"{len(i.procs)} process(es), up {format_age(i.root.record.age_s)}"
                          for i in instances)
        answer = QMessageBox.question(
            self, "Kill processes",
            f"Kill {len(instances)} instance(s)?\n{lines}\n\nSIGTERM now, SIGKILL after "
            f"{KILL_GRACE_MS / 1000:.0f} s for what is still alive.",
            QMessageBox.Yes | QMessageBox.Cancel, QMessageBox.Cancel)
        if answer != QMessageBox.Yes:
            return
        pids = [pid for i in instances for pid in i.pids]
        hit = terminate(self.scanner, pids, signal.SIGTERM)
        self.show_toast("stop", f"SIGTERM sent to {len(hit)} process(es)",
                        ", ".join(i.root.label for i in instances))
        if len(hit) < len(pids):
            self.show_toast("err", f"{len(pids) - len(hit)} process(es) not signalled",
                            "already gone, or owned by another user")
        QTimer.singleShot(KILL_GRACE_MS, lambda: self._finish_kill(pids))
        QTimer.singleShot(300, self._scan_processes)

    def _finish_kill(self, pids: List[int]) -> None:
        left = still_alive(self.scanner, pids)
        if left:
            terminate(self.scanner, left, signal.SIGKILL)
            self.show_toast("stop", f"SIGKILL sent to {len(left)} process(es)",
                            "they ignored SIGTERM")
        QTimer.singleShot(500, self._scan_processes)

    # Recorder -----------------------------------------------------------------

    def _on_record(self, preset: dict) -> None:
        """Start ros2 bag record with a topic set, in a new directory below the bag dir."""
        slug = re.sub(r"[^a-z0-9]+", "_", preset["name"].lower()).strip("_") or "bag"
        name = f"{time.strftime('%Y%m%d_%H%M%S')}_{slug}"
        out = self._bag_dir / name
        try:
            self._bag_dir.mkdir(parents=True, exist_ok=True)
        except OSError as exc:
            self.show_toast("err", "Recording not started", f"{self._bag_dir}: {exc}")
            return
        topics = ["-a"] if preset["all"] else list(preset["topics"])
        rec = Launch(pkg="ros2 bag", name=name, file_path=out, desc=preset["name"],
                     tags=["Recording"], argv=["ros2", "bag", "record", "-o", str(out), *topics])
        self.recordings.append(rec)
        self.system_page.show_recordings(self.recordings)
        self.backend.run(rec)
