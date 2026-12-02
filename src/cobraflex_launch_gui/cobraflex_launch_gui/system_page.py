"""System tab and status widgets: recorder, live instances, battery.

The System tab holds the recorder (ros2 bag record with the topic sets of
launches.yaml) and the live ROS 2 and Gazebo instances of this machine,
those started here and those that outlived the launch that started them.
The window scans the processes and owns every action; this page only shows
them and emits requests.
"""

import os
from pathlib import Path
from typing import Callable, Dict, List, Optional, Tuple

from PyQt5.QtCore import pyqtSignal, QRectF, Qt
from PyQt5.QtGui import QColor, QPainter, QPen
from PyQt5.QtWidgets import (
    QFrame,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QScrollArea,
    QSizePolicy,
    QVBoxLayout,
    QWidget,
)

from cobraflex_launch_gui.constants import BATTERY_FULL_V, BATTERY_LOW_V, BATTERY_STALE_S
from cobraflex_launch_gui.density import margins, px
from cobraflex_launch_gui.model import Launch
from cobraflex_launch_gui.processes import format_age, Instance
from cobraflex_launch_gui.theme import PALETTE
from cobraflex_launch_gui.widgets import (
    enable_kinetic_scroll,
    make_state_dot,
    restyle,
    SectionHeader,
    set_icon,
)

#: Badge text per instance origin.
ORIGIN_LABELS = {"orphan": "ORPHAN", "terminal": "TERMINAL", "here": "THIS WINDOW",
                 "daemon": "DAEMON"}

#: One line per origin, shown under the title of an instance.
ORIGIN_HINTS = {
    "orphan": "its parent exited; nothing will stop it",
    "terminal": "started outside this window",
    "here": "launch of this window",
    "daemon": "ros2cli daemon, harmless",
}


def _label(text: str, name: str) -> QLabel:
    lbl = QLabel(text)
    lbl.setObjectName(name)
    return lbl


def dir_size(path: Path) -> int:
    """Return the size of the files below a directory, in bytes."""
    total = 0
    for root, _dirs, files in os.walk(path):
        for f in files:
            try:
                total += os.path.getsize(os.path.join(root, f))
            except OSError:
                continue
    return total


def format_size(n: int) -> str:
    """Return a byte count as kB, MB or GB with one decimal."""
    for unit, scale in (("GB", 1e9), ("MB", 1e6), ("kB", 1e3)):
        if n >= scale:
            return f"{n / scale:.1f} {unit}"
    return f"{n} B"


# --- Battery ----------------------------------------------------------------


class BatteryGlyph(QWidget):
    """Battery outline filled to the charge between BATTERY_LOW_V and BATTERY_FULL_V."""

    def __init__(self):
        """Start empty; set_level() fills it."""
        super().__init__()
        self._level = 0.0
        self._low = False
        self.setFixedSize(px(22), px(12))

    def set_level(self, level: float, low: bool) -> None:
        """Set the fill (0..1) and whether the charge is low."""
        self._level, self._low = max(0.0, min(1.0, level)), low
        self.update()

    def paintEvent(self, _event) -> None:  # noqa: N802 - Qt API
        """Draw the outline, the terminal and the fill."""
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        color = QColor(PALETTE["c_amber"] if self._low else PALETTE["c_tyre"])
        w, h = self.width(), self.height()
        tip = max(2.0, w * 0.1)
        body = QRectF(0.75, 0.75, w - tip - 1.5, h - 1.5)
        p.setPen(QPen(color, 1.5))
        p.setBrush(Qt.NoBrush)
        p.drawRoundedRect(body, 2, 2)
        p.setPen(Qt.NoPen)
        p.setBrush(color)
        p.drawRect(QRectF(w - tip, h * 0.3, tip, h * 0.4))
        inner = body.adjusted(2, 2, -2, -2)
        inner.setWidth(inner.width() * self._level)
        p.drawRect(inner)


class BatteryPill(QFrame):
    """Voltage of the motor battery, hidden without a current reading."""

    def __init__(self):
        """Build the pill, hidden until the first reading."""
        super().__init__()
        self.setObjectName("batteryPill")
        self.setProperty("low", "false")
        h = QHBoxLayout(self)
        h.setContentsMargins(*margins(10, 4, 12, 4))
        h.setSpacing(px(6))
        self.glyph = BatteryGlyph()
        h.addWidget(self.glyph, 0, Qt.AlignVCenter)
        self.text = _label("", "batteryText")
        h.addWidget(self.text)
        self.setVisible(False)

    def set_reading(self, reading: Optional[Tuple[float, float]]) -> None:
        """Show (volts, age in s); hide when there is none or it is stale."""
        if reading is None or reading[1] > BATTERY_STALE_S:
            self.setVisible(False)
            return
        volts = reading[0]
        low = volts <= BATTERY_LOW_V
        self.glyph.set_level((volts - BATTERY_LOW_V) / (BATTERY_FULL_V - BATTERY_LOW_V), low)
        self.text.setText(f"{volts:.1f} V" + (" low" if low else ""))
        self.setToolTip(f"Motor battery {volts:.2f} V: {BATTERY_FULL_V} V when full, "
                        f"recharge at about {BATTERY_LOW_V} V")
        if self.property("low") != ("true" if low else "false"):
            self.setProperty("low", "true" if low else "false")
            restyle(self)
            restyle(self.text)
        self.setVisible(True)


# --- System tab -------------------------------------------------------------


class InstanceCard(QFrame):
    """One live instance: origin, root process, its processes and an action."""

    def __init__(self, inst: Instance, title: str, action: str):
        """Build the card; action is "Kill", "Stop" or "" for none."""
        super().__init__()
        self.instance = inst
        self.setProperty("role", "card")
        v = QVBoxLayout(self)
        v.setContentsMargins(*margins(14, 10, 14, 10))
        v.setSpacing(px(4))
        top = QHBoxLayout()
        top.setSpacing(px(10))
        badge = _label(ORIGIN_LABELS[inst.origin], "originBadge")
        badge.setProperty("origin", inst.origin)
        top.addWidget(badge, 0, Qt.AlignVCenter)
        name = _label(title, "procTitle")
        name.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        top.addWidget(name, 1)
        self.button: Optional[QPushButton] = None
        if action:
            self.button = QPushButton(action)
            self.button.setObjectName("btnStop")
            set_icon(self.button, "stop" if action == "Stop" else "close",
                     PALETTE["c_on_dark"], 12)
            self.button.setCursor(Qt.PointingHandCursor)
            top.addWidget(self.button, 0, Qt.AlignVCenter)
        v.addLayout(top)
        self.meta = _label("", "procMeta")
        self.meta.setWordWrap(True)
        v.addWidget(self.meta)
        self.lines = _label("", "procLines")
        self.lines.setTextInteractionFlags(Qt.TextSelectableByMouse)
        self.lines.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        v.addWidget(self.lines)
        self.update_from(inst)

    def update_from(self, inst: Instance) -> None:
        """Refresh age, CPU and process lines without rebuilding the card."""
        self.instance = inst
        r = inst.root.record
        parent = f" · parent {inst.parent}" if inst.parent else ""
        self.meta.setText(f"{ORIGIN_HINTS[inst.origin]} · PID {r.pid} · up {format_age(r.age_s)}"
                          f" · {inst.cpu:.0f} % CPU{parent}")
        shown = inst.procs[:12]
        rows = [f"{p.kind:<7} {p.label[:48]:<48} {p.pid:>7}  {p.record.cpu:5.1f} %"
                for p in shown]
        if len(inst.procs) > len(shown):
            rows.append(f"… {len(inst.procs) - len(shown)} more")
        self.lines.setText("\n".join(rows))


class RecordingRow(QFrame):
    """One recording of this session: state, duration, size, directory, Stop."""

    def __init__(self, rec: Launch):
        """Build the row for a recording pseudo-launch."""
        super().__init__()
        self.rec = rec
        self.setProperty("role", "card")
        h = QHBoxLayout(self)
        h.setContentsMargins(*margins(14, 8, 14, 8))
        h.setSpacing(px(10))
        self._dot_holder = QHBoxLayout()
        h.addLayout(self._dot_holder)
        col = QVBoxLayout()
        col.setSpacing(px(2))
        self.name = _label(rec.name, "procTitle")
        self.sub = _label("", "procMeta")
        self.sub.setTextInteractionFlags(Qt.TextSelectableByMouse)
        # A long bag path is cut at the edge instead of widening the page.
        self.sub.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        col.addWidget(self.name)
        col.addWidget(self.sub)
        h.addLayout(col, 1)
        self.stop_btn = QPushButton("Stop")
        self.stop_btn.setObjectName("btnStop")
        set_icon(self.stop_btn, "stop", PALETTE["c_on_dark"], 12)
        self.stop_btn.setCursor(Qt.PointingHandCursor)
        h.addWidget(self.stop_btn, 0, Qt.AlignVCenter)
        self._state = ""
        self.refresh()

    def refresh(self) -> None:
        """Show the state, the duration and the size written so far."""
        rec = self.rec
        if rec.state != self._state:
            while self._dot_holder.count():
                w = self._dot_holder.takeAt(0).widget()
                if w is not None:
                    w.setParent(None)
            self._dot_holder.addWidget(make_state_dot(rec.state))
            self._state = rec.state
        size = format_size(dir_size(rec.file_path)) if rec.file_path.is_dir() else "0 B"
        mm, ss = divmod(rec.uptime, 60)
        state = {"running": f"Recording {mm:02d}:{ss:02d}", "stopping": "Closing the bag…",
                 "failed": "Failed" + (f" · {rec.last_error}" if rec.last_error else ""),
                 }.get(rec.state, "Saved")
        self.sub.setText(f"{state} · {size} · {rec.file_path}")
        self.stop_btn.setVisible(rec.state == "running")


class SystemPage(QWidget):
    """Recorder and live instances, in one scrolling page."""

    record_requested = pyqtSignal(dict)
    stop_requested = pyqtSignal(str)
    kill_requested = pyqtSignal(list)

    def __init__(self, presets: List[dict], bag_dir: Path,
                 launch_title: Callable[[str], str]):
        """Build the page; launch_title names the launch of a "here" instance."""
        super().__init__()
        self.setObjectName("root")
        self._presets = presets
        self._bag_dir = bag_dir
        self._launch_title = launch_title
        self._preset_index = 0
        self._preset_buttons: List[QPushButton] = []
        self._cards: Dict[int, InstanceCard] = {}
        self._signature: Optional[tuple] = None
        self._rec_rows: Dict[str, RecordingRow] = {}
        self._instances: List[Instance] = []

        outer = QVBoxLayout(self)
        outer.setContentsMargins(0, 0, 0, 0)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        body = QWidget()
        body.setObjectName("root")
        self._v = QVBoxLayout(body)
        self._v.setContentsMargins(*margins(24, 14, 24, 14))
        self._v.setSpacing(px(8))
        scroll.setWidget(body)
        enable_kinetic_scroll(scroll.viewport())
        outer.addWidget(scroll)

        # Recorder.
        self._v.addWidget(SectionHeader("RECORDING", len(presets)))
        controls = QHBoxLayout()
        controls.setSpacing(0)
        for i, preset in enumerate(presets):
            b = QPushButton(preset["name"])
            b.setObjectName("filterSeg")
            b.setCheckable(True)
            b.setChecked(i == 0)
            b.setCursor(Qt.PointingHandCursor)
            b.clicked.connect(lambda _ck, idx=i: self._select_preset(idx))
            self._preset_buttons.append(b)
            controls.addWidget(b, 1)
        self._v.addLayout(controls)
        info_row = QHBoxLayout()
        info_row.setSpacing(px(12))
        self.preset_info = _label("", "procMeta")
        self.preset_info.setWordWrap(True)
        self.preset_info.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        info_row.addWidget(self.preset_info, 1)
        self.record_btn = QPushButton("Record")
        self.record_btn.setObjectName("btnRun")
        set_icon(self.record_btn, "dot", PALETTE["c_on_dark"], 12)
        self.record_btn.setCursor(Qt.PointingHandCursor)
        self.record_btn.setEnabled(bool(presets))
        self.record_btn.clicked.connect(self._on_record)
        info_row.addWidget(self.record_btn, 0, Qt.AlignTop)
        self._v.addLayout(info_row)
        self._rec_box = QVBoxLayout()
        self._rec_box.setSpacing(px(6))
        self._v.addLayout(self._rec_box)
        self._select_preset(0)

        # Live instances.
        self._v.addSpacing(px(10))
        head = QHBoxLayout()
        self._inst_header_holder = QHBoxLayout()
        head.addLayout(self._inst_header_holder, 1)
        self.kill_orphans_btn = QPushButton("Kill orphans")
        self.kill_orphans_btn.setObjectName("btnStopAll")
        set_icon(self.kill_orphans_btn, "close", PALETTE["c_signal"], 12)
        self.kill_orphans_btn.setCursor(Qt.PointingHandCursor)
        self.kill_orphans_btn.clicked.connect(self._on_kill_orphans)
        head.addWidget(self.kill_orphans_btn, 0, Qt.AlignVCenter)
        self._v.addLayout(head)
        self.summary = _label("", "procMeta")
        self.summary.setWordWrap(True)
        self._v.addWidget(self.summary)
        self._inst_box = QVBoxLayout()
        self._inst_box.setSpacing(px(8))
        self._v.addLayout(self._inst_box)
        self._v.addStretch()
        self.show_instances([])

    # Recorder ---------------------------------------------------------------

    def _select_preset(self, idx: int) -> None:
        if not self._presets:
            self.preset_info.setText("No topic sets: add \"recordings\" to launches.yaml.")
            return
        self._preset_index = idx
        for i, b in enumerate(self._preset_buttons):
            b.setChecked(i == idx)
        p = self._presets[idx]
        topics = "every topic (-a)" if p["all"] else " ".join(p["topics"])
        help_text = f"{p['help']}. " if p.get("help") else ""
        self.preset_info.setText(f"{help_text}Topics: {topics}. Written to {self._bag_dir}/")

    def _on_record(self) -> None:
        if self._presets:
            self.record_requested.emit(self._presets[self._preset_index])

    def show_recordings(self, recordings: List[Launch]) -> None:
        """Add rows for new recordings and refresh the others."""
        for rec in recordings:
            row = self._rec_rows.get(rec.uid)
            if row is None:
                row = self._rec_rows[rec.uid] = RecordingRow(rec)
                row.stop_btn.clicked.connect(lambda _ck, u=rec.uid: self.stop_requested.emit(u))
                self._rec_box.insertWidget(0, row)
            row.refresh()

    # Instances --------------------------------------------------------------

    def _title(self, inst: Instance) -> str:
        if inst.origin == "here":
            return self._launch_title(inst.launch_uid)
        return inst.root.label

    def show_instances(self, instances: List[Instance]) -> None:
        """Rebuild the cards when the set of instances changed, else update them."""
        self._instances = instances
        orphans = [i for i in instances if i.origin == "orphan"]
        self.kill_orphans_btn.setText(f"Kill orphans ({len(orphans)})")
        self.kill_orphans_btn.setVisible(bool(orphans))
        counts = {o: sum(1 for i in instances if i.origin == o) for o in ORIGIN_LABELS}
        gz = sum(1 for i in instances if i.has_gazebo)
        self.summary.setText(
            f"{counts['here']} from this window, {counts['terminal']} from terminals, "
            f"{counts['orphan']} orphaned; {gz} with Gazebo. A Gazebo left over from an earlier "
            "run makes the next one fail or receive its robot: kill it before starting another.")
        signature = tuple((i.root.pid, i.origin, len(i.procs)) for i in instances)
        if signature == self._signature:
            for inst in instances:
                card = self._cards.get(inst.root.pid)
                if card is not None:
                    card.update_from(inst)
            return
        self._signature = signature
        while self._inst_header_holder.count():
            w = self._inst_header_holder.takeAt(0).widget()
            if w is not None:
                w.setParent(None)
        self._inst_header_holder.addWidget(SectionHeader("LIVE INSTANCES", len(instances)))
        while self._inst_box.count():
            w = self._inst_box.takeAt(0).widget()
            if w is not None:
                w.setParent(None)
        self._cards = {}
        if not instances:
            empty = _label("No ROS 2 or Gazebo process of this user is running.", "empty")
            empty.setAlignment(Qt.AlignCenter)
            self._inst_box.addWidget(empty)
        for inst in instances:
            action = {"orphan": "Kill", "terminal": "Kill", "here": "Stop"}.get(inst.origin, "")
            card = InstanceCard(inst, self._title(inst), action)
            if card.button is not None:
                if inst.origin == "here":
                    card.button.clicked.connect(
                        lambda _ck, u=inst.launch_uid: self.stop_requested.emit(u))
                else:
                    card.button.clicked.connect(
                        lambda _ck, c=card: self.kill_requested.emit([c.instance]))
            restyle(card)
            self._cards[inst.root.pid] = card
            self._inst_box.addWidget(card)

    def _on_kill_orphans(self) -> None:
        orphans = [i for i in self._instances if i.origin == "orphan"]
        if orphans:
            self.kill_requested.emit(orphans)
