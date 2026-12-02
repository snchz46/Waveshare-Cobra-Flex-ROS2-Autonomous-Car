"""Views tab: the windows of RViz, Gazebo, rqt and node debug views, as sub-tabs.

A docked window belongs to another process, which keeps drawing it and
receiving its input; the tab only gives it a place: the native window of a
_Host widget, into which dock.Xcb reparents it (X11 only). The window finds
the candidates (dock.py) and decides what to dock; this page takes them
from the window manager, holds them and emits requests.

Every window of the launches is listed in the bar with a tick: ticked, it
sits in a sub-tab; unticked, it stays on the desktop. Unticking or ticking
a window also sets the choice for its kind (dock.XWindow.kind), which the
window keeps for the next windows of that kind.

Docking takes two steps: request_dock() asks the window manager to release
the window, and once it has (unmapped, under the root) the window is
reparented into a _Host. Until then it is pending, and docked_window
or dock_failed reports the outcome.
"""

from dataclasses import dataclass
import time
from typing import Callable, Dict, List, Optional, Tuple

from PyQt5.QtCore import pyqtSignal, Qt, QTimer
from PyQt5.QtWidgets import (
    QCheckBox,
    QFrame,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QScrollArea,
    QSizePolicy,
    QStackedWidget,
    QVBoxLayout,
    QWidget,
)

from cobraflex_launch_gui.constants import (
    DOCK_MAX_ESCAPES,
    DOCK_RELEASE_POLL_MS,
    DOCK_RELEASE_TIMEOUT_S,
)
from cobraflex_launch_gui.density import margins, px, size
from cobraflex_launch_gui.dock import Xcb, XWindow

_EMPTY = ("No window to show. The RViz, Gazebo, rqt and debug windows that a launch "
          "of this window opens appear here. Ticked, a window sits in a tab of its own; "
          "unticked, it stays on the desktop.")

_TICK_TIP = ("Ticked: in a tab of this window. Unticked: on the desktop. "
             "The choice also applies to the next windows of the same kind.")


class _Host(QWidget):
    """A widget with a native window of its own that holds one foreign window.

    It keeps the foreign window at its own size and gives it the keyboard
    when shown. Qt knows nothing of the foreign window, so it never maps,
    unmaps or destroys it.
    """

    def __init__(self, xcb: Xcb, wid: int, parent: QWidget):
        """Create the native window; embed() then reparents the foreign one into it."""
        super().__init__(parent)
        self._xcb = xcb
        self._wid = wid
        self.setAttribute(Qt.WA_NativeWindow)
        self.setAttribute(Qt.WA_DontCreateNativeAncestors)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.setFocusPolicy(Qt.StrongFocus)

    def native_size(self):
        """Return the size in device pixels, as X counts them."""
        ratio = self.devicePixelRatioF()
        return int(self.width() * ratio), int(self.height() * ratio)

    def embed(self) -> None:
        """Reparent the foreign window into this widget."""
        self._xcb.embed(self._wid, int(self.winId()), *self.native_size())

    def release(self) -> None:
        """Return the foreign window to the desktop, where this widget is now."""
        pos = self.mapToGlobal(self.rect().topLeft())
        ratio = self.devicePixelRatioF()
        self._xcb.release(self._wid, int(pos.x() * ratio), int(pos.y() * ratio))

    def give_focus(self) -> None:
        """Give the keyboard to the foreign window."""
        self._xcb.focus(self._wid)

    def resizeEvent(self, event) -> None:  # noqa: N802 - Qt API
        """Keep the foreign window at the size of the widget."""
        super().resizeEvent(event)
        self._xcb.resize(self._wid, *self.native_size())

    def mousePressEvent(self, event) -> None:  # noqa: N802 - Qt API
        """Give the keyboard back to the foreign window after a click on the margin."""
        super().mousePressEvent(event)
        self.give_focus()


@dataclass
class Docked:
    """A window held by the page."""

    xw: XWindow
    #: uid of the launch that opened it, "" for one started from a terminal.
    launch_uid: str
    title: str
    host: _Host


class ViewsPage(QWidget):
    """A bar of windows with a dock tick each, and the docked ones as sub-tabs."""

    dock_requested = pyqtSignal(int)
    undocked = pyqtSignal(int)
    auto_dock_changed = pyqtSignal(bool)
    #: (window kind, docked) when the user ticks or unticks a window.
    dock_preference = pyqtSignal(str, bool)
    #: (window ID, tab title) once a window sits in its tab.
    docked_window = pyqtSignal(int, str)
    #: (window ID, label, reason) when a window could not be docked.
    dock_failed = pyqtSignal(int, str, str)

    def __init__(self, unavailable: str, launch_name: Callable[[str], str],
                 auto_dock: bool = True, xcb: Optional[Xcb] = None,
                 released: Optional[Callable[[int], Optional[bool]]] = None):
        """Build the page; unavailable is why docking cannot work here, or "".

        xcb takes windows from the window manager and embeds them;
        released(wid) says whether the window manager has let a window go,
        or None if the window is gone.
        """
        super().__init__()
        self.setObjectName("root")
        self._launch_name = launch_name
        self._xcb = xcb
        self._released = released
        self._docked: Dict[int, Docked] = {}
        #: Windows asked from the window manager: [window, launch uid, since,
        #: consecutive checks that found it released].
        self._pending: Dict[int, list] = {}
        #: Times each window was taken back by the window manager after docking.
        self._escapes: Dict[int, int] = {}
        #: Windows on the desktop that can be docked: (window, launch uid).
        self._offers: Dict[int, Tuple[XWindow, str]] = {}
        self._pending_timer = QTimer(self)
        self._pending_timer.setInterval(DOCK_RELEASE_POLL_MS)
        self._pending_timer.timeout.connect(self._poll_pending)
        self._current: Optional[int] = None
        self._row_key: tuple = ()
        v = QVBoxLayout(self)
        v.setContentsMargins(0, 0, 0, 0)
        v.setSpacing(0)

        bar = QFrame()
        bar.setObjectName("filterSegWrap")
        h = QHBoxLayout(bar)
        h.setContentsMargins(*margins(20, 8, 20, 8))
        h.setSpacing(px(8))
        # The chips scroll sideways when they do not fit, as on the 7" screen.
        row_holder = QWidget()
        row_holder.setObjectName("root")
        self._row = QHBoxLayout(row_holder)
        self._row.setContentsMargins(0, 0, 0, 0)
        self._row.setSpacing(px(6))
        self._row.addStretch()
        scroll = QScrollArea()
        scroll.setWidget(row_holder)
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.NoFrame)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAsNeeded)
        scroll.setVerticalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        scroll.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        # Room for the chips and for the scroll bar when they overflow.
        scroll.setFixedHeight(size("ctl_s") + px(16))
        h.addWidget(scroll, 1)
        self.auto_dock = QCheckBox("Dock new windows")
        self.auto_dock.setChecked(auto_dock)
        self.auto_dock.setEnabled(not unavailable)
        self.auto_dock.setToolTip("Default for windows of a kind without a choice of its own")
        self.auto_dock.toggled.connect(self.auto_dock_changed.emit)
        h.addWidget(self.auto_dock)
        v.addWidget(bar)

        self.stack = QStackedWidget()
        empty_wrap = QWidget()
        ev = QVBoxLayout(empty_wrap)
        ev.setContentsMargins(*margins(20, 20, 20, 20))
        self.empty = QLabel(unavailable or _EMPTY)
        self.empty.setObjectName("empty")
        self.empty.setWordWrap(True)
        self.empty.setAlignment(Qt.AlignCenter)
        ev.addWidget(self.empty)
        ev.addStretch()
        self.stack.addWidget(empty_wrap)
        v.addWidget(self.stack, 1)
        self._rebuild_row()

    # Queries ------------------------------------------------------------------

    def docked_ids(self) -> List[int]:
        """Return the X window IDs held by the page."""
        return list(self._docked)

    def docked(self, wid: int) -> Optional[Docked]:
        """Return the record of a docked window, or None."""
        return self._docked.get(wid)

    def is_known(self, wid: int) -> bool:
        """Return whether a window is docked or being docked."""
        return wid in self._docked or wid in self._pending

    def _title(self, xw: XWindow, launch_uid: str) -> str:
        owner = self._launch_name(launch_uid) if launch_uid else "terminal"
        return f"{xw.label} · {owner}"

    # Docking ----------------------------------------------------------------

    def request_dock(self, xw: XWindow, launch_uid: str) -> None:
        """Ask the window manager to release a window, then dock it."""
        if self.is_known(xw.wid) or self._xcb is None:
            return
        try:
            self._xcb.withdraw(xw.wid)
        except OSError as exc:
            self.dock_failed.emit(xw.wid, xw.label, str(exc))
            return
        self._offers.pop(xw.wid, None)
        self._pending[xw.wid] = [xw, launch_uid, time.monotonic(), 0]
        self._pending_timer.start()
        self._rebuild_row()

    def _poll_pending(self) -> None:
        for wid, entry in list(self._pending.items()):
            xw, uid, since, _seen = entry
            state = self._released(wid)
            entry[3] = entry[3] + 1 if state else 0
            if state is None:
                del self._pending[wid]
            elif entry[3] >= 2:
                # Released on two checks in a row: the window manager is done.
                del self._pending[wid]
                if not self._embed(xw, uid):
                    self._restore(wid)
                    self.dock_failed.emit(wid, xw.label, "Qt could not take the window")
            elif time.monotonic() - since > DOCK_RELEASE_TIMEOUT_S:
                del self._pending[wid]
                self._restore(wid)
                self.dock_failed.emit(wid, xw.label, "the window manager did not release it")
        if not self._pending:
            self._pending_timer.stop()
        self._rebuild_row()

    def _embed(self, xw: XWindow, launch_uid: str) -> bool:
        """Reparent a released window into a new sub-tab and show it."""
        host = _Host(self._xcb, xw.wid, self.stack)
        self.stack.addWidget(host)
        title = self._title(xw, launch_uid)
        self._docked[xw.wid] = Docked(xw, launch_uid, title, host)
        # Current first: the host gets its final size before the window moves in.
        self.stack.setCurrentWidget(host)
        host.embed()
        self.select(xw.wid)
        self.docked_window.emit(xw.wid, title)
        return True

    def select(self, wid: int) -> None:
        """Show a docked window and give it the keyboard."""
        d = self._docked.get(wid)
        if d is None:
            return
        self._current = wid
        self.stack.setCurrentWidget(d.host)
        self._rebuild_row()
        self.activate()

    def activate(self) -> None:
        """Pass the keyboard focus to the window on show (X11 has no click-to-focus here)."""
        d = self._docked.get(self._current) if self._current else None
        if d is not None and self.isVisible():
            d.host.give_focus()

    def undock(self, wid: int) -> None:
        """Return a window to the desktop, where the window manager frames it again."""
        d = self._docked.pop(wid, None)
        if d is None:
            return
        d.host.release()
        self._drop(d)
        # Listed unticked at once, before the next scan finds it again.
        self._offers[wid] = (d.xw, d.launch_uid)
        self._rebuild_row()
        self.undocked.emit(wid)

    def taken_back(self, wid: int) -> bool:
        """Forget a docked window that the window manager manages again.

        It is no longer in its host, so the host goes without releasing it.
        Returns whether it may be docked again: after DOCK_MAX_ESCAPES it is
        left on the desktop.
        """
        d = self._docked.pop(wid, None)
        if d is not None:
            self._drop(d)
        self._escapes[wid] = self._escapes.get(wid, 0) + 1
        self._rebuild_row()
        return self._escapes[wid] <= DOCK_MAX_ESCAPES

    def remove(self, wid: int) -> None:
        """Forget a window whose process or X window is gone."""
        d = self._docked.pop(wid, None)
        if d is not None:
            self._drop(d)
        self._offers.pop(wid, None)
        self._rebuild_row()

    def undock_all(self) -> None:
        """Return every window to the desktop, before this window closes.

        Destroying this window would otherwise destroy the docked windows
        with it, and an RViz started from a terminal would lose its window.
        """
        for wid in list(self._docked):
            self.undock(wid)
        for wid in list(self._pending):
            self._restore(wid)
        self._pending.clear()

    def _restore(self, wid: int) -> None:
        """Map a window taken from the window manager but not docked."""
        if self._xcb is not None:
            self._xcb.map_window(wid)

    def _drop(self, d: Docked) -> None:
        self.stack.removeWidget(d.host)
        d.host.hide()
        d.host.deleteLater()
        if self._current == d.xw.wid:
            self._current = None
            if self._docked:
                self.select(next(reversed(self._docked)))
        if not self._docked:
            self.stack.setCurrentIndex(0)

    # Bar ----------------------------------------------------------------------

    def show_offers(self, offers: List[Tuple[XWindow, str]]) -> None:
        """Set the windows on the desktop that can be docked: (window, launch uid)."""
        self._offers = {xw.wid: (xw, uid) for xw, uid in offers
                        if xw.wid not in self._docked and xw.wid not in self._pending}
        self._rebuild_row()

    def _entries(self) -> List[Tuple[int, str, str, XWindow]]:
        """Return (wid, state, title, window): docked, then pending, then on the desktop."""
        out = [(wid, "docked", d.title, d.xw) for wid, d in self._docked.items()]
        out += [(wid, "pending", self._title(xw, uid), xw)
                for wid, (xw, uid, _t, _n) in self._pending.items()]
        out += [(wid, "desktop", self._title(xw, uid), xw)
                for wid, (xw, uid) in self._offers.items()]
        return out

    def _rebuild_row(self) -> None:
        entries = self._entries()
        key = (tuple((wid, st, title) for wid, st, title, _x in entries), self._current)
        if key == self._row_key:
            return
        self._row_key = key
        while self._row.count() > 1:
            item = self._row.takeAt(0)
            if item.widget() is not None:
                item.widget().hide()
                item.widget().deleteLater()
        for i, (wid, st, title, xw) in enumerate(entries):
            self._row.insertWidget(i, self._chip(wid, st, title, xw))
        self.empty.setVisible(not self._docked)

    def _chip(self, wid: int, state: str, title: str, xw: XWindow) -> QWidget:
        chip = QFrame()
        chip.setObjectName("dockChip")
        h = QHBoxLayout(chip)
        h.setContentsMargins(*margins(6, 0, 0, 0))
        h.setSpacing(px(4))
        tick = QCheckBox()
        tick.setChecked(state != "desktop")
        tick.setEnabled(state != "pending")
        tick.setToolTip(_TICK_TIP)
        tick.setCursor(Qt.PointingHandCursor)
        tick.toggled.connect(lambda on, w=wid, k=xw.kind: self._on_tick(w, k, on))
        h.addWidget(tick)
        name = QPushButton(title if state != "pending" else f"{title} …")
        name.setObjectName("filterSeg")
        name.setCheckable(True)
        name.setChecked(wid == self._current)
        name.setEnabled(state == "docked")
        name.setCursor(Qt.PointingHandCursor)
        name.setToolTip(f"{xw.title or xw.wm_class} (PID {xw.pid})")
        name.clicked.connect(lambda _ck, w=wid: self.select(w))
        h.addWidget(name)
        return chip

    def _on_tick(self, wid: int, kind: str, on: bool) -> None:
        if kind:
            self.dock_preference.emit(kind, on)
        if on:
            entry = self._offers.get(wid)
            if entry is not None:
                self.request_dock(*entry)
            self.dock_requested.emit(wid)
        else:
            self.undock(wid)

    def showEvent(self, event) -> None:  # noqa: N802 - Qt API
        """Give the keyboard to the window shown when the tab opens."""
        super().showEvent(event)
        self.activate()
