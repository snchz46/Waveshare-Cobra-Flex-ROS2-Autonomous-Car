"""Find the windows that RViz, Gazebo and rqt open, to dock them as tabs.

On X11 a window of another process can be reparented into the native
window of a Qt widget (views_page.py): it keeps being drawn and fed with
input by its own process, but sits in a tab of this window. Xcb does the
reparenting, mapping and resizing itself. QWindow.fromWinId with
QWidget.createWindowContainer is not used: Qt hides (unmaps) the foreign
window when such a QWindow is destroyed, and two of them for one window
interfere, so that a window docked, undocked and docked again vanished.

This module finds the candidates with xprop and xwininfo (x11-utils): the
client list of the window manager (_NET_CLIENT_LIST), or the children of
the root window when no window manager runs, and per window its PID
(_NET_WM_PID), class, title, type and WM_TRANSIENT_FOR. Dialogs, splash
screens and other transient windows stay on the desktop.

A window that the window manager handles must first be taken from it: Xcb
withdraws it as ICCCM 4.1.4 prescribes for a client (unmap, then a synthetic
UnmapNotify to the root). The window manager then removes its frame and
puts it back under the root, unmapped, where it can be reparented. Reparenting
a managed window directly fails: the window manager takes the reparenting
for a withdrawal and moves the window back to the root, outside the tab.

Wayland has no such reparenting; there the windows stay separate. The
parsing and the matching of a window to a launch are Qt-free and testable
without a display.
"""

import ctypes
from dataclasses import dataclass, field
import os
import re
import shutil
import struct
import subprocess
from typing import Callable, Dict, Iterable, List, Optional, Tuple

#: Window types that are never docked. A window without _NET_WM_WINDOW_TYPE
#: counts as normal.
_SKIP_TYPES = {"DIALOG", "SPLASH", "UTILITY", "TOOLBAR", "MENU", "DROPDOWN_MENU",
               "POPUP_MENU", "TOOLTIP", "NOTIFICATION", "DOCK", "DESKTOP", "COMBO", "DND"}

#: Applications offered for docking when a terminal started them, by
#: WM_CLASS or title (lower case). Windows of the launches of this window
#: are docked whatever their application.
_KNOWN_APPS = (("rviz", "RViz"), ("gz", "Gazebo"), ("gazebo", "Gazebo"), ("rqt", "rqt"))

_PROPS = ("_NET_WM_PID", "WM_CLASS", "_NET_WM_NAME", "WM_NAME", "_NET_WM_WINDOW_TYPE",
          "WM_TRANSIENT_FOR")

_HEX_ID = re.compile(r"0x[0-9a-fA-F]+")


@dataclass
class XWindow:
    """A top-level window as xprop describes it."""

    wid: int
    pid: int = 0
    wm_class: str = ""
    title: str = ""
    types: List[str] = field(default_factory=list)
    transient: bool = False

    @property
    def app(self) -> str:
        """Return RViz, Gazebo or rqt for a known application, else ""."""
        text = f"{self.wm_class} {self.title}".lower()
        for key, name in _KNOWN_APPS:
            if re.search(rf"\b{key}", text):
                return name
        return ""

    @property
    def label(self) -> str:
        """Return a short name for a tab: the application, else the title."""
        return self.app or self.title or self.wm_class or hex(self.wid)

    @property
    def kind(self) -> str:
        """Return the key under which the dock choice for this window is kept.

        RViz and Gazebo by application, whatever their configuration file;
        other windows by title ("Joint State Publisher", "Lane Overlay"), so
        that each debug window of a node keeps its own choice.
        """
        if self.app in ("RViz", "Gazebo"):
            return self.app
        return self.title or self.wm_class


def parse_client_list(text: str) -> Optional[List[int]]:
    """Parse `xprop -root _NET_CLIENT_LIST`; None without a window manager."""
    if "not found" in text or "no such atom" in text or "#" not in text:
        return None
    return [int(h, 16) for h in _HEX_ID.findall(text.split("#", 1)[1])]


def parse_root_children(text: str) -> List[int]:
    """Parse `xwininfo -root -children`: the direct children of the root."""
    out = []
    for line in text.splitlines():
        m = re.match(r"\s+(0x[0-9a-fA-F]+)\s", line)
        if m:
            out.append(int(m.group(1), 16))
    return out


def _unquote(value: str) -> List[str]:
    return re.findall(r'"((?:[^"\\]|\\.)*)"', value)


def parse_props(wid: int, text: str) -> XWindow:
    """Parse `xprop -notype -id W` for the properties in _PROPS."""
    w = XWindow(wid)
    title = ""
    for line in text.splitlines():
        name, sep, value = line.partition(" = ")
        if not sep:
            continue
        name, value = name.strip(), value.strip()
        if name == "_NET_WM_PID":
            try:
                w.pid = int(value.split(",")[0])
            except ValueError:
                pass
        elif name == "WM_CLASS":
            parts = _unquote(value)
            w.wm_class = parts[-1] if parts else ""
        elif name == "_NET_WM_NAME":
            parts = _unquote(value)
            w.title = parts[0] if parts else ""
        elif name == "WM_NAME":
            parts = _unquote(value)
            title = parts[0] if parts else ""
        elif name == "_NET_WM_WINDOW_TYPE":
            w.types = [t.strip().replace("_NET_WM_WINDOW_TYPE_", "")
                       for t in value.split(",") if t.strip()]
        elif name == "WM_TRANSIENT_FOR":
            w.transient = bool(_HEX_ID.search(value))
    w.title = w.title or title
    return w


def parse_tree_state(text: str) -> Tuple[bool, bool]:
    """Parse `xwininfo -children -stats`: (parent is the root, window is mapped)."""
    root = parent = None
    mapped = False
    for line in text.splitlines():
        line = line.strip()
        m = _HEX_ID.search(line)
        if line.startswith("Root window id:") and m:
            root = int(m.group(0), 16)
        elif line.startswith("Parent window id:") and m:
            parent = int(m.group(0), 16)
        elif line.startswith("Map State:"):
            mapped = "IsUnMapped" not in line
    return root is not None and parent == root, mapped


def parse_wm_state(text: str) -> Optional[str]:
    """Parse `xprop -notype WM_STATE`: Normal, Iconic, Withdrawn, or None without it."""
    m = re.search(r"window state:\s*(\w+)", text)
    return m.group(1) if m else None


def is_dockable(w: XWindow, own_pid: int) -> bool:
    """Return whether a window is a main window of another process."""
    if w.pid <= 0 or w.pid == own_pid or w.transient:
        return False
    return not any(t in _SKIP_TYPES for t in w.types)


def read_parent(pid: int) -> Optional[Tuple[int, int]]:
    """Return (ppid, sid) of a process from /proc, or None if it is gone."""
    try:
        with open(f"/proc/{pid}/stat") as fh:
            stat = fh.read()
        f = stat[stat.rfind(")") + 2:].split()
        return int(f[1]), int(f[3])
    except (OSError, ValueError, IndexError):
        return None


def owner_launch(pid: int, launch_pids: Dict[int, str],
                 parent_of: Callable[[int], Optional[Tuple[int, int]]] = read_parent
                 ) -> str:
    """Return the uid of the launch a process belongs to, or "".

    A launch runs in a session of its own (setsid), so its processes share
    its PID as session ID; a process that started a session of its own is
    still found through its parents.
    """
    for _ in range(64):
        if pid in launch_pids:
            return launch_pids[pid]
        info = parent_of(pid)
        if info is None:
            return ""
        ppid, sid = info
        if sid in launch_pids:
            return launch_pids[sid]
        if ppid <= 1:
            return ""
        pid = ppid
    return ""


def same_user(pid: int) -> bool:
    """Return whether a process belongs to the user of this window."""
    try:
        return os.stat(f"/proc/{pid}").st_uid == os.getuid()
    except OSError:
        return False


class WindowFinder:
    """List the top-level windows of the X display through x11-utils."""

    def __init__(self, run: Callable[[List[str]], Tuple[int, str]] = None):
        """Use run(argv) -> (returncode, stdout); subprocess by default."""
        self._run = run or _run
        self._cache: Dict[int, XWindow] = {}

    @staticmethod
    def unavailable_reason(platform: str) -> str:
        """Return why docking cannot work here, or "" when it can."""
        if platform != "xcb":
            return "Docking needs an X11 session; this one is " + (platform or "unknown")
        missing = [b for b in ("xprop", "xwininfo") if shutil.which(b) is None]
        if missing:
            return f"Docking needs {' and '.join(missing)} (package x11-utils)"
        return ""

    def windows(self) -> List[XWindow]:
        """Return the top-level windows that show now, with their properties."""
        code, out = self._run(["xprop", "-root", "-notype", "_NET_CLIENT_LIST"])
        ids = parse_client_list(out) if code == 0 else None
        if ids is None:
            # Without a window manager the root also has the windows that are
            # never shown, such as the 1 x 1 window of the OpenGL context of
            # RViz: only the mapped ones count.
            code, out = self._run(["xwininfo", "-root", "-children"])
            ids = parse_root_children(out) if code == 0 else []
            ids = [wid for wid in ids if wid in self._cache or self._viewable(wid)]
        self._cache = {wid: w for wid, w in self._cache.items() if wid in ids}
        result = []
        for wid in ids:
            w = self._cache.get(wid)
            if w is None:
                w = self.describe(wid)
                if w is None:
                    continue
                # Without a PID yet the window is still being set up; read it
                # again on the next scan.
                if w.pid:
                    self._cache[wid] = w
            result.append(w)
        return result

    def describe(self, wid: int) -> Optional[XWindow]:
        """Return the properties of one window, or None if it no longer exists."""
        code, out = self._run(["xprop", "-notype", "-id", hex(wid), *_PROPS])
        return parse_props(wid, out) if code == 0 else None

    def _viewable(self, wid: int) -> bool:
        code, out = self._run(["xwininfo", "-id", hex(wid)])
        return code == 0 and "IsViewable" in out

    def withdrawn(self, wid: int) -> Optional[bool]:
        """Return whether the window manager has released a window; None if it is gone.

        Released means unmapped, directly under the root (no frame of the
        window manager around it any more) and with WM_STATE Withdrawn or
        none: the window manager sets it last when it lets a window go, so
        that a window under the root while the window manager is still busy
        with it does not count.
        """
        code, out = self._run(["xwininfo", "-id", hex(wid), "-children", "-stats"])
        if code != 0:
            return None
        under_root, mapped = parse_tree_state(out)
        if not under_root or mapped:
            return False
        code, out = self._run(["xprop", "-notype", "-id", hex(wid), "WM_STATE"])
        if code != 0:
            return None
        return parse_wm_state(out) in (None, "Withdrawn")

    def exists(self, wid: int) -> bool:
        """Return whether a window still exists; docked windows leave the client list."""
        code, _out = self._run(["xprop", "-notype", "-id", hex(wid), "_NET_WM_PID"])
        return code == 0


class Xcb:
    """A connection of its own to the X display, for the requests Qt has no API for.

    libxcb through ctypes: errors of xcb requests arrive as events and never
    end the process, unlike those of Xlib. Requests are sent at once; a
    window that closed meanwhile only produces a BadWindow event, dropped.
    """

    _UNMAP_NOTIFY = 18
    _SUBSTRUCTURE_NOTIFY_AND_REDIRECT = (1 << 19) | (1 << 20)
    _CONFIG_X_Y_WIDTH_HEIGHT = 1 | 2 | 4 | 8
    _REVERT_TO_PARENT = 2

    class _ScreenIterator(ctypes.Structure):
        _fields_ = [("data", ctypes.POINTER(ctypes.c_uint32)), ("rem", ctypes.c_int),
                    ("index", ctypes.c_int)]

    class _Cookie(ctypes.Structure):
        _fields_ = [("sequence", ctypes.c_uint)]

    def __init__(self):
        """Connect to $DISPLAY; raise OSError when that is not possible."""
        lib = ctypes.CDLL("libxcb.so.1")
        lib.xcb_connect.restype = ctypes.c_void_p
        lib.xcb_connect.argtypes = [ctypes.c_char_p, ctypes.POINTER(ctypes.c_int)]
        lib.xcb_connection_has_error.argtypes = [ctypes.c_void_p]
        lib.xcb_get_setup.restype = ctypes.c_void_p
        lib.xcb_get_setup.argtypes = [ctypes.c_void_p]
        lib.xcb_setup_roots_iterator.restype = self._ScreenIterator
        lib.xcb_setup_roots_iterator.argtypes = [ctypes.c_void_p]
        lib.xcb_screen_next.argtypes = [ctypes.POINTER(self._ScreenIterator)]
        lib.xcb_unmap_window.argtypes = [ctypes.c_void_p, ctypes.c_uint32]
        lib.xcb_map_window.argtypes = [ctypes.c_void_p, ctypes.c_uint32]
        lib.xcb_reparent_window.argtypes = [ctypes.c_void_p, ctypes.c_uint32, ctypes.c_uint32,
                                            ctypes.c_int16, ctypes.c_int16]
        lib.xcb_configure_window.argtypes = [ctypes.c_void_p, ctypes.c_uint32, ctypes.c_uint16,
                                             ctypes.c_void_p]
        lib.xcb_set_input_focus.argtypes = [ctypes.c_void_p, ctypes.c_uint8, ctypes.c_uint32,
                                            ctypes.c_uint32]
        lib.xcb_get_input_focus.restype = self._Cookie
        lib.xcb_get_input_focus.argtypes = [ctypes.c_void_p]
        lib.xcb_get_input_focus_reply.restype = ctypes.c_void_p
        lib.xcb_get_input_focus_reply.argtypes = [ctypes.c_void_p, self._Cookie, ctypes.c_void_p]
        lib.xcb_send_event.argtypes = [ctypes.c_void_p, ctypes.c_uint8, ctypes.c_uint32,
                                       ctypes.c_uint32, ctypes.c_char_p]
        lib.xcb_flush.argtypes = [ctypes.c_void_p]
        lib.xcb_poll_for_event.restype = ctypes.c_void_p
        lib.xcb_poll_for_event.argtypes = [ctypes.c_void_p]
        self._libc = ctypes.CDLL(None)
        self._libc.free.argtypes = [ctypes.c_void_p]
        screen = ctypes.c_int(0)
        self._c = lib.xcb_connect(None, ctypes.byref(screen))
        if not self._c or lib.xcb_connection_has_error(self._c):
            raise OSError("cannot connect to the X display")
        it = lib.xcb_setup_roots_iterator(lib.xcb_get_setup(self._c))
        for _ in range(screen.value):
            lib.xcb_screen_next(ctypes.byref(it))
        #: Root window of the screen of this display.
        self.root = int(it.data[0])
        self._lib = lib

    def withdraw(self, wid: int) -> None:
        """Ask the window manager to release a top-level window (ICCCM 4.1.4)."""
        lib = self._lib
        lib.xcb_unmap_window(self._c, wid)
        event = struct.pack("<BBHIIB3x", self._UNMAP_NOTIFY, 0, 0, self.root, wid, 0)
        lib.xcb_send_event(self._c, 0, self.root, self._SUBSTRUCTURE_NOTIFY_AND_REDIRECT,
                           event.ljust(32, b"\0"))
        self._flush()

    def embed(self, wid: int, host: int, width: int, height: int) -> None:
        """Put a released window into the native window of a widget and show it."""
        self._lib.xcb_reparent_window(self._c, wid, host, 0, 0)
        self._configure(wid, 0, 0, width, height)
        self._lib.xcb_map_window(self._c, wid)
        self._flush()

    def resize(self, wid: int, width: int, height: int) -> None:
        """Fit an embedded window to its widget."""
        self._configure(wid, 0, 0, width, height)
        self._flush()

    def release(self, wid: int, x: int, y: int) -> None:
        """Return an embedded window to the root, where the window manager frames it.

        Unmapped first, so that mapping it under the root goes to the window
        manager as a new window. The round trip at the end makes sure that the
        X server has moved the window before this process destroys the widget
        that held it: destroying a window destroys its children.
        """
        lib = self._lib
        lib.xcb_unmap_window(self._c, wid)
        lib.xcb_reparent_window(self._c, wid, self.root, x, y)
        lib.xcb_map_window(self._c, wid)
        self._sync()

    def map_window(self, wid: int) -> None:
        """Map a window, for one released by the window manager but not embedded."""
        self._lib.xcb_map_window(self._c, wid)
        self._flush()

    def focus(self, wid: int) -> None:
        """Give the keyboard to a window."""
        self._lib.xcb_set_input_focus(self._c, self._REVERT_TO_PARENT, wid, 0)
        self._flush()

    def _configure(self, wid: int, x: int, y: int, width: int, height: int) -> None:
        values = (ctypes.c_uint32 * 4)(x & 0xFFFFFFFF, y & 0xFFFFFFFF,
                                       max(1, width), max(1, height))
        self._lib.xcb_configure_window(self._c, wid, self._CONFIG_X_Y_WIDTH_HEIGHT, values)

    def _flush(self) -> None:
        self._lib.xcb_flush(self._c)
        self._drain()

    def _sync(self) -> None:
        reply = self._lib.xcb_get_input_focus_reply(
            self._c, self._lib.xcb_get_input_focus(self._c), None)
        if reply:
            self._libc.free(reply)
        self._drain()

    def _drain(self) -> None:
        # Errors of requests on windows that closed meanwhile arrive as events.
        while True:
            ev = self._lib.xcb_poll_for_event(self._c)
            if not ev:
                break
            self._libc.free(ev)


def _run(argv: List[str]) -> Tuple[int, str]:
    try:
        p = subprocess.run(argv, capture_output=True, text=True, timeout=2)
        return p.returncode, p.stdout
    except (OSError, subprocess.TimeoutExpired):
        return 1, ""


def candidates(windows: Iterable[XWindow], own_pid: int, launch_pids: Dict[int, str],
               parent_of: Callable[[int], Optional[Tuple[int, int]]] = read_parent,
               user_of: Callable[[int], bool] = same_user
               ) -> List[Tuple[XWindow, str]]:
    """Return (window, launch uid) for the windows that can be docked.

    The uid is "" for a known application (RViz, Gazebo, rqt) that this
    window did not start: it is offered for docking, not docked on its own.
    """
    out = []
    for w in windows:
        if not is_dockable(w, own_pid):
            continue
        uid = owner_launch(w.pid, launch_pids, parent_of)
        if uid or (w.app and user_of(w.pid)):
            out.append((w, uid))
    return out
