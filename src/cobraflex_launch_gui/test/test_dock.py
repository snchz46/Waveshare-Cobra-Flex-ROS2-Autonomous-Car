"""Unit tests of the window finder of the Views tab, on recorded xprop output."""

from cobraflex_launch_gui.dock import (
    candidates,
    is_dockable,
    owner_launch,
    parse_client_list,
    parse_props,
    parse_root_children,
    parse_tree_state,
    parse_wm_state,
    WindowFinder,
    XWindow,
)

RVIZ_PROPS = """_NET_WM_PID = 4321
WM_CLASS = "rviz2", "rviz2"
_NET_WM_NAME = "mapping.rviz* - RViz"
WM_NAME = "mapping.rviz* - RViz"
_NET_WM_WINDOW_TYPE = _NET_WM_WINDOW_TYPE_NORMAL
WM_TRANSIENT_FOR:  not found.
"""

DIALOG_PROPS = """_NET_WM_PID = 4321
WM_CLASS = "rviz2", "rviz2"
_NET_WM_NAME = "Save config?"
_NET_WM_WINDOW_TYPE = _NET_WM_WINDOW_TYPE_DIALOG, _NET_WM_WINDOW_TYPE_NORMAL
WM_TRANSIENT_FOR = window id # 0x2200003
"""

XWININFO = """
xwininfo: Window id: 0x1e6 (the root window) (has no name)

  Root window id: 0x1e6 (the root window) (has no name)
  Parent window id: 0x0 (none)
     2 children:
     0x200002 "mapping.rviz - RViz": ("rviz2" "rviz2")  1200x800+0+0  +0+0
     0x400001 (has no name): ()  1x1+-1+-1  +-1+-1
"""


def test_client_list_and_its_absence():
    text = "_NET_CLIENT_LIST: window id # 0x2c00003, 0x2a00003, 0x3a00004\n"
    assert parse_client_list(text) == [0x2c00003, 0x2a00003, 0x3a00004]
    assert parse_client_list("_NET_CLIENT_LIST:  not found.\n") is None


def test_root_children_without_window_manager():
    assert parse_root_children(XWININFO) == [0x200002, 0x400001]


def test_props_of_rviz_and_of_its_dialog():
    w = parse_props(0x2200003, RVIZ_PROPS)
    assert (w.pid, w.wm_class, w.title) == (4321, "rviz2", "mapping.rviz* - RViz")
    assert w.types == ["NORMAL"] and not w.transient
    assert w.app == "RViz" and w.label == "RViz"
    d = parse_props(0x2200010, DIALOG_PROPS)
    assert d.transient and "DIALOG" in d.types
    assert is_dockable(w, own_pid=1000) and not is_dockable(d, own_pid=1000)


def test_title_falls_back_to_wm_name():
    w = parse_props(1, '_NET_WM_PID = 7\nWM_NAME = "Gazebo Sim"\n')
    assert w.title == "Gazebo Sim" and w.app == "Gazebo"


def test_not_dockable_own_splash_or_without_pid():
    assert not is_dockable(XWindow(1, pid=1000), own_pid=1000)
    assert not is_dockable(XWindow(1, pid=5, types=["SPLASH"]), own_pid=1000)
    assert not is_dockable(XWindow(1, pid=0), own_pid=1000)
    assert is_dockable(XWindow(1, pid=5), own_pid=1000)


def _tree(table):
    return lambda pid: table.get(pid)


def test_owner_by_session_and_by_ancestors():
    # rviz2 (pid 30) in the session of the launch (sid 10); a gz sim GUI
    # (pid 41) that started a session of its own under ruby (pid 40).
    table = {30: (10, 10), 40: (10, 10), 41: (40, 41), 50: (2, 50)}
    launches = {10: "cobraflex/gazebo"}
    assert owner_launch(30, launches, _tree(table)) == "cobraflex/gazebo"
    assert owner_launch(41, launches, _tree(table)) == "cobraflex/gazebo"
    assert owner_launch(50, launches, _tree(table)) == ""
    assert owner_launch(99, launches, _tree(table)) == ""


def test_candidates_dock_launch_windows_and_offer_terminal_ones():
    table = {30: (10, 10), 60: (5, 5), 70: (5, 5), 80: (5, 5)}
    launch_window = XWindow(1, pid=30, wm_class="rviz2", title="RViz")
    terminal_rviz = XWindow(2, pid=60, wm_class="rviz2", title="RViz")
    browser = XWindow(3, pid=70, wm_class="firefox", title="Docs")
    other_user = XWindow(4, pid=80, wm_class="rviz2", title="RViz")
    out = candidates([launch_window, terminal_rviz, browser, other_user], own_pid=1000,
                     launch_pids={10: "cobraflex/mapping"}, parent_of=_tree(table),
                     user_of=lambda pid: pid != 80)
    assert [(w.wid, uid) for w, uid in out] == [(1, "cobraflex/mapping"), (2, "")]


def test_finder_without_window_manager_keeps_mapped_windows_and_caches():
    calls = []
    # 0x200002 is RViz; 0x400001 an unmapped helper; 0x500001 a mapped
    # window whose PID is not set yet.
    tree = XWININFO + '     0x500001 "starting": ()  640x480+0+0  +0+0\n'

    def run(argv):
        calls.append(argv)
        if argv[:2] == ["xprop", "-root"]:
            return 0, "_NET_CLIENT_LIST:  not found.\n"
        if argv[:2] == ["xwininfo", "-root"]:
            return 0, tree
        if argv[0] == "xwininfo":
            mapped = argv[-1] in (hex(0x200002), hex(0x500001))
            return 0, "  Map State: " + ("IsViewable" if mapped else "IsUnMapped") + "\n"
        if hex(0x200002) in argv:
            return 0, RVIZ_PROPS
        return 0, "WM_CLASS:  not found.\n"

    finder = WindowFinder(run)
    assert [w.wid for w in finder.windows()] == [0x200002, 0x500001]
    n = len(calls)
    finder.windows()
    # RViz is cached; the window without a PID is checked and read again.
    again = [c[-1] if c[0] == "xwininfo" else c[c.index("-id") + 1]
             for c in calls[n:] if "-id" in c]
    assert hex(0x200002) not in again
    assert again.count(hex(0x500001)) == 2


def test_unavailable_outside_x11():
    assert "X11" in WindowFinder.unavailable_reason("wayland")


def test_kind_keeps_rviz_and_gazebo_together_and_debug_windows_apart():
    assert XWindow(1, wm_class="rviz2", title="/x/mapping.rviz* - RViz").kind == "RViz"
    assert XWindow(2, title="Gazebo Sim").kind == "Gazebo"
    assert XWindow(3, wm_class="python3", title="Lane Overlay").kind == "Lane Overlay"
    assert XWindow(4, title="Joint State Publisher").kind == "Joint State Publisher"


def test_dock_choice_is_kept_in_the_state_file(tmp_path):
    from cobraflex_launch_gui.state import UserState

    state = UserState(tmp_path / "state.json")
    assert state.dock_choice("Joint State Publisher") is None and state.auto_dock
    state.set_dock_choice("Joint State Publisher", False)
    state.set_auto_dock(False)
    again = UserState(tmp_path / "state.json")
    assert again.dock_choice("Joint State Publisher") is False and not again.auto_dock


TREE = """
  Root window id: 0x551 (the root window) (has no name)
  Parent window id: {parent}
  Map State: {state}
"""


def test_tree_state_and_wm_state():
    assert parse_tree_state(TREE.format(parent="0x551 (the root window)", state="IsUnMapped")) \
        == (True, False)
    assert parse_tree_state(TREE.format(parent='0x601d1b "RViz"', state="IsViewable")) \
        == (False, True)
    assert parse_wm_state("WM_STATE:\n\t\twindow state: Withdrawn\n\t\ticon window: 0x0") \
        == "Withdrawn"
    assert parse_wm_state("WM_STATE:  not found.") is None


def test_released_only_once_the_window_manager_has_let_go():
    answers = {}

    def run(argv):
        if argv[0] == "xwininfo":
            return 0, TREE.format(parent=answers["parent"], state=answers["map"])
        return 0, answers["wm_state"]

    finder = WindowFinder(run)
    # Still in the frame of the window manager.
    answers.update(parent='0x601d1b "RViz"', map="IsUnMapped",
                   wm_state="WM_STATE:\n\t\twindow state: Normal")
    assert finder.withdrawn(1) is False
    # Under the root but WM_STATE not yet Withdrawn: the window manager is busy.
    answers.update(parent="0x551 (the root window)")
    assert finder.withdrawn(1) is False
    answers.update(wm_state="WM_STATE:\n\t\twindow state: Withdrawn")
    assert finder.withdrawn(1) is True
    # Without a window manager there is no WM_STATE at all.
    answers.update(wm_state="WM_STATE:  not found.")
    assert finder.withdrawn(1) is True
