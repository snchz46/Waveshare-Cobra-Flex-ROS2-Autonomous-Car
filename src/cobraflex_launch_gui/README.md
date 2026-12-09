# cobraflex_launch_gui

Qt window to launch and observe the stack: it lists the launch files of all
active workspaces, edits their arguments, starts and stops them with a log
panel per launch, and draws the ROS graph (nodes and topics) and the TF tree
live. It also starts the layers of the robot in order, records topics with
`ros2 bag`, lists the ROS 2 and Gazebo processes still alive, including
those that earlier runs left behind, and holds the RViz, Gazebo and rqt
windows of its launches as tabs.

```bash
ros2 run cobraflex_launch_gui launch_gui
```

| Option | Effect |
| --- | --- |
| `--all` | Also includes the packages of `/opt/ros` |
| `--workspace PATH` | Searches `PATH/src` instead of the ament index |
| `--mock` | Simulates runs, graph and TF; starts no process |
| `--density touch` | Touch mode for the screen of the car (see [Touch screen](#touch-screen)) |
| `--scale F` | Size factor of the density (touch: 1.25; desktop: 1.0) |
| `--fullscreen` | Full screen; F11 toggles it and the **Quit** button closes the window |

`COBRAFLEX_GUI_DENSITY` and `COBRAFLEX_GUI_SCALE` set the default of
`--density` and `--scale`, for example in a desktop shortcut on the Jetson.

## Tabs

| Tab | Content |
| --- | --- |
| **Launches** | One card per launch file: description, state, PID, uptime. The arrow expands the equivalent `ros2 launch` command, the arguments and the presets. The lower panel shows the output of the selected launch, filtered by level and text; **Hide** collapses it and the **Logs** button of a card opens it again |
| **ROS Graph** | Nodes and topics of the live graph. A click on an element highlights its connections and shows the publishers, subscribers, types and the corresponding `ros2 node info`, `ros2 topic echo` and `ros2 topic hz` commands. The −, + and **Fit** buttons in the corner of the drawing set the zoom, as do the wheel and a double click |
| **TF Tree** | Frames received on `/tf` and `/tf_static`, with the rate of each transform and a diagnosis at the bottom |
| **System** | Topic recorder and live instances (see [System tab](#system-tab)) |
| **Views** | The windows of the launches (RViz, Gazebo, debug windows), docked as tabs or left on the desktop with a tick (see [Views tab](#views-tab)) |

On its right, the header shows the warnings (orphaned processes, mock mode),
the voltage of the motor battery, the number of running launches and
**Stop motion** (see [Robot controls](#robot-controls)).

A footer under every tab credits the author and shows the version of the
package and its licence. On the touch screen the same lines close the list of
launches instead, so that they take no height from the 600 px of the screen.

Graph colours: an amber topic has no publisher or no subscriber; a red node
shares its name with another node. In the TF tree, red marks a frame with more
than one parent and amber a transform not updated for more than 2 s. The
diagnosis also reports whether the frames form several separate trees.

`/clock`, `/tf` and `/tf_static` are hidden in the graph by default: in
simulation almost every node subscribes to `/clock`, and the drawing collapses
onto two central nodes. The corresponding check box shows them.

## Discovery

Launch files are read from the ament index of the active workspaces
(`<prefix>/share/<package>/launch/`), without those of `/opt/ros`. The list
therefore holds exactly the launch files that `ros2 launch` can run. An overlay
such as `~/lab_ws` appears as soon as it has been built and sourced; a new
launch file needs `colcon build` before it appears, as on the command line.

## Arguments

Arguments are read from the launch file itself without running it: the AST of
a Python file (`DeclareLaunchArgument`), the top-level `<arg>` elements of an
XML file and the `arg` entries of a YAML file.

- The declared help text of each argument appears below its field.
- Only modified arguments (mark `~`) are passed as `key:=value`.
- An argument without `default_value` is mandatory; the launch does not start
  while it is empty.
- A computed default value (a substitution or a variable) is not known in
  advance. The field appears empty, with the expression as a placeholder; empty
  means that the value of the launch file applies.

## Metadata and presets

[`config/launches.yaml`](config/launches.yaml) provides the description, filter
tags (`Sim`, `Hardware`, `RL`, `Lab`, `Tools`), favourites and presets of the
launch files of the repository, and `moves_robot` for those that move the car
on their own (`cobraflex_automatic`, `cobraflex_lane_keeper`,
`deploy_cobraflex`). Without an entry, the description is the first sentence of
the docstring or of the first comment, and the tag is `Other`. The metadata
only refine declared arguments (options, help text and the `step` of the − and
+ buttons); an outdated entry cannot add an argument that the file does not
declare.

`layer` places a launch of the physical robot in its layer, in start order:
1 bringup (`cobraflex_bringup`, and its parts `cobraflex_description` and
`cobraflex_driver`), 2 sensors (`cobraflex_sensors`), 3 application
(`cobraflex_automatic`, `cobraflex_lane_keeper`, `cobraflex_mapping`,
`object_detection`). The list shows these launches in the sections
**Layer 1 · Bringup**, **Layer 2 · Sensors** and **Layer 3 · Application**,
before the package sections, instead of under their package; the touch
detail adds the layer to the tag line.

The `cobraflex_lab` packages get the `Lab` tag.

Per-user data, in `~/.config/cobraflex_launch_gui/`:

| File | Content |
| --- | --- |
| `state.json` | Favourites, presets saved with **+ Save current** (right click to delete) and the dock choices of the Views tab |
| `launches.yaml` | Same format as `config/launches.yaml`; its entries take precedence |

## Run in order

Three fields of `launches.yaml` describe how the launches of the robot depend
on each other:

| Field | Meaning |
| --- | --- |
| `requires` | Launches that must run first; `"a \| b"` accepts either |
| `conflicts` | Launches that cannot run at the same time; checked in both directions |
| `ready_topics` | Topics that need a publisher before the next launch of a sequence starts |

Two conflicts need no declaration: two launches with `moves_robot` (both
publish `/cmd_vel`) and two launches that start Gazebo. Whether a launch starts
Gazebo is read from the file, as an include of `gz_sim.launch.py`,
`gazebo.launch.py` or `gazebo_mesh.launch.py`; `starts_gazebo` overrides the
detection.

When **Run** finds a requirement missing, a conflict running or, for a launch
that starts Gazebo, Gazebo processes left over from earlier runs (orphaned or
started from a terminal), a dialog lists them and offers three choices:

- **Run in order** stops the conflicts, kills the leftover Gazebo processes,
  starts each missing requirement and waits until it is ready, then starts the
  launch. A requirement is ready once it has run for 2 s and every one of its
  `ready_topics` has a publisher; the sequence gives up after 60 s per step.
- **Run anyway** starts the launch as it is.
- **Cancel** starts nothing.

For example, `cobraflex_mapping` with nothing running starts
`cobraflex_bringup` and waits for `/cobraflex/battery`, which only appears once
the serial port has opened, then `cobraflex_sensors` until `/scan` and
`/zed/zed_node/odom` have a publisher, and then the mapping. Each step is
reported in a notification. A step that fails ends the sequence and leaves
running what has already started; **Stop** of a launch of the sequence, or
**Stop all**, cancels it.

## Stopping processes

Each launch starts in a session of its own (`setsid`). **Stop** sends SIGINT to
its whole process group, the same signal as Ctrl-C in a terminal. Processes
that leave the group (`gz sim` calls `setsid()`) are found in `/proc` and
receive the signal separately. If anything is still alive after 8 s, the window
sends SIGTERM, and SIGKILL 3 s later. `ros2 launch` escalates earlier on its
own (SIGTERM after 5 s); the deadline of the window is only a fallback.

A launch can also end without **Stop**: closing the Gazebo window ends
`gazebo.launch.py`. `ros2 launch` then signals only its direct children, and
the `gz sim` server behind its `sh` and `ruby` wrappers keeps running. The
processes still in the group 3 s after `ros2 launch` has exited therefore
receive SIGTERM, and SIGKILL 3 s later.

Closing the window with launches running asks for confirmation and stops all of
them. Ctrl-C in the terminal that started the window has the same effect:
otherwise the launches, which run in sessions of their own, would keep running.

A process that exits with an error while the launch is still active is flagged
on the card ("1 process(es) died") together with the last error line.

## Robot controls

**Battery.** The header shows the voltage published by the serial driver on
`/cobraflex/battery`. The pack measures 12.6 V when full; at 10.5 V or less
the indicator turns amber and reads `low`, the point at which
[docs/3_ROBOT_OPERATION.md](../../docs/3_ROBOT_OPERATION.md) asks for a
recharge. Without a reading for 5 s the indicator is hidden: the driver is not
running or the robot is not reachable.

**Stop motion.** The red button, always visible, stops every running launch
with `moves_robot` and publishes zero velocities on `/cmd_vel` every 100 ms
until those launches have exited (at least 1.5 s, at most 10 s). Layers 1 and
2 keep running, so the next application starts without bringing the robot up
again. If another node still publishes on `/cmd_vel` afterwards, for example
a teleoperation started from a terminal, a notification names it.

Stop motion is not an emergency stop: it depends on the window, on ROS and on
the Wi-Fi link to the Jetson. The driver also stops the motors on its own
0.5 s after the last `/cmd_vel` (`cmd_timeout`). Lifting the robot and
switching off the chassis remain the stops that depend on no software
([safety rules](../../docs/3_ROBOT_OPERATION.md#10-safety-rules)).

## System tab

**Recorder.** The buttons at the top choose a set of topics and **Record**
runs `ros2 bag record` with it. Each recording is written to a new directory,
`~/bags/<date>_<time>_<set>`; `COBRAFLEX_BAG_DIR` changes the parent
directory. While it runs, the tab shows its duration, size and path; **Stop**
sends SIGINT, like Ctrl-C, so that `ros2 bag` closes the file properly.
Closing the window also stops the recordings. The sets are the `recordings`
entries of `launches.yaml`: a name, a help line and either a list of `topics`
or `all: true` (`ros2 bag record -a`). A `recordings` list in the per-user
file replaces that of the package.

**Live instances.** The tab lists the ROS 2 and Gazebo processes of the
current user, read from `/proc` and grouped by instance: a `ros2 launch`,
`ros2 run` or `ros2 bag` command, a `gz sim` server or client, RViz, or a node
without a parent of these kinds. Each instance shows its PID, age, CPU use
and processes, and a badge with its origin:

| Badge | Origin | Action |
| --- | --- | --- |
| `ORPHAN` | Its parent has exited and it now hangs from `systemd` or `init`; nothing will stop it | **Kill** |
| `TERMINAL` | Started outside this window, from a terminal or another program | **Kill** |
| `THIS WINDOW` | A launch or recording of this window | **Stop**, as on its card |
| `DAEMON` | The `ros2` CLI daemon, harmless | None |

**Kill** sends SIGTERM to every process of the instance and SIGKILL 3 s later
to those still alive; orphaned `gz sim` servers often ignore SIGTERM.
**Kill orphans** does the same with every orphan at once. Both ask for
confirmation first.

An orphaned `gz sim` server keeps its simulation running, and its Gazebo
topics and services mix with those of the next Gazebo launch, which then
starts with errors. The window therefore checks for orphans every 5 s, also
while another tab is open (every 2 s while the System tab is visible), and
shows an amber `N orphan(s)` badge in the header, with `Gazebo` when one of
them is a Gazebo process. A click on the badge opens the System tab.

## Views tab

Ten launch files of the repository open RViz, the Gazebo launches also open
the Gazebo window, and nodes such as `joint_state_publisher_gui` or the lane
keeper open windows of their own. On X11 these windows can sit in tabs of
the Views tab instead of beside the launch manager: their programs keep
drawing them and receiving their input, the tab only gives them a place.

The bar of the tab lists the windows of the launches, each with a tick:

| Element | Effect |
| --- | --- |
| Tick on | The window sits in a tab; its name shows it, for example `RViz · cobraflex_mapping` |
| Tick off | The window stays on the desktop, framed by the window manager |
| Choice per kind | A tick also applies to the next windows of the same kind: RViz and Gazebo by application, other windows by title (`Joint State Publisher`, `Lane Overlay`). Kept in `state.json` |
| **Dock new windows** | Default for the kinds without a choice of their own |

RViz, Gazebo and rqt started from a terminal are listed with the tick off
and can be docked as well. When a window is docked, the launch manager
switches to the Views tab. Only main windows are docked; dialogs, such as
the question of RViz about saving its configuration, stay on the desktop.
A tab closes when its program exits, for example when its launch stops.
Closing the launch manager returns the windows started from a terminal to
the desktop.

Docking first takes a window from the window manager (an ICCCM withdrawal)
and reparents it once the window manager has released it; a new window
shows on the desktop for up to half a second before it is docked. Without
that step the window manager takes the reparenting for a withdrawal and
puts the window back on the desktop. The windows are found with `xprop`
and `xwininfo` (package `x11-utils`, installed with the Ubuntu desktop):
the PID of each window shows which launch opened it. A Wayland session
cannot dock windows; the tab then says so and the windows open separately.
On Ubuntu, the X11 session is chosen at the login screen ("Ubuntu on Xorg").

## Shortcuts

| Key | Action |
| --- | --- |
| `Ctrl+K` | Command palette: start or stop a launch by name (also the **Search** button) |
| `/` | Search the list of launches |
| `Ctrl+R` / `Ctrl+E` | Start / stop the selected launch |
| `Ctrl+1` .. `Ctrl+5` | Switch tab |
| `F11` | Full screen |

## Appearance

Colours and fonts are in [`theme.py`](cobraflex_launch_gui/theme.py) and are
the same in both densities. The palette comes from the materials of the car
with the V4.1 body: the grey of the PLA lid is the background, the white of the
shell the panels, the black of the wheels and sensors the text and the
selection, and the grey of the aluminium chassis the secondary text.
`style.qss` is a template that reads the colours as `${c_*}` and the fonts as
`${font_ui}` and `${font_mono}`; the graph, the log panel and the HTML of the
widgets read the same values.

| Colour | Use |
| --- | --- |
| Signal red (`c_signal`) | Single accent: active tab, **Stop**, **Stop all**, **Stop motion** (filled), failures |
| Green (`c_go`) | **Run** and **Retry** |
| Black (`c_tyre`) | Text, selection, active filters, command and log panels |
| Amber (`c_amber`) | Warnings: mock mode, `ROS_DOMAIN_ID`, orphaned processes, low battery, stop in progress, topics without publisher or subscriber, stale transforms |

No other element carries colour, and every state also carries a word
(`running`, `stopping…`, `failed`), so the window reads without colour vision.
Text keeps a contrast of at least 4.5:1 on the background and on the panels.

The icons (Run, Stop, Restart, Logs, search, favourites) are drawn with
QPainter in [`icons.py`](cobraflex_launch_gui/icons.py). The Unicode symbols
they replace change shape with the installed fonts and differ between the PC
and the Jetson. A running launch is shown by a stretch of black track whose
dashed line moves forward; while the launch stops, the line stands still and
turns amber.

The interface font is Atkinson Hyperlegible (Braille Institute, OFL licence),
designed for low vision, which tells I, l and 1 apart. Its files are not part
of the repository: `.ttf` or `.otf` files copied into
`cobraflex_launch_gui/fonts/` are registered when the window starts, with the
same effect as the font installed on the system. Without them, the window uses
Ubuntu, present on the desktop of the lab PCs and of the Jetson.

## Touch screen

`--density touch` adapts the window to the touch screen of the car, a Joy-IT
RB-LCD7-2: 7", 1024x600 px over 154.21 x 85.92 mm, about 0.15 mm per pixel.
The sizes in `style.qss` are in density-independent pixels (dp) and
`density.py` converts them: the touch density multiplies by 1.25, so a 50 dp
control measures about 9 mm, the usual minimum for a finger, and an 820x480 dp
window fills the whole screen. The factor is applied inside the window and not
with `QT_SCALE_FACTOR`, which with fractional values draws uneven one-pixel
lines in Qt 5.

```bash
ros2 run cobraflex_launch_gui launch_gui --density touch --fullscreen
```

Without `--fullscreen`, the touch density opens the window maximised.

| Change | Reason |
| --- | --- |
| Controls from 44 to 50 dp and text from 12 to 22 dp | Touch size. `style_touch.qss` fixes the height of the controls whose height follows their content in `style.qss` |
| List of launches on the left and detail of the selected one on the right (`touch_page.py`) | The cards left room for two or three launches and opened the arguments inside the card. A row only selects; the action button is next to the name, and arguments, output and command are tabs of the detail |
| Single-choice filter: All, Sim, Robot, RL, Tools | One tap shows the launches of the car; with the multiple-choice chips it took four |
| Arguments: buttons for an enum of up to three options and − / + for a number | Changing a value without a keyboard. The step is one unit of the last decimal of the default value, or `step` in `launches.yaml`; a number of four or more digits (baud rates, ports) stays a text field |
| Presets before the arguments | They set several values with one tap |
| Press and hold for 1 s to start a launch with `moves_robot` | An accidental tap does not set the car moving. Stopping is still one tap, and the command palette opens the detail of these launches instead of starting them |
| Header, battery, Stop all and Stop motion inside the tab bar | The screen is 600 px high. The tabs use short names, search is an icon and the count of running launches is left out |
| Warnings (`ROS_DOMAIN_ID` 0 or not set, orphans, mock mode) in a strip under the tab bar, shown only while there is one | They do not fit in the tab bar beside the tabs and the buttons |
| Scrolling by dragging with the finger (`QScroller`) | Without it, the list only scrolls with the scroll bar |
| Selection of a row on release | A drag that starts on a row does not select it |
| Graph bar without search and without the rqt_graph and RViz buttons | They need a keyboard or a window of their own |

The desktop density keeps the cards: on a large monitor they show more at once,
and the logs stay visible while arguments are edited.

According to the manufacturer, the panel is 5-point multi-touch on a PC and
single-touch on a Raspberry Pi; on the Jetson, `xinput list` shows how it
arrives. Scrolling uses the left-button gesture of `QScroller`, valid in both
cases, and the graph zoom has buttons instead of relying on pinching.

Another screen only needs another factor, for example `--scale 1.0` for a 10"
screen at 1024x600. To type without a physical keyboard, Qt Virtual Keyboard in
desktop mode needs no change to the window: `QT_IM_MODULE=qtvirtualkeyboard`
with its Qt 5 plugin installed is enough.

## Limitations

- **Node attribution.** ROS 2 does not expose which process hosts each node.
  The per-launch filter of the ROS Graph tab uses the logger and process names
  in the output of the launch; a node that never writes to the log and whose
  name differs from that of its executable is not attributed.
- **Robot launch files.** The `Hardware` cards start the local drivers of the
  machine on which the window runs. On the lab PC they fail for lack of a
  serial port; they are run on the Jetson.
- **Live instances.** Only processes of the current user are listed, and only
  those recognised as ROS 2 or Gazebo by their command line. A process started
  by another user or with `sudo` does not appear.
- **Docked windows.** X11 has no click-to-focus inside a docked window: it
  receives the keyboard when its tab is shown, and selecting its name again
  gives it back after typing in the launch manager. If the launch manager
  crashes, X11 destroys the docked windows with it; an RViz started from a
  terminal then exits.
- **Platform.** Real runs require Linux (`setsid`, `/proc`). The `--mock` mode
  works on any system.
- **Layout.** The graph is laid out with Graphviz (`dot`). Without Graphviz, a
  built-in layered algorithm is used, with more edge crossings.

## Development without ROS

```bash
pip install PyQt5 PyYAML   # not on the Jetson (arm64), see below
cd src/cobraflex_launch_gui
python3 -m cobraflex_launch_gui --mock --workspace ../..
python3 -m cobraflex_launch_gui --mock --workspace ../.. --density touch   # as on the car
```

PyPI provides PyQt5 as binary wheels for x86-64 and macOS, not for Linux on
arm64. On the Jetson, `pip install PyQt5` therefore builds PyQt5 from the
source distribution, and the build fails, for example with an error about
`packaging.licenses`. The Jetson uses the apt packages instead:

```bash
sudo apt install python3-pyqt5 python3-yaml graphviz
```

All three are declared as `exec_depend` in `package.xml`, so `rosdep install`
in the workspace also installs them
([1_INSTALLATION.md](../../docs/1_INSTALLATION.md#11-build)).

## Separate package

The package is separate for the same reason as `cobraflex_teleop_gui`: to keep
PyQt5 and Graphviz out of the dependencies of `cobraflex`, which is installed
on every machine of the stack, the Jetson included. No package of the workspace
depends on it.

## Origin

Integrated version of the launch manager of the thesis (PySide6). Changes from
that version:

- PyQt5, like the rest of the workspace, installable with `rosdep`.
- Discovery through the ament index instead of `src/*/launch`.
- Arguments always read from the launch file; before, the metadata replaced
  them and were outdated.
- Native graph and TF tree on rclpy, instead of HTML pages with CDN
  dependencies fed by periodic calls to the `ros2` CLI.
- Classification of the node output by level, reliable stop with restart,
  persistent favourites and presets.
