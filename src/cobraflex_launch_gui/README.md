# cobraflex_launch_gui

Qt window to launch and observe the stack: it lists the launch files of all
active workspaces, edits their arguments, starts and stops them with a log
panel per launch, and draws the ROS graph (nodes and topics) and the TF tree
live.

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

The `cobraflex_lab` packages get the `Lab` tag.

Per-user data, in `~/.config/cobraflex_launch_gui/`:

| File | Content |
| --- | --- |
| `state.json` | Favourites and presets saved with **+ Save current** (right click to delete) |
| `launches.yaml` | Same format as `config/launches.yaml`; its entries take precedence |

## Stopping processes

Each launch starts in a session of its own (`setsid`). **Stop** sends SIGINT to
its whole process group, the same signal as Ctrl-C in a terminal. Processes
that leave the group (`gz sim` calls `setsid()`) are found in `/proc` and
receive the signal separately. If anything is still alive after 8 s, the window
sends SIGTERM, and SIGKILL 3 s later. `ros2 launch` escalates earlier on its
own (SIGTERM after 5 s); the deadline of the window is only a fallback.

Closing the window with launches running asks for confirmation and stops all of
them. Ctrl-C in the terminal that started the window has the same effect:
otherwise the launches, which run in sessions of their own, would keep running.

A process that exits with an error while the launch is still active is flagged
on the card ("1 process(es) died") together with the last error line.

## Shortcuts

| Key | Action |
| --- | --- |
| `Ctrl+K` | Command palette: start or stop a launch by name (also the **Search** button) |
| `/` | Search the list of launches |
| `Ctrl+R` / `Ctrl+E` | Start / stop the selected launch |
| `Ctrl+1` .. `Ctrl+3` | Switch tab |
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
| Signal red (`c_signal`) | Single accent: active tab, **Stop**, **Stop all**, failures |
| Green (`c_go`) | **Run** and **Retry** |
| Black (`c_tyre`) | Text, selection, active filters, command and log panels |
| Amber (`c_amber`) | Warnings: mock mode, `ROS_DOMAIN_ID`, stop in progress, topics without publisher or subscriber, stale transforms |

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
| Environment strip, header and Stop all inside the tab bar | The screen is 600 px high. Of the environment strip, only the `ROS_DOMAIN_ID` warning remains, when it is 0 or not set |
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
- **Platform.** Real runs require Linux (`setsid`, `/proc`). The `--mock` mode
  works on any system.
- **Layout.** The graph is laid out with Graphviz (`dot`). Without Graphviz, a
  built-in layered algorithm is used, with more edge crossings.

## Development without ROS

```bash
pip install PyQt5 PyYAML
cd src/cobraflex_launch_gui
python3 -m cobraflex_launch_gui --mock --workspace ../..
python3 -m cobraflex_launch_gui --mock --workspace ../.. --density touch   # as on the car
```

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
