^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package cobraflex_launch_gui
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

1.0.0 (unreleased)
------------------
First stable version, for the lab PCs (Jazzy) and the Jetson of the car
(Humble).

* Launch files of every sourced workspace, read from the ament index, with
  filter chips, search, favourites and presets. The launches of the physical
  robot are grouped by layer: bringup, sensors, application.
* Arguments read from the launch file itself (Python AST, XML, YAML) and
  refined by ``config/launches.yaml``.
* Run, stop and restart, each launch in a session of its own (``setsid``):
  SIGINT, then SIGTERM and SIGKILL. One log panel per launch, filtered by
  level and text.
* Run in order: ``requires``, ``conflicts`` and ``ready_topics`` in
  ``launches.yaml``. Two launches that drive the robot, or two that start
  Gazebo, conflict without a declaration. Gazebo processes left over from
  earlier runs are offered for killing before a new Gazebo launch.
* ROS Graph and TF Tree tabs with diagnostics.
* System tab: ``ros2 bag record`` with the topic sets of ``launches.yaml``,
  and the live ROS 2 and Gazebo instances by origin, with Kill for orphans.
* Header: voltage of the motor battery, badge for orphaned processes and
  Stop motion.
* Touch density for the 7" screen of the car; mock mode without ROS.

Changes since 0.3.0:

* Processes left in the group of a launch that exits on its own receive
  SIGTERM after 3 s and SIGKILL 3 s later. Closing the Gazebo window ended
  ``gazebo.launch.py`` and left the ``gz sim`` server running as an orphan.
* ``geometry_msgs``, ``std_msgs`` and ``ros2bag`` declared as dependencies.
* Views tab: the windows of the launches (RViz, Gazebo, debug windows) are
  docked as tabs on X11 or left on the desktop, with a tick per window that
  is remembered per kind of window.
* Tests of run in order, Stop motion, the cleanup above and the window
  finder of the Views tab.

The development versions 0.1 to 0.3 (October to December 2026) are recorded
in the git history.
