#!/usr/bin/env bash
# Smoke test of the simulation procedures of docs/2_USAGE.md and lab/README.md
# on a headless machine (Xvfb, software OpenGL, no GPU), under ROS 2 Jazzy (lab
# PC) or Humble (robot release), whichever is installed.
#
# Each check prints PASS, FAIL or WARN. FAIL marks the job as failed; WARN marks
# checks whose outcome depends on the CI machine (for example Nav2 reaching a
# goal under software rendering) and does not fail the job. Every launch file
# is first started exactly as in the guide; functional checks then use the
# same launch files with RViz and the debug windows disabled, because software
# rendering of the GUIs leaves too little CPU for the controllers.
#
# Results are written to the job log and to the run summary page (visible
# without signing in); full process logs go to $LOG_DIR and are uploaded as an
# artifact.

set +u
set -o pipefail

LOG_DIR=${LOG_DIR:-$HOME/smoke_logs}
SCRIPTS=$(cd "$(dirname "$0")" && pwd)
WS=$HOME/ros2_ws
SUMMARY=${GITHUB_STEP_SUMMARY:-/dev/null}
mkdir -p "$LOG_DIR"

FAILED=0
summary_row() { echo "| $1 | $2 |" >>"$SUMMARY"; }
pass() { echo "PASS  $1"; summary_row "✅ PASS" "$1"; }
warn() { echo "WARN  $1"; summary_row "⚠️ WARN" "$1"; echo "::warning title=Smoke test::$1"; }
info() { echo "INFO  $1"; summary_row "ℹ️ INFO" "$1"; }
fail() { echo "FAIL  $1"; summary_row "❌ FAIL" "$1"; echo "::error title=Smoke test::$1"; FAILED=1; }

report_output() {  # print the end of a check's output to the log and the summary
  echo "----- output of: $1 (last 30 lines) -----"
  tail -n 30 "$2"
  echo "-----"
  { echo; echo "<details><summary>Output: $1</summary>"; echo; echo '```'; tail -n 30 "$2"; echo '```'; echo "</details>"; echo; } >>"$SUMMARY.details"
}

run_check() {  # run_check <level fail|warn> <name> <command...>
  local level=$1 name=$2; shift 2
  local out
  out=$(mktemp)
  "$@" >"$out" 2>&1
  local rc=$?
  { echo "### $name (exit $rc)"; cat "$out"; } >>"$LOG_DIR/checks.log"
  if [ $rc -eq 0 ]; then
    pass "$name"
  else
    if [ "$level" = fail ]; then fail "$name"; else warn "$name"; fi
    report_output "$name" "$out"
  fi
  rm -f "$out"
}
check() { run_check fail "$@"; }
soft() { run_check warn "$@"; }
probe() { python3 "$SCRIPTS/probe.py" "$@"; }

lifecycle_active() {  # lifecycle_active <node> <timeout s>
  local end=$((SECONDS + $2))
  while [ $SECONDS -lt $end ]; do
    ros2 lifecycle get "$1" 2>/dev/null | grep -q "^active" && return 0
    sleep 5
  done
  ros2 lifecycle get "$1"
  return 1
}

measure() {  # measure <label> <command...>: last output line as an INFO row
  local label=$1; shift
  info "$label: $("$@" 2>&1 | tail -n 1)"
}

# Output of a command must contain a pattern (no tee: it would truncate logs).
expect_output() {  # expect_output <pattern> <command...>
  local pattern=$1; shift
  local out
  out=$("$@" 2>&1)
  echo "$out"
  grep -q -- "$pattern" <<<"$out"
}

declare -A PGID=()
start() {  # start <name> <command...>: run in its own process group
  local name=$1; shift
  setsid "$@" >"$LOG_DIR/$name.log" 2>&1 &
  PGID[$name]=$!
  echo "INFO  started $name: $*"
}
stop() {   # stop <name>...
  for name in "$@"; do
    [ -n "${PGID[$name]}" ] && kill -INT -- -"${PGID[$name]}" 2>/dev/null
  done
  sleep 10
  for name in "$@"; do
    [ -n "${PGID[$name]}" ] && kill -KILL -- -"${PGID[$name]}" 2>/dev/null
    unset "PGID[$name]"
  done
}
stop_all() {
  stop "${!PGID[@]}"
  pkill -KILL -f "gz sim" 2>/dev/null
  pkill -KILL -f rviz2 2>/dev/null
  ros2 daemon stop >/dev/null 2>&1
  sleep 3
}
finish() {
  stop_all
  if [ -f "$SUMMARY.details" ]; then cat "$SUMMARY.details" >>"$SUMMARY"; rm -f "$SUMMARY.details"; fi
}
trap finish EXIT

{ echo "## Smoke test ($GUIDE_VARIANT)"; echo; echo "| Result | Check |"; echo "| --- | --- |"; } >>"$SUMMARY"

# ---- environment -------------------------------------------------------------
# One ROS 2 release per CI variant: Jazzy (lab PC) or Humble (robot).
ros_setup=""
for distro in jazzy humble; do
  [ -f "/opt/ros/$distro/setup.bash" ] && { ros_setup=/opt/ros/$distro/setup.bash; break; }
done
# shellcheck disable=SC1090
source "$ros_setup" 2>/dev/null || { fail "ROS 2 Jazzy or Humble not installed (/opt/ros)"; exit 1; }
# shellcheck disable=SC1091
source "$WS/install/setup.bash" 2>/dev/null || { fail "workspace not built ($WS/install/setup.bash)"; exit 1; }
# Isolation of the simulation, as in docs/3_ROBOT_OPERATION.md §8. Jazzy also
# honours ROS_LOCALHOST_ONLY, but logs a deprecation warning for every node.
if [ "$ROS_DISTRO" = humble ]; then
  export ROS_LOCALHOST_ONLY=1
else
  export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
fi
export ROS_DOMAIN_ID=42 GZ_IP=127.0.0.1
export LIBGL_ALWAYS_SOFTWARE=1 QT_X11_NO_MITSHM=1
Xvfb :99 -screen 0 1280x1024x24 >"$LOG_DIR/xvfb.log" 2>&1 &
export DISPLAY=:99
sleep 2

echo "INFO  ROS 2: $ROS_DISTRO; gz: $(command -v gz || echo missing); ros_gz_sim: $(ros2 pkg prefix ros_gz_sim 2>/dev/null || echo missing)"
check "package list contains all seven packages" bash -c \
  'for p in cobraflex cobraflex_detection cobraflex_launch_gui cobraflex_rl cobraflex_safety_msgs cobraflex_teleop_gui safety_cage; do ros2 pkg list | grep -qx "$p" || { echo "missing $p"; exit 1; }; done'

# ---- static checks (docs/2_USAGE.md §7) ---------------------------------------
for urdf in "$WS"/src/cobraflex/urdf/my_robot_*.urdf; do
  check "xacro expands $(basename "$urdf")" bash -c "xacro '$urdf' > /dev/null"
done
for world in "$WS"/src/cobraflex/worlds/*.world "$WS"/src/cobraflex/worlds/*.sdf; do
  if grep -q "fuel.gazebosim.org" "$world" && grep -q "<include>" "$world"; then
    # gz sdf -k does not download Fuel models; gz sim does at start-up.
    soft "gz sdf -k $(basename "$world") (includes Gazebo Fuel models)" gz sdf -k "$world"
  else
    check "gz sdf -k $(basename "$world")" gz sdf -k "$world"
  fi
done

if ! command -v gz >/dev/null || ! ros2 pkg prefix ros_gz_sim >/dev/null 2>&1; then
  fail "Gazebo Harmonic or ros_gz_sim missing: simulation checks skipped"
else
  # ---- §1 gazebo.launch.py, exactly as in the guide ----------------------------
  start gazebo ros2 launch cobraflex gazebo.launch.py
  check "gazebo.launch.py: /clock"                 probe --topic /clock --timeout 240
  check "gazebo.launch.py: /scan"                  probe --topic /scan --timeout 180 --expr "len(msg.ranges) > 0"
  check "gazebo.launch.py: /odom"                  probe --topic /odom --timeout 120
  check "gazebo.launch.py: /odom_truth"            probe --topic /odom_truth --timeout 120
  check "gazebo.launch.py: /imu"                   probe --topic /imu --timeout 120
  check "gazebo.launch.py: /joint_states"          probe --topic /joint_states --timeout 120
  check "gazebo.launch.py: /camera/image_raw_lane" probe --topic /camera/image_raw_lane --timeout 180 --expr "msg.width == 640 and msg.height == 360"
  check "gazebo.launch.py: TF odom -> base_footprint" probe --tf odom base_footprint --timeout 60
  check "gazebo.launch.py: TF base_footprint -> lidar_link" probe --tf base_footprint lidar_link --timeout 60
  soft "gazebo.launch.py: /odometry/filtered is finite" probe --topic /odometry/filtered --timeout 120 \
    --expr "all(math.isfinite(v) for v in (msg.pose.pose.position.x, msg.pose.pose.position.y, msg.twist.twist.linear.x))"
  nan=$(grep -c "NaNs were detected" "$LOG_DIR/gazebo.log")
  [ "$nan" -gt 0 ] && warn "ekf_gazebo.yaml: robot_localization reported NaN $nan times"
  stop_all

  # ---- §1 SLAM, map saving, Nav2 (RViz disabled) --------------------------------
  start gazebo_fn ros2 launch cobraflex gazebo.launch.py rviz:=false depth_cloud:=false
  check "gazebo.launch.py rviz:=false: /scan" probe --topic /scan --timeout 240
  start mapping ros2 launch cobraflex mapping.launch.py rviz:=false
  check "mapping.launch.py: /map"                  probe --topic /map --timeout 240 --expr "msg.info.width > 0"
  check "mapping.launch.py: TF map -> odom"        probe --tf map odom --timeout 60
  rm -f "$WS"/src/cobraflex/maps/cobraflex_map.*
  check "map_saver_cli writes cobraflex_map.yaml/.pgm" bash -c \
    "timeout 120 ros2 run nav2_map_server map_saver_cli -f $WS/src/cobraflex/maps/cobraflex_map \
     && test -f $WS/src/cobraflex/maps/cobraflex_map.yaml && test -f $WS/src/cobraflex/maps/cobraflex_map.pgm"
  stop mapping
  check "rebuild installs the map into the share" bash -c \
    "cd $WS && colcon build --packages-select cobraflex --symlink-install \
     && test -e $WS/install/cobraflex/share/cobraflex/maps/cobraflex_map.yaml"

  # Order of docs/2_USAGE.md: initial pose first. AMCL publishes map -> odom only
  # after an initial pose, and the activation of the planner (global costmap in
  # the map frame) and of bt_navigator waits for that transform.
  start navigation ros2 launch cobraflex navigation.launch.py rviz:=false
  check "navigation.launch.py: amcl active" lifecycle_active /amcl 600
  timeout 15 ros2 topic pub -r 1 /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
    "{header: {frame_id: map}, pose: {pose: {orientation: {w: 1.0}}}}" >>"$LOG_DIR/checks.log" 2>&1
  check "navigation.launch.py: TF map -> odom (AMCL)" probe --tf map odom --timeout 120
  check "navigation.launch.py: bt_navigator active" lifecycle_active /bt_navigator 600
  check "navigation.launch.py: /global_costmap/costmap" probe --topic /global_costmap/costmap --timeout 120
  soft "navigation.launch.py: goal 0.4 m ahead reached" expect_output SUCCEEDED \
    timeout 300 ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
    "{pose: {header: {frame_id: map}, pose: {position: {x: 0.4, y: 0.0}, orientation: {w: 1.0}}}}"
  stop navigation

  # ---- §1 Drive by /cmd_vel and obstacle avoidance ------------------------------
  x0=$(probe --topic /odom_truth --print "round(msg.pose.pose.position.x, 3)" --timeout 30 | tail -1)
  timeout 6 ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: -0.15}}" >/dev/null 2>&1
  x1=$(probe --topic /odom_truth --print "round(msg.pose.pose.position.x, 3)" --timeout 30 | tail -1)
  echo "INFO  odom_truth x before/after /cmd_vel: $x0 -> $x1"
  check "robot moves on /cmd_vel" python3 -c "import sys; sys.exit(0 if abs(float('$x1') - float('$x0')) > 0.05 else 1)"
  start avoidance ros2 run cobraflex lidar_avoidance_node
  check "lidar_avoidance_node publishes /cmd_vel" probe --topic /cmd_vel --timeout 60
  stop avoidance
  stop_all

  # ---- §1 Lane keeping ------------------------------------------------------------
  start lane_keeper ros2 launch cobraflex lane_keeper_gazebo.launch.py
  check "lane_keeper_gazebo.launch.py: /lane/image_overlay" probe --topic /lane/image_overlay --timeout 240
  stop_all
  grep -q "publisher's context is invalid" "$LOG_DIR/lane_keeper.log" \
    && warn "lane_keeper_gazebo_node raises RCLError on Ctrl-C (publishes after shutdown)"
  start lane_keeper_fn ros2 launch cobraflex lane_keeper_gazebo.launch.py \
    gui:=false use_rviz:=false show_debug_windows:=false
  check "lane_keeper_gazebo.launch.py (no GUI): /camera/image_raw_lane" \
    probe --topic /camera/image_raw_lane --timeout 240 --save "$LOG_DIR/lane_camera.png"
  measure "lane keeper camera frame" probe --topic /camera/image_raw_lane --timeout 60 \
    --print "'%s %dx%d, mean %.1f' % (msg.encoding, msg.width, msg.height, sum(msg.data) / len(msg.data))"
  measure "lane keeper white mask" probe --topic /lane/mask --timeout 120 --save "$LOG_DIR/lane_mask.png" \
    --print "'white fraction %.4f' % (sum(1 for v in msg.data if v) / max(1, len(msg.data)))"
  probe --topic /lane/image_overlay --timeout 60 --save "$LOG_DIR/lane_overlay.png" >/dev/null 2>&1
  measure "lane keeper /cmd_vel" probe --topic /cmd_vel --timeout 30 \
    --print "'linear.x %.2f, angular.z %.2f' % (msg.linear.x, msg.angular.z)"
  check "lane_keeper_gazebo.launch.py (no GUI): lane detected, forward command" bash -c "
    python3 $SCRIPTS/probe.py --topic /cmd_vel --timeout 300 --expr 'msg.linear.x > 0.1' --print 'msg.angular.z' \
      || { echo '--- lane_keeper_gazebo_node log ---'; grep -a 'lane_keeper_gazebo_node' '$LOG_DIR/lane_keeper_fn.log' | tail -n 20; exit 1; }"
  check "lane_keeper_gazebo.launch.py (no GUI): robot advances along the lane" bash -c "
    a=\$(python3 $SCRIPTS/probe.py --topic /odom_truth --print 'msg.pose.pose.position.x, msg.pose.pose.position.y' --timeout 30 | tail -1)
    sleep 20
    b=\$(python3 $SCRIPTS/probe.py --topic /odom_truth --print 'msg.pose.pose.position.x, msg.pose.pose.position.y' --timeout 30 | tail -1)
    echo \"\$a -> \$b\"
    python3 -c \"import math,sys; a=eval('\$a'); b=eval('\$b'); sys.exit(0 if math.dist(a, b) > 0.3 else 1)\""
  stop_all

  # ---- Teleoperation GUI --------------------------------------------------------
  start teleop ros2 launch cobraflex_teleop_gui teleop_gui.launch.py
  soft "teleop_gui.launch.py publishes /cmd_vel" probe --topic /cmd_vel --timeout 60
  stop_all

  # ---- Safety-cage demonstration (requires the thesis repository) -------------
  start cage_demo ros2 launch safety_cage lane_following.launch.py
  sleep 60
  if grep -q "No module named 'cage'" "$LOG_DIR/cage_demo.log"; then
    info "lane_following.launch.py stops with ModuleNotFoundError 'cage', as documented (thesis repository not installed)"
  else
    soft "safety_cage lane_following.launch.py: /safe_action" probe --topic /safe_action --timeout 120
  fi
  stop_all
fi

# ---- lab/README.md ---------------------------------------------------------------
check "lab session 2: open gap reported as NameError ___A___" bash -c \
  "cd $WS/lab/session2 && out=\$(timeout 30 python3 emergency_brake_node.py 2>&1); echo \"\$out\"; grep -q \"NameError: name '___A___' is not defined\" <<<\"\$out\""
check "lab session 1: cobraflex_lab package creation and build" bash -c "
  set -e
  rm -rf $HOME/lab_ws && mkdir -p $HOME/lab_ws/src && cd $HOME/lab_ws/src
  ros2 pkg create --build-type ament_python cobraflex_lab --dependencies rclpy geometry_msgs sensor_msgs std_msgs
  mkdir -p cobraflex_lab/launch cobraflex_lab/config
  cp $WS/lab/session1/circle_driver.py $WS/lab/session1/obstacle_monitor.py cobraflex_lab/cobraflex_lab/
  cp $WS/lab/session1/session1.launch.py cobraflex_lab/launch/
  cp $WS/lab/session1/session1.yaml cobraflex_lab/config/
  cd $HOME/lab_ws && colcon build --symlink-install"
check "lab session 1: open gap reported as NameError" bash -c \
  "cd $WS/lab/session1 && out=\$(timeout 30 python3 circle_driver.py 2>&1); echo \"\$out\"; grep -q \"NameError: name '___A___' is not defined\" <<<\"\$out\""

# ---- docs/2_USAGE.md §7: linters ---------------------------------------------------
check "ament_flake8 src/cobraflex" ament_flake8 "$WS/src/cobraflex"
check "ament_pep257 src/cobraflex" ament_pep257 "$WS/src/cobraflex"
check "colcon test --packages-select cobraflex" bash -c \
  "cd $WS && colcon test --packages-select cobraflex && colcon test-result --verbose"
check "ament_flake8 src/cobraflex_detection" ament_flake8 "$WS/src/cobraflex_detection"
check "ament_pep257 src/cobraflex_detection" ament_pep257 "$WS/src/cobraflex_detection"
check "colcon test --packages-select cobraflex_detection" bash -c \
  "cd $WS && colcon test --packages-select cobraflex_detection && colcon test-result --verbose"

# ---- Launch manager: unit tests and linters, then a start in mock mode -------------
# The linters of this package read its style from src/cobraflex_launch_gui/setup.cfg
# (double quotes), hence colcon test and not ament_flake8 with the ament defaults.
check "colcon test --packages-select cobraflex_launch_gui" bash -c \
  "cd $WS && colcon test --packages-select cobraflex_launch_gui && colcon test-result --verbose"
check "launch manager runs 8 s in mock mode" bash -c \
  "QT_QPA_PLATFORM=offscreen timeout 8 ros2 run cobraflex_launch_gui launch_gui --mock; test \$? -eq 124"

echo
if [ "$FAILED" -ne 0 ]; then echo "Smoke test: FAILED"; else echo "Smoke test: all checks passed"; fi
exit "$FAILED"
