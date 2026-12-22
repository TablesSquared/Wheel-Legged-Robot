#!/usr/bin/env bash
# [cheesecake] usage: ./diagnose.sh [--config <file>]
# [cheesecake] runs every check, prints PASS/FAIL/SKIP with a fix, exits with the first failing code (0 = all good)
# [cheesecake] codes are explained in TROUBLESHOOTING.md
HERE="$(cd "$(dirname "$0")" && pwd)"
CONFIG="$HERE/program_config_files/slam_config.json"
[ "${1:-}" = "--config" ] && CONFIG="${2:?usage: ./diagnose.sh --config <file>}"

first=0
fails=0
pass() { printf '  PASS  E%02d  %s\n' "$1" "$2"; }
skip() { printf '  SKIP  E%02d  %s\n' "$1" "$2"; }
info() { printf '  INFO  E%02d  %s\n' "$1" "$2"; }
fail() {
  printf '  FAIL  E%02d  %s\n              fix: %s\n' "$1" "$2" "$3"
  fails=$((fails + 1))
  [ "$first" = 0 ] && first=$1
  return 0
}

echo "RIG-BIPED diagnosis  (config: $CONFIG)"

# [cheesecake] E01 config; fall back to defaults so the other checks still run
if out=$(python3 "$HERE/config.py" --shell "$CONFIG" 2>&1); then
  eval "$out"
  pass 1 "config valid"
else
  fail 1 "config invalid: $(sed -n 's/^echo //; s/ >&2; exit 1$//p' <<< "$out" | tr -d "'" | head -1)" "edit $CONFIG (the message names the key)"
  eval "$(cd "$HERE" && python3 -c 'import config; print(config.shell_vars(config.load(None)))')"
fi

# [cheesecake] E02 ROS
if [ -f /opt/ros/jazzy/setup.bash ]; then
  source /opt/ros/jazzy/setup.bash
  ros=1
  pass 2 "ROS 2 Jazzy installed"
else
  ros=0
  fail 2 "ROS 2 Jazzy not installed (/opt/ros/jazzy/setup.bash missing)" "do install.txt step 3 (Install ROS 2 Jazzy)"
fi

# [cheesecake] E03 ROS packages install.sh adds
if [ "$ros" = 1 ]; then
  missing=""
  for p in slam_toolbox nav2_bringup nav2_map_server teleop_twist_keyboard tf2_ros; do
    ros2 pkg prefix "$p" >/dev/null 2>&1 || missing="$missing $p"
  done
  [ -z "$missing" ] && pass 3 "ROS packages present" || fail 3 "missing ROS packages:$missing" "run ./install.sh"
else
  skip 3 "ROS packages (needs E02)"
fi

# [cheesecake] E04 LiDAR driver
if [ -f "$LDLIDAR_WS/install/setup.bash" ]; then
  source "$LDLIDAR_WS/install/setup.bash"
  if [ "$ros" = 0 ] || ros2 pkg prefix ldlidar_stl_ros2 >/dev/null 2>&1; then
    pass 4 "LiDAR driver built in $LDLIDAR_WS"
  else
    fail 4 "LiDAR driver workspace exists but ldlidar_stl_ros2 is not built" "run ./install.sh and read the colcon build errors"
  fi
else
  fail 4 "LiDAR driver not built ($LDLIDAR_WS/install/setup.bash missing)" "run ./install.sh (or fix paths.ldlidar_ws)"
fi

# [cheesecake] E05 param files install.sh copies and patches
if [ -f "$HERE/config/nav2_params.yaml" ] && [ -f "$HERE/config/slam_params.yaml" ]; then
  pass 5 "Nav2/SLAM param files in config/"
else
  fail 5 "config/nav2_params.yaml or config/slam_params.yaml missing" "run ./install.sh"
fi

# [cheesecake] E06 port, E07 permission
if [ -e "$LIDAR_PORT" ]; then
  pass 6 "LiDAR port $LIDAR_PORT exists"
  if [ -r "$LIDAR_PORT" ] && [ -w "$LIDAR_PORT" ]; then
    pass 7 "serial port readable"
  elif getent group dialout | grep -qw "$USER" && ! id -nG | grep -qw dialout; then
    fail 7 "no access to $LIDAR_PORT: dialout group added but not active yet" "log out and back in (or reboot)"
  else
    fail 7 "no access to $LIDAR_PORT" "sudo usermod -aG dialout $USER, then log out and back in"
  fi
else
  fail 6 "LiDAR port '$LIDAR_PORT' not found" "plug in the LiDAR, run ls -l /dev/serial/by-id/ and set lidar.port"
  skip 7 "serial permission (needs E06)"
fi

# [cheesecake] live checks need the ROS graph
nodes=""
[ "$ros" = 1 ] && nodes=$(timeout 10 ros2 node list 2>/dev/null)

# [cheesecake] E08-E10 robot base; skipped on a bench test (fake_odom)
if [ "$ros" = 0 ]; then
  skip 8 "robot base (needs E02)"; skip 9 "odometry (needs E02)"; skip 10 "/cmd_vel (needs E02)"
elif [ "$FAKE_ODOM" = 1 ]; then
  skip 8 "robot base (robot.fake_odom is true: bench test)"; skip 9 "odometry (bench test)"; skip 10 "/cmd_vel (bench test)"
elif grep -q wl_base <<< "$nodes"; then
  pass 8 "vendor base node running"
  if timeout 10 ros2 run tf2_ros tf2_echo odom "$BASE_FRAME" 2>&1 | grep -q Translation; then
    pass 9 "odom -> $BASE_FRAME transform"
  else
    fail 9 "no odom -> $BASE_FRAME transform" "check robot.base_frame matches wl_base_node (base_link); restart the base node"
  fi
  subs=$(ros2 topic info /cmd_vel 2>/dev/null | awk '/Subscription count/{print $3}')
  [ "${subs:-0}" -ge 1 ] && pass 10 "/cmd_vel has a subscriber" || fail 10 "nothing subscribes to /cmd_vel" "restart wl_base_node; set remote SWA = 2 (ROS2 mode)"
else
  fail 8 "vendor base node (wl_base_node) not running" "start it: ros2 run wheeled_legged_pkg wl_base_node (remote SWA = 2)"
  skip 9 "odometry (needs E08)"; skip 10 "/cmd_vel (needs E08)"
fi

# [cheesecake] E11 live scan, only when run.sh is running the LiDAR
if grep -q ldlidar <<< "$nodes"; then
  if timeout 8 ros2 topic echo --once /scan >/dev/null 2>&1; then
    pass 11 "/scan is publishing"
  else
    fail 11 "LiDAR node running but no /scan data" "check lidar.product_name, lidar.baud and the cable; restart ./run.sh"
  fi
else
  info 11 "LiDAR node not running; start ./run.sh lidar in another terminal to test live data"
fi

# [cheesecake] E12 web view
if [ "$WEB" = true ]; then
  if grep -q web_view <<< "$nodes"; then
    curl -s -m 3 "http://127.0.0.1:$WEB_PORT/state.json" >/dev/null && pass 12 "web view answering on port $WEB_PORT" \
      || fail 12 "web view node running but port $WEB_PORT does not answer" "restart ./run.sh; check display.web_port"
  elif ss -ltn 2>/dev/null | grep -q ":$WEB_PORT "; then
    fail 12 "port $WEB_PORT is already used by another program" "change display.web_port in the config"
  else
    pass 12 "web port $WEB_PORT free"
  fi
else
  skip 12 "web view (display.web is false)"
fi

# [cheesecake] E13 saved maps (info only: needed for nav)
n=$(ls "$MAPS_DIR"/*.yaml 2>/dev/null | wc -l)
[ "$n" -gt 0 ] && info 13 "$n saved map(s) in $MAPS_DIR" || info 13 "no saved maps yet; ./run.sh map then ./run.sh save <name> before nav"

echo
if [ "$first" = 0 ]; then
  echo "RESULT: E00 all checks passed"
else
  printf 'RESULT: E%02d  (%d problem(s); fix the first one, then rerun). Details: TROUBLESHOOTING.md\n' "$first" "$fails"
fi
exit "$first"
