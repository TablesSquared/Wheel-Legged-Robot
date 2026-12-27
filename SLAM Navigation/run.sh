#!/usr/bin/env bash
# [cheesecake] usage:
# [cheesecake]   ./run.sh lidar        lidar + people/wall detector only
# [cheesecake]   ./run.sh map          start mapping in the background; run it again to save the map and stop
# [cheesecake]   ./run.sh save <name>  save the current SLAM map to maps/<name>
# [cheesecake]   ./run.sh nav <name>   navigate on maps/<name> with RViz2 on the Pi
# [cheesecake]   ./run.sh teleop       drive with the keyboard (run in a second terminal)
# [cheesecake]   ./run.sh --config program_config_files/other.json <mode>   use another robot's settings
# [cheesecake] lidar/map/nav also serve a web view and print its address (display.web in the config)
# [cheesecake] map/nav also start the control panel (display.panel), which CAN MOVE the robot; PIN printed here
# [cheesecake] map runs in the background; other modes stop with Ctrl+C. Either way everything this script started is stopped.
set -eo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
CONFIG="$HERE/program_config_files/slam_config.json"
if [ "${1:-}" = "--config" ]; then
  CONFIG="${2:?usage: ./run.sh --config <file> <mode>}"
  shift 2
fi
# [cheesecake] config.py validates the json and prints shell variables (exits with an error message if invalid)
eval "$(python3 "$HERE/config.py" --shell "$CONFIG")"
# [cheesecake] ROS setup files reference unset variables, so source them before set -u
source /opt/ros/jazzy/setup.bash
[ -f "$LDLIDAR_WS/install/setup.bash" ] || { echo "ERROR: LiDAR driver not built in $LDLIDAR_WS. Run ./install.sh first (or fix paths.ldlidar_ws in $CONFIG)" >&2; exit 1; }
source "$LDLIDAR_WS/install/setup.bash"
set -u

# [cheesecake] process tracking: stop only what this script started
pids=()
# [cheesecake] bash starts background children with SIGINT ignored; restore it so nodes can shut down cleanly
# [cheesecake] setsid gives each node its own process group, so stopping it also stops the program `ros2 run` starts
# [cheesecake] (the subshell is never a group leader here, so setsid keeps its pid and the group id equals that pid)
spawn() { ( trap - INT; exec setsid "$@" ) & pids+=($!); }
group_alive() { ps -eo pgid=,stat= | awk -v g="$1" '$1 == g && $2 !~ /^Z/ { f = 1 } END { exit !f }'; }
signal_all() { for p in "${pids[@]}"; do kill "-$1" -- "-$p" 2>/dev/null || true; done; }
cleanup() {
  trap - EXIT INT TERM
  [ "${RIG_MAP_CHILD:-}" = 1 ] && rm -f /tmp/rig_slam_map.pid
  [ ${#pids[@]} -eq 0 ] && return 0
  # [cheesecake] nodes are in their own groups, so terminal Ctrl+C does not reach them; send it here
  signal_all INT
  # [cheesecake] wait up to 10 s for every group to exit (zombies count as exited)
  for _ in $(seq 20); do
    alive=0
    for p in "${pids[@]}"; do group_alive "$p" && alive=1; done
    [ "$alive" = 0 ] && break
    sleep 0.5
  done
  if [ "$alive" = 1 ]; then
    signal_all TERM
    sleep 1
    signal_all KILL
  fi
  wait 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

die() { echo "ERROR: $*" >&2; exit 1; }

start_lidar() {
  [ -e "$LIDAR_PORT" ] || die "lidar.port '$LIDAR_PORT' not found. Set it in $CONFIG (ls -l /dev/serial/by-id/)"
  spawn ros2 run ldlidar_stl_ros2 ldlidar_stl_ros2_node --ros-args \
    -p product_name:="$LIDAR_PRODUCT" -p topic_name:=scan -p frame_id:=base_laser \
    -p port_name:="$LIDAR_PORT" -p port_baudrate:="$LIDAR_BAUD" -p laser_scan_dir:="$LIDAR_CCW" \
    -p enable_angle_crop_func:="$LIDAR_CROP" -p angle_crop_min:="$LIDAR_CROP_MIN" -p angle_crop_max:="$LIDAR_CROP_MAX"
  read -r x y z yaw pitch roll <<< "$LIDAR_TF"
  spawn ros2 run tf2_ros static_transform_publisher --x "$x" --y "$y" --z "$z" --yaw "$yaw" --pitch "$pitch" --roll "$roll" \
    --frame-id "$BASE_FRAME" --child-frame-id base_laser
  if [ "$FAKE_ODOM" = "1" ]; then
    echo "WARNING: robot.fake_odom is true, map is only valid while the robot is still"
    spawn ros2 run tf2_ros static_transform_publisher --frame-id odom --child-frame-id "$BASE_FRAME"
  fi
  [ "$DETECTOR" = true ] && spawn python3 "$HERE/scan_objects.py" --config "$CONFIG"
  start_web
  return 0
}

# [cheesecake] read-only web page of the map/scan; address printed for phones/laptops on the same network
start_web() {
  [ "$WEB" = true ] || return 0
  spawn python3 "$HERE/web_view.py" --port "$WEB_PORT" --base "$BASE_FRAME"
  echo "================================================"
  echo " SLAM web view (open on any device on this network):"
  print_urls "$WEB_PORT"
  echo "================================================"
}

print_urls() {
  for ip in $(hostname -I 2>/dev/null); do
    [[ "$ip" == *:* ]] || echo "   http://$ip:$1"
  done
  echo "   http://$(hostname).local:$1"
}

# [cheesecake] browser control panel (drives the robot, PIN login)
start_panel() {
  [ "$PANEL" = true ] || return 0
  local pin
  pin=$(python3 "$HERE/panel.py" --print-pin) || die "control panel PIN unavailable (or set display.panel to false)"
  spawn python3 "$HERE/panel.py" --port "$PANEL_PORT" --config "$CONFIG" --maps "$MAPS_DIR" --base "$BASE_FRAME"
  # [cheesecake] background mapping logs to map.log: keep the PIN out of it, the parent prints it
  [ "${RIG_MAP_CHILD:-}" = 1 ] && pin="shown by ./run.sh map"
  echo "================================================"
  echo " Control panel (drives the robot):"
  print_urls "$PANEL_PORT"
  echo " PIN: $pin"
  echo "================================================"
}

# [cheesecake] preflight checks; see README section 4.2
require_odom() {
  local out
  out=$(timeout 10 ros2 run tf2_ros tf2_echo odom "$BASE_FRAME" 2>&1 || true)
  grep -q "Translation" <<< "$out" || die "no odom -> $BASE_FRAME transform. Start wl_base_node first, or check robot.base_frame in $CONFIG (README 4.2)"
}
require_cmd_vel() {
  local info
  # [cheesecake] a freshly started ros2 daemon may not have discovered the base yet: retry for a few seconds
  for _ in $(seq 8); do
    info=$(ros2 topic info /cmd_vel 2>/dev/null || true)
    grep -q "geometry_msgs/msg/Twist$" <<< "$info" && [ "$(awk '/Subscription count/{print $3}' <<< "$info")" -ge 1 ] && return 0
    sleep 1
  done
  grep -q "geometry_msgs/msg/Twist$" <<< "$info" || die "/cmd_vel missing or not geometry_msgs/msg/Twist. The robot base must subscribe to it (README 4.2)"
  [ "$(awk '/Subscription count/{print $3}' <<< "$info")" -ge 1 ] || die "nothing subscribes to /cmd_vel; the robot base would ignore Nav2 (README 4.2)"
}

case "${1:-}" in
  lidar)
    start_lidar ;;
  map)
    # [cheesecake] toggle: first call starts mapping in the background, second call saves the map and stops it
    pidf=/tmp/rig_slam_map.pid
    log="$HERE/map.log"
    running=""
    if [ -f "$pidf" ]; then
      p=$(cat "$pidf")
      # [cheesecake] check it is really our run.sh, not a reused pid
      # [cheesecake] here-string, not a pipe: grep -q + pipefail could misread a live run as dead
      if grep -q "run.sh" <<< "$(ps -p "$p" -o args= 2>/dev/null)"; then running="$p"; else rm -f "$pidf"; fi
    fi
    if [ "${RIG_MAP_CHILD:-}" != 1 ]; then
      if [ -n "$running" ]; then
        name="map_$(date +%Y%m%d_%H%M%S)"
        mkdir -p "$MAPS_DIR"
        echo "Mapping is running. Saving the map, then stopping..."
        if timeout 30 ros2 run nav2_map_server map_saver_cli -f "$MAPS_DIR/$name" >/dev/null 2>&1; then
          echo "Map saved: $MAPS_DIR/$name.pgm (+ .yaml)"
        else
          echo "WARNING: map could not be saved (no map yet?). Stopping anyway."
        fi
        kill -TERM "$running" 2>/dev/null || true
        for _ in $(seq 30); do ps -p "$running" >/dev/null 2>&1 || break; sleep 0.5; done
        rm -f "$pidf"
        echo "Mapping stopped."
        exit 0
      fi
      # [cheesecake] setsid + nohup: keeps mapping alive after the SSH window closes
      cfg=()
      [ "$CONFIG" != "$HERE/program_config_files/slam_config.json" ] && cfg=(--config "$CONFIG")
      # [cheesecake] env --default-signal: background jobs start with SIGINT ignored, which would block clean node shutdown
      RIG_MAP_CHILD=1 setsid nohup env --default-signal=INT "$HERE/run.sh" "${cfg[@]}" map > "$log" 2>&1 < /dev/null &
      echo "Starting mapping (up to 20 s)..."
      # [cheesecake] wait until SLAM is launched or the child has died (preflight checks can take ~10 s)
      for _ in $(seq 80); do
        grep -q "^SLAM started" "$log" 2>/dev/null && break
        [ -f "$pidf" ] && ! ps -p "$(cat "$pidf")" >/dev/null 2>&1 && break
        sleep 0.25
      done
      if ! grep -q "^SLAM started" "$log" 2>/dev/null; then
        echo "ERROR: mapping did not start. Last lines of $log:" >&2
        tail -n 15 "$log" >&2
        exit 1
      fi
      grep -E "WARNING|=====|http://|web view|Control panel" "$log" || true
      [ "$PANEL" = true ] && echo " Control panel PIN: $(python3 "$HERE/panel.py" --print-pin)"
      echo
      echo "Mapping is running in the background (you can close this window)."
      echo "To save the map and stop:  ./run.sh map   (run it again)"
      echo "Log: $log"
      exit 0
    fi
    echo $$ > "$pidf"
    start_lidar
    require_odom
    # [cheesecake] apply the config's slam section to a runtime copy, so installed param files never need regenerating
    travel="$SLAM_TRAVEL"
    # [cheesecake] fake odom never moves, so slam_toolbox must take every scan and track by scan matching alone
    [ "$FAKE_ODOM" = "1" ] && travel=0.0
    active="$HERE/config/.slam_params_active.yaml"
    sed -E -e "s/^(\s*resolution:).*/\1 $SLAM_RES/" \
      -e "s/^(\s*max_laser_range:).*/\1 $SLAM_RANGE/" \
      -e "s/^(\s*map_update_interval:).*/\1 $SLAM_UPDATE/" \
      -e "s/^(\s*minimum_time_interval:).*/\1 $SLAM_SCAN_DT/" \
      -e "s/^(\s*minimum_travel_(distance|heading):).*/\1 $travel/" \
      "$HERE/config/slam_params.yaml" > "$active"
    spawn ros2 launch slam_toolbox online_async_launch.py use_sim_time:=false slam_params_file:="$active"
    start_panel
    echo "SLAM started"
    [ "$RVIZ" = true ] && spawn ros2 launch nav2_bringup rviz_launch.py
    ;;
  save)
    name="${2:?usage: ./run.sh save <name>}"
    mkdir -p "$MAPS_DIR"
    ros2 run nav2_map_server map_saver_cli -f "$MAPS_DIR/$name"
    exit 0 ;;
  nav)
    name="${2:?usage: ./run.sh nav <name>}"
    [ -f "$MAPS_DIR/$name.yaml" ] || die "$MAPS_DIR/$name.yaml not found. Make one with ./run.sh map, then ./run.sh save $name"
    [ "$FAKE_ODOM" = "1" ] && die "robot.fake_odom is for bench mapping only; navigation needs real odometry"
    start_lidar
    require_odom
    require_cmd_vel
    start_panel
    spawn ros2 launch nav2_bringup bringup_launch.py use_sim_time:=False \
      map:="$MAPS_DIR/$name.yaml" params_file:="$HERE/config/nav2_params.yaml"
    [ "$RVIZ" = true ] && spawn ros2 launch nav2_bringup rviz_launch.py
    ;;
  teleop)
    trap - EXIT
    exec ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:="$TELEOP_SPEED" -p turn:="$TELEOP_TURN" ;;
  *)
    sed -n '2,10p' "$0"; exit 1 ;;
esac
wait
