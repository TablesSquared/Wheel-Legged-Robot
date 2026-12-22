#!/usr/bin/env bash
# [cheesecake] usage:
# [cheesecake]   ./run.sh lidar        lidar + people/wall detector only
# [cheesecake]   ./run.sh map          build a map (SLAM) with RViz2 on the Pi
# [cheesecake]   ./run.sh save <name>  save the current SLAM map to maps/<name>
# [cheesecake]   ./run.sh nav <name>   navigate on maps/<name> with RViz2 on the Pi
# [cheesecake]   ./run.sh teleop       drive with the keyboard (run in a second terminal)
# [cheesecake]   ./run.sh --config program_config_files/other.json <mode>   use another robot's settings
# [cheesecake] lidar/map/nav also serve a web view and print its address (display.web in the config)
# [cheesecake] Ctrl+C stops everything this script started.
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
spawn() { ( trap - INT; exec "$@" ) & pids+=($!); }
cleanup() {
  trap - EXIT INT TERM
  [ ${#pids[@]} -eq 0 ] && return 0
  # [cheesecake] terminal Ctrl+C already sent SIGINT to every child; a second one can disturb their shutdown
  [ "$got_int" = 1 ] || kill -INT "${pids[@]}" 2>/dev/null || true
  # [cheesecake] wait up to 10 s; a child counts as alive unless gone or a zombie (exited, not yet reaped)
  for _ in $(seq 20); do
    alive=0
    for p in "${pids[@]}"; do
      s=$(ps -o stat= -p "$p" 2>/dev/null || true)
      [[ -n "$s" && "$s" != Z* ]] && alive=1
    done
    [ "$alive" = 0 ] && break
    sleep 0.5
  done
  kill -TERM "${pids[@]}" 2>/dev/null || true
  wait 2>/dev/null || true
}
got_int=0
trap cleanup EXIT
trap 'got_int=1; exit 130' INT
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
  for ip in $(hostname -I 2>/dev/null); do
    [[ "$ip" == *:* ]] || echo "   http://$ip:$WEB_PORT"
  done
  echo "   http://$(hostname).local:$WEB_PORT"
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
  info=$(ros2 topic info /cmd_vel 2>/dev/null || true)
  grep -q "geometry_msgs/msg/Twist$" <<< "$info" || die "/cmd_vel missing or not geometry_msgs/msg/Twist. The robot base must subscribe to it (README 4.2)"
  [ "$(awk '/Subscription count/{print $3}' <<< "$info")" -ge 1 ] || die "nothing subscribes to /cmd_vel; the robot base would ignore Nav2 (README 4.2)"
}

case "${1:-}" in
  lidar)
    start_lidar ;;
  map)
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
