#!/usr/bin/env bash
# [cheesecake] ./run_sim.sh [map|nav [name]] [--headless] | drive | save <name> | calibrate | test | twin <robot[:port]>
set -eo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(dirname "$HERE")"
NAV="$ROOT/SLAM Navigation"
CONFIG="$NAV/program_config_files/slam_config.json"
IMG=rig-biped-sim:jazzy
NAME=rig_sim
die() { echo "ERROR: $*" >&2; exit 1; }

# [cheesecake] inside the container
inside() {
  local mode=$1 gui=$2 map=$3 work=/tmp/slam block active travel nav2
  eval "$(python3 "$NAV/config.py" --shell "$CONFIG")"
  source /opt/ros/jazzy/setup.bash

  # [cheesecake] SLAM params: run the real install.sh + run.sh code (CRLF stripped), not a copy
  mkdir -p "$work/config"
  cp /opt/ros/jazzy/share/slam_toolbox/config/mapper_params_online_async.yaml "$work/config/slam_params.yaml"
  eval "$(tr -d '\r' < "$NAV/install.sh" | sed -n '/^patch_params() {/,/^}/p')"
  patch_params "$work/config/slam_params.yaml"
  block=$(tr -d '\r' < "$NAV/run.sh" | sed -n '/travel="\$SLAM_TRAVEL"/,/> "\$active"/p')
  grep -q 'slam_params.yaml" > "\$active"' <<< "$block" || die "run.sh changed: cannot find its SLAM param block"
  local here=$HERE; HERE=$work; eval "$block"; HERE=$here

  pids=()
  spawn() { setsid env --default-signal=INT "$@" & pids+=($!); }
  stop_all() {
    for p in "${pids[@]}"; do kill -INT -- "-$p" 2>/dev/null || true; done
    for _ in $(seq 16); do
      pgrep -g "$(IFS=,; echo "${pids[*]}")" -r R,S,D >/dev/null || break
      sleep 0.5
    done
    for p in "${pids[@]}"; do kill -KILL -- "-$p" 2>/dev/null || true; done
    pids=()
  }
  trap 'trap - EXIT INT TERM; stop_all' EXIT
  trap 'exit 130' INT
  trap 'exit 143' TERM

  # [cheesecake] sim-only, for Nav2 on live SLAM (the real robot navigates a saved map instead):
  # [cheesecake] real min_travel 0 grows the graph every 0.2 s and stalls map->odom until Nav2 aborts
  if [ "$mode" = nav ] && [ -z "$map" ]; then
    sed -i -E -e 's/^(\s*minimum_travel_(distance|heading):).*/\1 0.1/' -e 's/^(\s*transform_timeout:).*/\1 1.0/' "$active"
  fi

  nav2="$work/config/nav2_params.yaml"
  cp /opt/ros/jazzy/share/nav2_bringup/params/nav2_params.yaml "$nav2"
  patch_params "$nav2"
  # [cheesecake] sim additions: radius covers legs+tyres (stock 0.22 too small), AMCL starts at the spawn pose
  python3 - "$nav2" <<'PY'
import sys, yaml
d = yaml.safe_load(open(sys.argv[1]))
for c in ('local_costmap', 'global_costmap'):
    d[c][c]['ros__parameters']['robot_radius'] = 0.28
d['amcl']['ros__parameters'].update(set_initial_pose=True, initial_pose={'x': 0.0, 'y': 0.0, 'z': 0.0, 'yaw': 0.0})
yaml.safe_dump(d, open(sys.argv[1], 'w'), sort_keys=False)
PY

  # [cheesecake] people world only for interactive modes, so test/calibrate repeat
  local world=$HERE/worlds/house.sdf
  if [[ $mode = map || $mode = nav ]] && [ -f "$HERE/worlds/house_people.sdf" ]; then world=$HERE/worlds/house_people.sdf; fi

  # [cheesecake] sim plus: live SLAM (no arg) or Nav2 on a saved map (arg = map.yaml)
  stack() {
    core=()
    spawn ros2 launch "$HERE/sim.launch.py" gui:="$gui" world:="$world"; core+=($!)
    if [ -z "$1" ]; then
      spawn ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true slam_params_file:="$active"; core+=($!)
    fi
    if [ "$DETECTOR" = true ]; then
      spawn python3 "$NAV/scan_objects.py" --config "$CONFIG" --ros-args -p use_sim_time:=true
    fi
    if [ -n "$1" ]; then
      spawn ros2 launch nav2_bringup bringup_launch.py use_sim_time:=True map:="$1" params_file:="$nav2"; core+=($!)
    elif [ "$mode" = nav ]; then
      spawn ros2 launch nav2_bringup navigation_launch.py use_sim_time:=true params_file:="$nav2"; core+=($!)
    fi
  }
  run() { spawn python3 "$@" --ros-args -p use_sim_time:=true; wait "$!"; }

  # [cheesecake] test = the real workflow: map and save, restart, navigate on the saved map
  if [ "$mode" = test ]; then
    local rc=0
    stack ""; run "$HERE/drive_test.py" || rc=1
    [ -f /tmp/testmap.yaml ] || exit 1
    stop_all
    echo "--- autonomous check on the saved map ---"
    stack /tmp/testmap.yaml; run "$HERE/drive_test.py" --goals || rc=1
    exit $rc
  fi
  stack "${map:+$HERE/maps/$map.yaml}"
  if [ "$mode" = calibrate ]; then
    local rc=0
    run "$HERE/calibrate.py" || rc=$?
    exit $rc
  fi

  spawn python3 "$NAV/web_view.py" --port "$WEB_PORT" --base "$BASE_FRAME" --ros-args -p use_sim_time:=true
  if [ -f "$NAV/panel.py" ]; then
    # [cheesecake] no PIN: the port is published on 127.0.0.1 only
    spawn python3 "$NAV/panel.py" --port 8081 --config "$CONFIG" --maps "$HERE/maps" --height 0.13 0.37 0.25 --no-pin --ros-args -p use_sim_time:=true
  fi
  for _ in $(seq 40); do (exec 3<>"/dev/tcp/127.0.0.1/$WEB_PORT") 2>/dev/null && break; sleep 0.5; done
  echo "================================================"
  echo " Web view:  http://localhost:$WEB_PORT"
  [ -f "$NAV/panel.py" ] && echo " Panel:     http://localhost:8081"
  echo " Drive:     second terminal, run_sim drive"
  echo " Stop:      Ctrl+C here"
  echo "================================================"
  wait -n "${core[@]}" || true
  echo "A part of the simulation exited (Gazebo window closed?). Stopping."
}

# [cheesecake] twin: no sim stack, only twin.py (PIN on stdin)
if [ "${1:-}" = _inside ] && [ "$2" = twin ]; then source /opt/ros/jazzy/setup.bash; exec python3 "$HERE/twin.py" "$4" "$3"; fi
if [ "${1:-}" = _inside ]; then inside "$2" "$3" "$4"; exit; fi

# [cheesecake] host side (WSL)
mode=map gui=true name= map= robot=
while [ $# -gt 0 ]; do
  case "$1" in
    map|drive|test|calibrate) mode=$1 ;;
    nav) mode=nav; if [ $# -gt 1 ] && [[ "$2" != -* ]]; then map=$2; shift; fi ;;
    save) mode=save; name=${2:-}; [ $# -gt 1 ] && shift ;;
    twin) mode=twin NAME=rig_twin robot=${2:-}; [ $# -gt 1 ] && shift
      [[ "$robot" =~ ^[A-Za-z0-9.-]+(:[0-9]{1,5})?$ ]] || die "usage: twin <robot-ip[:port]>" ;;
    --headless) gui=false ;;
    *) die "unknown argument '$1'. Use: map | nav [name] | drive | save <name> | calibrate | test | twin <robot-ip[:port]>  (--headless)" ;;
  esac
  shift
done

command -v docker >/dev/null || die "docker not found in this Ubuntu"
docker info >/dev/null 2>&1 || die "Docker is not running (or no permission). Run: sudo service docker start"
[ -f "$NAV/web_view.py" ] && [ -f "$CONFIG" ] || die "'$NAV' is missing files. Keep Simulation and 'SLAM Navigation' side by side"
eval "$(python3 "$NAV/config.py" --shell "$CONFIG")"
running() { [ -n "$(docker ps -q -f "name=^$NAME\$")" ]; }
ros() { echo "source /opt/ros/jazzy/setup.bash; exec $*"; }

case $mode in
  drive)
    running || die "simulation is not running. Start it first: run_sim map"
    exec docker exec -it "$NAME" bash -c "$(ros ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:="$TELEOP_SPEED" -p turn:="$TELEOP_TURN")" ;;
  save)
    [[ "$name" =~ ^[A-Za-z0-9_-]+$ ]] || die "usage: save <name>  (letters, numbers, _ and - only)"
    running || die "simulation is not running, nothing to save"
    docker exec "$NAME" bash -c "$(ros ros2 run nav2_map_server map_saver_cli -f "/rig/Simulation/maps/$name" --ros-args -p use_sim_time:=true)" \
      || die "map not saved (no map yet?)"
    echo "Saved: $HERE/maps/$name.pgm and .yaml"
    exit ;;
esac

if [ -n "$map" ]; then
  [[ "$map" =~ ^[A-Za-z0-9_-]+$ ]] && [ -f "$HERE/maps/$map.yaml" ] || die "no saved map '$map' in $HERE/maps"
fi
[ "$mode" != calibrate ] || [ -f "$HERE/calibrate.py" ] || die "calibrate.py is not there yet"
[ -z "$(docker ps -aq -f "name=^$NAME\$")" ] || die "a '$NAME' container already exists (already running?). Stop it: docker stop $NAME"
docker image inspect "$IMG" >/dev/null 2>&1 || { echo "First run: building $IMG (several GB, takes a while)..."; docker build -t "$IMG" "$HERE"; }
mkdir -p "$HERE/maps"

# [cheesecake] fixed domain + localhost discovery: cannot talk to a real robot on the LAN
args=(--rm --init --name "$NAME" --user "$(id -u):$(id -g)" -e HOME=/tmp
  -e ROS_DOMAIN_ID=77 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST -e GZ_PARTITION=rig_sim
  -v "$ROOT:/rig:ro" -v "$HERE/maps:/rig/Simulation/maps")
[[ $mode = test || $mode = calibrate ]] && gui=false
if [ $gui = true ]; then
  [ -e /dev/dxg ] && [ -d /mnt/wslg ] || die "no WSL graphics (/dev/dxg, /mnt/wslg). Run 'wsl --update' in Windows, or use: map --headless"
  args+=(--device /dev/dxg -v /usr/lib/wsl:/usr/lib/wsl -e LD_LIBRARY_PATH=/usr/lib/wsl/lib -e GALLIUM_DRIVER=d3d12
    -v /tmp/.X11-unix:/tmp/.X11-unix -v /mnt/wslg:/mnt/wslg -e DISPLAY=:0)
else
  args+=(-e LIBGL_ALWAYS_SOFTWARE=1)
fi
[[ $mode = map || $mode = nav ]] && args+=(-p "127.0.0.1:$WEB_PORT:$WEB_PORT" -p 127.0.0.1:8081:8081)

# [cheesecake] PIN goes over stdin: never in arguments, env or docker inspect
pin=
if [ $mode = twin ]; then
  read -rsp "Robot panel PIN (Enter if none): " pin || true; echo
  args+=(-i -e GZ_PARTITION=rig_twin)
  map=$robot
fi

stop() { docker stop -t 15 "$NAME" >/dev/null 2>&1 || true; }
trap 'echo; echo "Stopping..."; stop; exit 130' INT
trap 'stop; exit 143' TERM HUP
docker run "${args[@]}" "$IMG" bash /rig/Simulation/run_sim.sh _inside "$mode" "$gui" "$map" <<< "$pin" &
rc=0
wait $! || rc=$?
exit $rc
