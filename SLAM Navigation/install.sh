#!/usr/bin/env bash
# [cheesecake] one-time setup on the Pi (Ubuntu 24.04 + ROS 2 Jazzy). Safe to re-run.
# [cheesecake] usage: ./install.sh            normal install
# [cheesecake]        ./install.sh --desktop  also install a minimal desktop so RViz2 runs on the Pi screen
# [cheesecake]        ./install.sh --config program_config_files/other.json [--desktop]
set -eo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
CONFIG="$HERE/program_config_files/slam_config.json"
if [ "${1:-}" = "--config" ]; then
  CONFIG="${2:?usage: ./install.sh --config <file> [--desktop]}"
  shift 2
fi
# [cheesecake] python3 ships with Ubuntu 24.04; config.py validates the json and prints shell variables
eval "$(python3 "$HERE/config.py" --shell "$CONFIG")"

# [cheesecake] checks
. /etc/os-release
[ "$VERSION_ID" = "24.04" ] || echo "WARNING: expected Ubuntu 24.04, found $VERSION_ID"
[ -f /opt/ros/jazzy/setup.bash ] || { echo "ERROR: ROS 2 Jazzy not found in /opt/ros/jazzy"; exit 1; }
# [cheesecake] ROS setup files reference unset variables, so source them before set -u
source /opt/ros/jazzy/setup.bash
set -u

# [cheesecake] packages
sudo apt update
sudo apt install -y \
  ros-jazzy-slam-toolbox ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-rviz2 ros-jazzy-teleop-twist-keyboard ros-jazzy-tf2-ros ros-jazzy-tf2-tools \
  git python3-colcon-common-extensions python3-yaml
if [ "${1:-}" = "--desktop" ]; then
  sudo apt install -y ubuntu-desktop-minimal
fi

# [cheesecake] serial access without chmod 777 (takes effect after logout/login)
sudo usermod -aG dialout "$USER"

# [cheesecake] lidar driver
mkdir -p "$LDLIDAR_WS/src"
if [ ! -d "$LDLIDAR_WS/src/ldlidar_stl_ros2" ]; then
  git clone https://github.com/ldrobotSensorTeam/ldlidar_stl_ros2.git "$LDLIDAR_WS/src/ldlidar_stl_ros2"
fi
# [cheesecake] pthread.h fix: upstream issue #23, the include is commented out in log_module.h
LOGH=$(find "$LDLIDAR_WS/src/ldlidar_stl_ros2" -name log_module.h | head -1)
[ -n "$LOGH" ] || { echo "ERROR: log_module.h not found; upstream layout changed (README section 7)"; exit 1; }
sed -i 's|^\(\s*\)//\s*#include <pthread.h>|\1#include <pthread.h>|' "$LOGH"
grep -q '^\s*#include <pthread.h>' "$LOGH" || { echo "ERROR: pthread.h fix not applied in $LOGH"; exit 1; }
(cd "$LDLIDAR_WS" && colcon build)

# [cheesecake] editable copies of the stock parameter files, patched once on first copy (never overwrites edits)
patch_params() {
  python3 - "$1" "$BASE_FRAME" "$MAX_VX" "$MAX_WZ" <<'EOF'
import sys, yaml
path, frame, vx, wz = sys.argv[1], sys.argv[2], float(sys.argv[3]), float(sys.argv[4])
with open(path) as f:
    d = yaml.safe_load(f)
def fix(o):
    if isinstance(o, dict):
        return {k: fix(v) for k, v in o.items()}
    if isinstance(o, list):
        return [fix(v) for v in o]
    return frame if o in ('base_footprint', 'base_link') else o
d = fix(d)
vs = d.get('velocity_smoother', {}).get('ros__parameters')
if vs is not None:
    vs['max_velocity'] = [vx, 0.0, wz]
    vs['min_velocity'] = [-vx, 0.0, -wz]
with open(path, 'w') as f:
    yaml.safe_dump(d, f, sort_keys=False)
text = open(path).read()
for old in {'base_footprint', 'base_link'} - {frame}:
    if old in text:
        print(f'WARNING: {old} still appears in {path}; check it by hand')
print(f'patched {path}: base frame {frame}' + (f', speed cap {vx} m/s, {wz} rad/s' if vs is not None else ''))
EOF
}
mkdir -p "$MAPS_DIR"
if [ ! -f "$HERE/config/nav2_params.yaml" ]; then
  cp /opt/ros/jazzy/share/nav2_bringup/params/nav2_params.yaml "$HERE/config/"
  patch_params "$HERE/config/nav2_params.yaml"
fi
if [ ! -f "$HERE/config/slam_params.yaml" ]; then
  cp /opt/ros/jazzy/share/slam_toolbox/config/mapper_params_online_async.yaml "$HERE/config/slam_params.yaml"
  patch_params "$HERE/config/slam_params.yaml"
fi

chmod +x "$HERE/run.sh" "$HERE/scan_objects.py" "$HERE/config.py" "$HERE/web_view.py" "$HERE/panel.py" "$HERE/diagnose.sh"
echo
echo "Done. Next: log out and back in (serial permission), set lidar.port in $CONFIG, then ./run.sh lidar"
