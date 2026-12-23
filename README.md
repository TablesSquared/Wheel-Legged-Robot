# BIPED (RIG-BIPED wheel-legged robot)

Wheel-legged robot: Raspberry Pi (Ubuntu 24.04, ROS 2 Jazzy) + ESP32 balance controller.

## Repo layout

| Folder | What it is |
|---|---|
| `_base/` | Original vendor program and files, unedited (firmware, ROS 2 package `wheeled_legged_pkg`, URDF, STL, manuals). Both copies as found. |
| `SLAM Navigation/` | Our code: LiDAR (LDROBOT STL-19P) + slam_toolbox mapping + Nav2 navigation + people/wall detector. Launches ROS nodes on top of the vendor `wl_base_node`. |
| `Simulation/` | Gazebo sim of the robot (Windows + WSL2 + Docker), calibration/mapping/navigation tests, live twin. See `Simulation/README.md`. |
| `CAD/` | STEP parts and assemblies, renders, draft top case and Pi + LiDAR housing (not printed). See `CAD/README.md`. |
| `Charging Dock/` | Pogo-pin charging dock design: README + BOM. Design only, not built. |
| `docs/` | Pi SSH note, old LiDAR install guide (superseded by `SLAM Navigation/README.md`). |

## Just want to run the map?

Step-by-step guide with screenshots: [`SLAM Navigation/QUICKSTART.md`](SLAM%20Navigation/QUICKSTART.md)

![Web view](SLAM%20Navigation/images/web-blocks.png)

## Install on the robot (SLAM + navigation)

1. ROS 2 Jazzy. Skip if `ls /opt/ros` shows `jazzy`. Otherwise follow `SLAM Navigation/install.txt` step "Install ROS 2 Jazzy" (official apt repo, `ros-jazzy-desktop` for RViz2). Check: `printenv ROS_DISTRO` prints `jazzy`.
2. This repo and the SLAM setup:

```bash
git clone https://github.com/TablesSquared/BIPED.git ~/BIPED
ln -s ~/BIPED/"SLAM Navigation" ~/slam_nav   # docs use ~/slam_nav
cd ~/slam_nav
nano program_config_files/slam_config.json   # set lidar.port, check lidar.tf / lidar.ccw
chmod +x run.sh install.sh config.py scan_objects.py web_view.py diagnose.sh
./install.sh
# log out and back in once (dialout group)
```

Run (vendor base node must already be running: `ros2 run wheeled_legged_pkg wl_base_node`, remote SWA = 2):

```bash
./run.sh lidar    # check LiDAR only
./run.sh map      # start mapping in the background, then drive around
./run.sh map      # run again: saves maps/map_<date>_<time> and stops
./run.sh nav      # navigate on the saved map
```

`lidar`, `map` and `nav` also start a web view and print its address (`http://<pi-ip>:8080`); open it on any device on the same network.

`map` and `nav` also start a control page that **can move the robot** (`http://<pi-ip>:8081`, PIN printed by `run.sh`). Keep the RC remote in hand. Not yet tested on the real robot.

Something wrong: `./diagnose.sh` prints an error code; look it up in `SLAM Navigation/TROUBLESHOOTING.md`.

Full steps: `SLAM Navigation/install.txt`. Handover doc: `SLAM Navigation/README.md`.

## Interface between the two halves

From `_base/电机版轮足开源资料/3.ROS2包/wheeled_legged_pkg/src/wl_base_node.cpp`:

| Topic / frame | Direction | Type |
|---|---|---|
| `/cmd_vel` | Nav2 to base | `geometry_msgs/Twist` |
| `/odom` | base to Nav2 | `nav_msgs/Odometry` |
| TF `odom` to `base_link` | base | broadcast |
| `/imu/data` | base | `sensor_msgs/Imu` |

`robot.base_frame` in `slam_config.json` must stay `base_link` to match.
