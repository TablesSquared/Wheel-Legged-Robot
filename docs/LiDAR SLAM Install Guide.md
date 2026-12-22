---
type: project
tags: [robot, ros2, lidar, slam, raspberry-pi]
created: 2026-12-22
updated: 2026-12-22
sources: 0
---

# LiDAR SLAM Install Guide (STL-19P + slam_toolbox)

> [!note] Superseded 2026-12-22 by [[SLAM Navigation/README|SLAM Navigation]] (scripts + navigation). Kept for reference.

Install guide for 2D SLAM on the [[Wheel-Legged Robot]] ("RIG-BIPED") Raspberry Pi, using an LDROBOT STL-19P LiDAR. Status: **unverified on hardware**; written from vendor docs on 2026-12-22.

## 1. Overview

```mermaid
flowchart LR
  L[STL-19P] -- UART 230400 --> U[USB-UART adapter] --> D[ldlidar_stl_ros2_node]
  D -- /scan --> S[slam_toolbox]
  O[odom -> base_link TF] --> S
  T[base_link -> base_laser static TF] --> S
  S -- /map + map -> odom TF --> R[RViz2 on laptop]
```

| Choice | Pick | Why |
|---|---|---|
| LiDAR driver | `ldrobotSensorTeam/ldlidar_stl_ros2` (vendor), LD19 mode | STL-19P uses the LD19 protocol (KaiaAI LDS wiki). Plain node, no lifecycle steps. |
| Fallback driver | `Myzhar/ldrobot-lidar-ros2` | Tested on Humble and Jazzy, but lifecycle node and LD19 only. Use if the vendor driver misbehaves. |
| SLAM | `slam_toolbox` (apt) | Default 2D SLAM for ROS 2 / Nav2; prebuilt for Jazzy. |

## 2. Requirements

| Item | Value | Status |
|---|---|---|
| Pi OS | Ubuntu 24.04 + ROS 2 Jazzy | confirmed (wiki, 2026-11) |
| Pi model | Pi 4 or Pi 5 | unverified, check `cat /proc/device-tree/model` |
| LiDAR | LDROBOT STL-19P, 5 V supply, one-way UART | confirmed (datasheet) |
| Serial | 230400 baud, 8N1, no flow control | confirmed (LD19 manual, D500 kit) |
| Adapter | USB-UART board from the kit (CP2102 or similar) | estimated |
| Laptop | ROS 2 Jazzy for RViz2, same network and `ROS_DOMAIN_ID` | optional |

> [!warning] Port clash
> The ESP32 link already uses a USB-RS485 adapter (2,000,000 baud). Both adapters may enumerate as `/dev/ttyUSB0` / `ttyUSB1` in random order. Use the stable `/dev/serial/by-id/...` path (step 3.2), not `ttyUSB0`.

## 3. Setup

### 3.1 Base packages

```bash
sudo apt update
sudo apt install -y ros-jazzy-slam-toolbox ros-jazzy-tf2-ros ros-jazzy-rviz2 git python3-colcon-common-extensions
source /opt/ros/jazzy/setup.bash
```

### 3.2 Serial port and permissions

```bash
# [cheesecake] plug the LiDAR adapter in, then find its stable name
ls -l /dev/serial/by-id/
# [cheesecake] permanent access instead of chmod 777
sudo usermod -aG dialout $USER   # log out and back in
```

Note the `by-id` path for the LiDAR adapter, e.g. `/dev/serial/by-id/usb-Silicon_Labs_CP2102_..-if00-port0`.

Quick raw check (should print a stream of bytes starting with `54 2c`, the LD19 packet header):

```bash
stty -F /dev/serial/by-id/<lidar-adapter> 230400 raw
timeout 2 xxd /dev/serial/by-id/<lidar-adapter> | head
```

### 3.3 Build the LiDAR driver

Put it in the robot workspace (`~/ros_ws`) or its own workspace; own workspace shown so it cannot break `wheeled_legged_pkg`.

```bash
mkdir -p ~/ldlidar_ws/src && cd ~/ldlidar_ws/src
git clone https://github.com/ldrobotSensorTeam/ldlidar_stl_ros2.git
```

**Jazzy / GCC 13 fix (issue #23):** the build fails with `'pthread_mutex_init' was not declared in this scope`. In `ldlidar_stl_ros2/ldlidar_driver/include/logger/log_module.h` (path may differ, search for it), uncomment `#include <pthread.h>` under the Linux `#else` branch.

```bash
grep -rn "pthread.h" ~/ldlidar_ws/src/ldlidar_stl_ros2   # [cheesecake] find the commented line
cd ~/ldlidar_ws && colcon build
echo "source ~/ldlidar_ws/install/setup.bash" >> ~/.bashrc && source ~/.bashrc
```

### 3.4 Configure the launch file

Edit `~/ldlidar_ws/src/ldlidar_stl_ros2/launch/ld19.launch.py`, then rebuild:

| Parameter | Default | Set to |
|---|---|---|
| `product_name` | `LDLiDAR_LD19` | keep (STL-19P = LD19 protocol) |
| `topic_name` | `scan` | keep |
| `frame_id` | `base_laser` | keep |
| `port_name` | `/dev/ttyUSB0` | the `by-id` path from 3.2 |
| `port_baudrate` | `230400` | keep |
| `laser_scan_dir` | `True` (CCW) | flip if the map is mirrored |
| `enable_angle_crop_func` | `False` | `True` + `angle_crop_min/max` (deg) to hide robot body/legs from the scan |
| static TF `base_link -> base_laser` | `0 0 0.18 0 0 0` (x y z yaw pitch roll, m/rad) | measured LiDAR position on the robot |

## 4. Operation

### 4.1 LiDAR alone

```bash
ros2 launch ldlidar_stl_ros2 ld19.launch.py
ros2 topic hz /scan        # [cheesecake] expect ~10 Hz
ros2 topic echo /scan --once | head -20
```

### 4.2 Odometry (needed by slam_toolbox)

slam_toolbox needs an `odom -> base_link` TF. Check whether the robot already gives one:

```bash
ros2 run tf2_ros tf2_echo odom base_link
```

| Result | Do |
|---|---|
| Prints transforms | Good, `wl_base_node` publishes odometry. Go to 4.3. |
| `frame does not exist` | Bench test only: fake it with `ros2 run tf2_ros static_transform_publisher --frame-id odom --child-frame-id base_link`. Map only while the robot is still or moved slowly. Real fix: wheel odometry from `wl_base_node`, or laser odometry (`rf2o_laser_odometry`, unverified on Jazzy). |

### 4.3 Run SLAM

```bash
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=false
```

On the laptop: `rviz2`, Fixed Frame `map`, add `Map` (`/map`) and `LaserScan` (`/scan`). Drive slowly.

Save the map:

```bash
ros2 run nav2_map_server map_saver_cli -f ~/maps/room1   # [cheesecake] needs ros-jazzy-nav2-map-server
```

## 5. Architecture

| Frame / topic | Published by |
|---|---|
| `/scan` (`sensor_msgs/LaserScan`) | `ldlidar_stl_ros2_node` |
| `base_link -> base_laser` | static TF in `ld19.launch.py` |
| `odom -> base_link` | robot odometry (unknown, see 4.2) |
| `map -> odom`, `/map` | `slam_toolbox` |

Tuning lives in `/opt/ros/jazzy/share/slam_toolbox/config/mapper_params_online_async.yaml`; copy it and pass `slam_params_file:=<copy>`. Frame names there must match: `odom_frame: odom`, `base_frame: base_link`, `scan_topic: /scan`.

## 6. Debugging

| Symptom | Likely cause / fix |
|---|---|
| `communication is abnormal` | Wrong port (got the RS485 adapter), wrong baud, or no 5 V power. Re-check 3.2. |
| `Permission denied` on port | Not in `dialout` group or not logged out yet. |
| Build error `pthread_mutex_*` | Apply the 3.3 fix. |
| `/scan` OK, no `/map` | Missing `odom -> base_link` TF. Check `ros2 run tf2_tools view_frames`. |
| Map mirrored | Flip `laser_scan_dir`. |
| Map smeared / doubled | Odometry bad or robot moved too fast; wheel-leg pitch wobble also tilts the 2D scan. |
| Robot body shows as an obstacle ring | Enable angle crop. |

## 7. Limitations

- STL-19P is not named in the vendor driver's model list; LD19 mode is an inference from the shared protocol (KaiaAI LDS wiki). Confirm in step 4.1.
- Vendor README only states "Foxy and above"; Jazzy works per issue #23 after the header fix.
- A balancing biped pitches while driving, so the 2D scan plane tilts. Expect noise on the floor/ceiling; IMU-based pitch compensation is a later step.
- Pi model, CPU load and `wl_base_node` odometry are unknown until checked on the robot.

## References

- Vendor driver: <https://github.com/ldrobotSensorTeam/ldlidar_stl_ros2> (issue #23: pthread fix)
- Fallback driver: <https://github.com/Myzhar/ldrobot-lidar-ros2>
- STL-19P datasheet: <https://files.waveshare.com/wiki/D500-LiDAR-Kit/LDROBOT_STL-19P_Datasheet_EN_v1.0(1).pdf>
- D500 kit wiki: <https://www.waveshare.com/wiki/D500_LiDAR_Kit>
- Protocol family list: <https://github.com/kaiaai/LDS/wiki>
- slam_toolbox: <https://index.ros.org/p/slam_toolbox/>
- Pi + LiDAR SLAM on Jazzy (official tutorial): <https://docs.ros.org/en/jazzy/p/create3_lidar_slam>
