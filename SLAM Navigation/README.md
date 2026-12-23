---
type: project
tags: [robot, ros2, lidar, slam, nav2, raspberry-pi, handover]
created: 2026-12-22
updated: 2026-12-22
sources: 0
---

# RIG-BIPED SLAM and Navigation

Mapping, people/wall detection and autonomous navigation for the [[Wheel-Legged Robot]] ("RIG-BIPED"), running on its Raspberry Pi with an LDROBOT STL-19P 2D LiDAR. This folder is self-contained: copy it to the Pi, follow `install.txt`, and read this file for the why.

> [!warning] Status (2026-12-22)
> Written from vendor and ROS documentation. **Not yet run on the robot.** Tests so far, all off the robot: `scan_objects.py --selftest`, shell syntax checks, the `install.sh` param patcher on a sample file, and `run.sh lidar` start plus Ctrl+C and SIGTERM shutdown in WSL Ubuntu with ROS replaced by stub processes. ROS 2, the LiDAR and the robot base have not been exercised. Check every item in [Open items](#9-open-items-handover-checklist) before relying on it, and update this page as you go.

## 1. Overview

**What it does**

| Feature | How | File |
|---|---|---|
| Live map view on the Pi | RViz2 on the Pi's own screen | `run.sh map` / `run.sh nav` |
| Build a map of the lab (calibration scan) | `slam_toolbox`, robot driven by keyboard | `run.sh map` + `run.sh teleop` |
| Save the map | `nav2_map_server map_saver_cli` | `run.sh save <name>` |
| Navigate to a clicked goal | Nav2 (AMCL localisation + planner + controller) on the saved map | `run.sh nav <name>` |
| Avoid walls and people | Nav2 costmaps mark everything in `/scan` as an obstacle | `config/nav2_params.yaml` |
| Label people and walls | Leg-sized clusters = person, long straight clusters = wall | `scan_objects.py` |

**Normal workflow**

```mermaid
flowchart LR
  A[install.sh<br/>once] --> B[run.sh lidar<br/>check scan] --> C[run.sh map + teleop<br/>drive the lab] --> D[run.sh save lab] --> E[run.sh nav lab<br/>set pose, click goal]
```

**Files**

| Path | Purpose | Edit? |
|---|---|---|
| `README.md` | This handover document | Yes, keep it current |
| `install.txt` | Short step-by-step install checklist | When steps change |
| `install.sh` | One-time install (apt packages, LiDAR driver build, param copies). Re-runnable. | Rarely |
| `run.sh` | Starts each mode (`lidar`, `map`, `save`, `nav`, `teleop`) | Rarely |
| `scan_objects.py` | People/wall detector node | Tuning constants at top |
| `web_view.py` | Read-only web page of the map, scan, pose, people/walls and path (`--selftest` for an offline check) | No |
| `diagnose.sh` | Runs checks E01–E13 and prints a fix for each failure | No |
| `TROUBLESHOOTING.md` | Diagnosis codes and fixes | When checks change |
| `program_config_files/slam_config.json` | All robot settings: LiDAR, frames, speeds, detector, display, paths | **Yes, per robot** |
| `config.py` | Loads and checks the JSON (`--selftest` for an offline check) | No |
| `config/nav2_params.yaml` | Nav2 settings, copied from the Jazzy default by `install.sh` | **Yes, tune** |
| `config/slam_params.yaml` | slam_toolbox settings, copied from the Jazzy default | Only if mapping is poor |
| `maps/` | Saved maps (`<name>.yaml` + `<name>.pgm`) | Generated |

## 2. Requirements

| Item | Value | Status |
|---|---|---|
| Computer | Raspberry Pi 4 or 5 (Pi 5 recommended for Nav2 + RViz2 together) | Pi model unverified |
| OS | Ubuntu 24.04 + ROS 2 Jazzy in `/opt/ros/jazzy` | confirmed (wiki, 2026-11) |
| Screen | HDMI monitor + keyboard/mouse on the Pi, or a desktop session (`install.sh --desktop`) | needed for on-Pi RViz2 |
| LiDAR | LDROBOT STL-19P, 5 V, UART 230400 baud 8N1, ~10 Hz | confirmed (datasheet) |
| LiDAR link | USB-UART adapter from the kit | estimated |
| Robot base | `wheeled_legged_pkg` / `wl_base_node` on the Pi; ESP32 over USB-RS485 at 2,000,000 baud | confirmed (wiki) |
| Robot base must provide | `odom -> BASE_FRAME` TF (usually `base_link`) and accept velocity commands on `/cmd_vel` | **unknown, see Open items** |
| Network | Internet for `install.sh` | |

## 3. Setup

Follow `install.txt`. What each step does and why:

1. **Copy the folder** to the Pi (e.g. `~/slam_nav`). Files edited on Windows can get CRLF line endings, which break bash (`/usr/bin/env: 'bash\r'`). `install.txt` step 1 strips them.
2. **Find the LiDAR port** under `/dev/serial/by-id/`. The robot's RS485 adapter is also a USB serial device, so `/dev/ttyUSB0` can point at either one after a reboot. The `by-id` name never changes.
3. **Install ROS 2 Jazzy.** `install.sh` needs it. Check first: if `ls /opt/ros` shows `jazzy`, skip this step (the vendor image may already include it, since `wl_base_node` needs ROS). If `printenv ROS_DISTRO` then prints nothing, run only the last two lines below. Needs internet, about 2–3 GB of disk and 10–30 min on a Pi. Commands follow the [official deb install guide](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html).

   ```bash
   locale                                   # [cheesecake] must show UTF-8
   sudo apt install -y software-properties-common
   sudo add-apt-repository universe
   sudo apt update && sudo apt install -y curl
   export ROS_APT_SOURCE_VERSION=$(curl -fsSL -o /dev/null -w '%{url_effective}' https://github.com/ros-infrastructure/ros-apt-source/releases/latest | awk -F/ '{print $NF}')
   curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"
   sudo dpkg -i /tmp/ros2-apt-source.deb
   grep Suites /etc/apt/sources.list.d/ubuntu.sources   # [cheesecake] should list noble noble-updates noble-backports; add any missing
   sudo apt update && sudo apt upgrade -y
   sudo apt install -y ros-jazzy-desktop    # [cheesecake] RViz2 included; ros-jazzy-ros-base if headless
   sudo apt install -y ros-dev-tools
   echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
   source ~/.bashrc
   ```

   Verify: `printenv ROS_DISTRO` prints `jazzy`.
4. **Edit `program_config_files/slam_config.json`** (JSON: keep the quotes, commas and brackets):

   | Key | Meaning | Default |
   |---|---|---|
   | `lidar.port` | LiDAR adapter's stable path (**must set**) | `/dev/serial/by-id/CHANGE_ME` |
   | `lidar.baud` / `lidar.product_name` | Serial speed / driver model | `230400` / `LDLiDAR_LD19` |
   | `lidar.ccw` | Scan direction; flip if the map is mirrored | `true` |
   | `lidar.tf` | LiDAR position from the base frame: [x, y, z, yaw, pitch, roll] (m, rad) | `[0, 0, 0.18, 0, 0, 0]` |
   | `lidar.crop` | `enabled`, `min_deg`, `max_deg`: hide the robot's own body from the scan | off, 135–225° |
   | `robot.base_frame` | Child frame of the robot's odometry (`odom -> ?`) | `base_link` |
   | `robot.fake_odom` | Bench-only fixed odometry; `nav` refuses to run with it | `false` |
   | `speed.nav_max_vx` / `nav_max_wz` | Nav2 speed cap (m/s, rad/s), applied at install; capped at 1.0 / 3.0 | `0.15` / `0.5` |
   | `speed.teleop_speed` / `teleop_turn` | Keyboard teleop start speed | `0.1` / `0.4` |
   | `detector.*` | People/wall detector on/off and thresholds (m) | on; see 5 |
   | `slam.max_range` | LiDAR range slam_toolbox uses, m (STL-19P: 12 m) | `12.0` |
   | `slam.map_update_interval` | Seconds between map refreshes | `1.0` |
   | `slam.resolution` | Map cell size, m (smaller = sharper map, more CPU) | `0.025` |
   | `slam.min_travel` | Robot travel (m and rad) before SLAM adds a scan; `0.0` = every scan (LiDAR-only mapping); forced to `0.0` when `robot.fake_odom` is `true` | `0.0` |
   | `slam.scan_interval` | Minimum seconds between scans SLAM processes; raise it if the Pi lags | `0.2` |
   | `display.rviz` | Open RViz2 in `map` and `nav` modes | `true` |
   | `display.web` | Start the web view in `lidar`, `map` and `nav` modes (true/false) | `true` |
   | `display.web_port` | Web view port, whole number 1024–65535 | `8080` |
   | `display.panel` | Start the control panel (**moves the robot**) in `map` and `nav` modes (true/false) | `true` |
   | `display.panel_port` | Control panel port, 1024–65535, not equal to `web_port` | `8081` |
   | `paths.ldlidar_ws` / `paths.maps_dir` | Driver workspace / where maps are saved | `~/ldlidar_ws` / `maps` |

   Missing keys fall back to the defaults in `config.py`; a misspelt key, wrong type or out-of-range value stops the scripts with an error naming the key. For a second robot, copy the file (e.g. `program_config_files/robot_b.json`) and run `./install.sh --config program_config_files/robot_b.json`, then `./run.sh --config program_config_files/robot_b.json <mode>`.

   Set `robot.base_frame` **before** step 5, because `install.sh` patches the param files with it on first copy.
5. **`./install.sh`** does:
   - installs `slam_toolbox`, `navigation2`, `nav2_bringup`, `rviz2`, `teleop_twist_keyboard`, `tf2` tools;
   - adds the user to `dialout` (serial access; log out and in afterwards);
   - clones the vendor driver `ldlidar_stl_ros2` into `~/ldlidar_ws` and builds it. Before building it uncomments `#include <pthread.h>` in `log_module.h`; without it the build fails on Ubuntu 24.04 with `'pthread_mutex_init' was not declared in this scope` ([upstream issue #23](https://github.com/ldrobotSensorTeam/ldlidar_stl_ros2/issues/23)). The script stops with an error if the file is missing or the edit did not apply;
   - copies the stock `nav2_params.yaml` and `mapper_params_online_async.yaml` into `config/` **only if they are not already there**, and patches them once: every `base_footprint` or `base_link` frame value becomes `robot.base_frame`, and the Nav2 velocity smoother is capped at `speed.nav_max_vx` / `nav_max_wz`. Comments in the stock files are lost by this patch. Your later edits are never overwritten. To re-patch (e.g. after changing `BASE_FRAME`), delete `config/nav2_params.yaml` and `config/slam_params.yaml` and run `install.sh` again;
   - `--desktop` also installs `ubuntu-desktop-minimal`, needed only if the Pi runs Ubuntu Server with no desktop.

### LiDAR driver choice

| Option | Used? | Why |
|---|---|---|
| `ldrobotSensorTeam/ldlidar_stl_ros2` (vendor) in `LDLiDAR_LD19` mode | **Yes** | Plain node, simple. The STL-19P uses the LD19 protocol (KaiaAI LDS wiki), though the vendor does not list STL-19P by name. |
| `Myzhar/ldrobot-lidar-ros2` | Fallback | Tested on Jazzy, but a lifecycle node needing `configure`/`activate`, and the topic becomes `/ldlidar_node/scan`. Switch to it if the vendor driver misbehaves; then edit `start_lidar()` in `run.sh`. |

`run.sh` starts the driver with `ros2 run ... --ros-args -p ...` from `program_config_files/slam_config.json`, so the vendor launch file is never edited.

## 4. Operation

All commands are run from the folder on the Pi. `map` runs in the background: run `./run.sh map` again to save and stop. The other modes stop cleanly with Ctrl+C.

### 4.1 Check the LiDAR

```bash
./run.sh lidar
ros2 topic hz /scan              # second terminal; expect ~10 Hz
ros2 topic echo /people_count
```

### 4.2 Robot base checks and safety gate

**Do all of this once per robot, and again after any change to `wl_base_node` or the ESP32 firmware. Do not run `map` with the robot moving, or `nav` at all, until every box in this section is ticked in section 9.**

`run.sh` enforces part of it automatically:

| Mode | Refuses to start when |
|---|---|
| `map` | no `odom -> BASE_FRAME` transform within 10 s |
| `nav` | no `odom -> BASE_FRAME` transform, `/cmd_vel` missing, not `geometry_msgs/msg/Twist`, or nothing subscribes to it; or `robot.fake_odom = true` |

The checks prove the topics exist. They do **not** prove the robot moves correctly or stops safely. That needs the bench tests below.

**a) Inspect the TF tree** (with `wl_base_node` and `./run.sh lidar` running):

```bash
eval "$(python3 config.py --shell program_config_files/slam_config.json)"   # [cheesecake] loads BASE_FRAME into this terminal
ros2 run tf2_tools view_frames                  # [cheesecake] writes frames_<date>.pdf; open it
ros2 run tf2_ros tf2_echo odom "$BASE_FRAME"    # [cheesecake] should print Translation/Rotation lines
ros2 topic info /tf -v                          # [cheesecake] lists every node publishing TF
```

Expected tree: `odom -> BASE_FRAME -> base_laser`, one parent per frame. If the odometry's child frame is not `base_link` (e.g. `base_footprint`), set `BASE_FRAME` to it and re-patch (section 3, step 5). If a frame has two publishers, stop the extra one.

`"fake_odom": true` (in `robot`) publishes a fixed `odom -> BASE_FRAME`. It allows a bench test of mapping with the robot standing still, nothing more. `nav` refuses to run with it.

**b) Command path bench test.** Robot on a stand with wheels off the ground, or held by a second person. RC remote **SWA = 2**.

```bash
# [cheesecake] 0.05 m/s forward at 10 Hz; Ctrl+C after 3 s
ros2 topic pub --rate 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.05}}"
```

| Check | Pass when |
|---|---|
| Direction | Wheels turn forward. Repeat with `angular: {z: 0.3}`: robot turns left (counter-clockwise, ROS convention) |
| **Command timeout (watchdog)** | After Ctrl+C on the publisher, wheels stop within 0.5 s. If they keep turning, the base has no timeout: **add one in `wl_base_node` or the ESP32 before any autonomous run.** Nav2 can crash or lag, and the last command must not persist. |
| Base node killed | Ctrl+C `wl_base_node` while commanding: motors stop (ESP32-side timeout). Record what happens. |
| RC stop | SWA = 0 stops the motors while `/cmd_vel` is still being published. |
| Odometry | Push the robot 1 m by hand (or drive it): `tf2_echo odom "$BASE_FRAME"` changes by ~1 m in x |

**c) First drive.** Balancing on the floor, `./run.sh teleop`, open space, one person on the RC remote. Raise `speed.teleop_speed` only after the robot stays stable at the current speed.

### 4.3 Calibration scan (make a map)

1. Put the robot in a known start spot. RC remote **SWA = 2** (ROS 2 control).
2. `./run.sh map`. Mapping starts **in the background** and the command returns after about 10 s, printing the web view address. It keeps running if the SSH window is closed. RViz2 opens on the Pi's screen if `display.rviz` is `true`.
3. Drive **slowly** around the whole lab, with the RC remote or `./run.sh teleop` (starts at `speed.teleop_speed`, default 0.1 m/s; keys `q`/`z` change speed). Go back past the start point at the end so the map closes the loop.
4. Optional, while mapping: `./run.sh save lab` writes `maps/lab.yaml` and `maps/lab.pgm`.
5. `./run.sh map` **again**: it saves the map as `maps/map_<date>_<time>` and then stops everything. Log of the background run: `map.log`.

Check `maps/lab.pgm` in any image viewer: walls black, free space white, unknown grey. Redo the scan if walls are doubled or bent.

### 4.4 Navigate

1. `./run.sh nav lab`. RViz2 opens with the saved map.
2. **2D Pose Estimate**: click the robot's real position on the map and drag in the direction it faces. The green particle cloud should shrink onto the robot after it moves a little.
3. **Nav2 Goal**: click the destination and drag the final heading. The robot plans a path (global plan, along the map) and follows it while avoiding new obstacles seen by the LiDAR (local costmap).
4. To stop: SWA = 0 on the RC remote (motors stop). Ctrl+C stops Nav2, which only halts the robot if the base has the command timeout from 4.2 b.

### 4.5 See people and walls in RViz2

RViz2 does not show the detector by default: **Add → By topic → `/scan_objects` → MarkerArray**. Red cylinders = people, blue lines = walls. `/people_count` gives the number seen in the current scan.

### 4.6 Web view (phone or laptop)

`./run.sh lidar`, `map` and `nav` also start `web_view.py`, unless `display.web` is `false`. At start, `run.sh` prints a banner with the addresses: `http://<IPv4 of the Pi>:<port>` (one line per address) and `http://<hostname>.local:<port>`. Open one of them on any phone or laptop on the same network. No extra installs or internet connection are needed. The page has three views (buttons in the top bar): **2D map** (top-down), **Blocks** (occupied cells extruded into 3D cubes; the height is visual only, a 2D LiDAR measures no height) and **Cloud** (map points as a point cloud coloured by distance from the LiDAR, live scan in white). In the 3D views, drag to orbit and scroll or pinch to zoom. The cyan marker is the LiDAR's position and heading.

The page shows the SLAM map, LiDAR scan points (green), robot pose (white triangle), people (red), walls (blue) and the Nav2 path (yellow). It uses the `map` frame if available, otherwise `odom`, otherwise the base frame; the map is drawn only in the `map` frame. It refreshes every 0.5 s. It is read-only and cannot move the robot.

### 4.6b Control panel (drive from phone or laptop)

`./run.sh map` and `nav` also start `panel.py` and print its address and PIN (beginner steps: `QUICKSTART.md`). Unlike the web view it **moves the robot**.

- **Login:** 6-digit PIN in `.panel_pin` (owner-only, made on first start). `POST /login {"pin":"123456"}` sets the `rig` session cookie. 5 wrong PINs per device (20 overall) lock new logins for 60 s; logged-in devices are unaffected. Sessions end when the panel restarts.
- **One driver:** `POST /control` takes control (zero is sent first). Motion, height and goal commands from others get HTTP 409. STOP works from every logged-in device and frees control if the sender is not the driver. A silent driver loses control after 30 s; its goal is cancelled after 5 s.
- **Robot side safety:** zero after 0.4 s without a drive command; driving is disabled while `/odom` is missing or nothing subscribes to `/cmd_vel`.
- **Height:** 0.14–0.36 m, default 0.33 (vendor base). No `/cmd_posture` is sent until someone changes the height. After that the panel republishes at 5 Hz (the base reverts to 0.33 after 1 s of silence), ramping at 0.05 m/s from the measured, commanded or default height. STOP freezes the ramp. If any other node publishes `/cmd_posture` (e.g. the Cerebro adapter), the panel stops and shows that height until someone changes the height on the page. The hold is also dropped if the base is silent for 3 s.
- **Position (nav):** the saved map shows before localisation; the driver presses **Set position** (publishes `/initialpose`). RViz2 is not needed.
- `python3 panel.py --selftest` is the offline check. `--no-pin` is for the simulation only.

### 4.7 Diagnosis

When something fails, run `./diagnose.sh` (or `./diagnose.sh --config <file>`) first. It runs checks E01–E13, prints `PASS`, `FAIL`, `SKIP` or `INFO` with a one-line fix for each failure, and exits with the code of the first failure (`0` = all passed). Codes and fixes are in `TROUBLESHOOTING.md`.

The live checks (E08–E12) need the vendor base node and `./run.sh` running in other terminals. E08–E10 are skipped when `robot.fake_odom` is `true`.

## 5. Architecture

```mermaid
flowchart LR
  L[STL-19P] -- UART 230400 --> D[ldlidar_stl_ros2_node]
  D -- /scan --> S[slam_toolbox<br/>map mode]
  D -- /scan --> N[Nav2<br/>nav mode]
  D -- /scan --> P[scan_objects.py]
  P -- /scan_objects, /people_count --> R[RViz2 on Pi]
  S -- /map --> R
  N -- /cmd_vel --> B[wl_base_node]
  B -- odom TF --> S & N
  B -- RS485 2 Mbaud --> E[ESP32 + 6 motors]
  D -- /scan --> W[web_view.py]
  S -- /map --> W
  P -- /scan_objects --> W
  N -- /plan --> W
  W -- HTTP --> V[Phone / laptop browser]
```

**TF tree**

```
map ── odom ── BASE_FRAME ── base_laser   (static, lidar.tf in the config)
 ^       ^
 |       └─ robot base odometry (wl_base_node, UNVERIFIED) or robot.fake_odom
 └─ slam_toolbox (map mode) or AMCL (nav mode)
```

The stock Nav2 and slam_toolbox parameter files use `base_footprint` as the robot frame. `install.sh` replaces it with `robot.base_frame` (default `base_link`) so the files match the robot's odometry and no extra alias frame is needed. Check the real tree with section 4.2 a.

**Topics**

| Topic | Type | From → To |
|---|---|---|
| `/scan` | `sensor_msgs/LaserScan` | LiDAR driver → SLAM, Nav2, detector, web view |
| `/map` | `nav_msgs/OccupancyGrid` | slam_toolbox or map_server → RViz2, Nav2, web view |
| `/cmd_vel` | `geometry_msgs/Twist` (Jazzy default, `enable_stamped_cmd_vel: false`) | Nav2 / teleop → robot base |
| `/scan_objects` | `visualization_msgs/MarkerArray` | detector → RViz2, web view |
| `/people_count` | `std_msgs/Int32` | detector → anyone |
| `/plan` | `nav_msgs/Path` | Nav2 planner → web view |

`web_view.py` (node `web_view`) subscribes to `/map`, `/scan`, `/scan_objects`, `/plan` and TF, and serves the page over HTTP with the Python standard library.

**People and walls, two separate mechanisms**

- *Avoidance*: Nav2's local and global costmaps put every LiDAR hit into the obstacle layer and inflate around it. People and walls are avoided whether or not `scan_objects.py` runs.
- *Labelling*: `scan_objects.py` splits each scan into clusters wherever consecutive points are more than 0.10 m apart. A cluster 0.05–0.25 m wide with ≥3 points is a leg; two legs within 0.5 m are one person. A cluster ≥0.6 m long whose points stay within 0.05 m of a straight line is a wall. On a full 360° scan, the clusters at the start and end of the scan are joined when they touch, so an object across the scan seam is not split. Invalid ranges (`inf`, `nan`, outside `range_min`/`range_max`) are dropped. Constants are at the top of the file; `python3 scan_objects.py --selftest` checks the logic without ROS. Markers are cleared with `DELETEALL` each scan, which is safe because this node is the only publisher on `/scan_objects`.

## 6. Tuning (`config/nav2_params.yaml`)

Measure the robot first. Search the file for these keys and set them; apart from the frame names and the velocity smoother cap set by `install.sh`, the values are the stock Nav2 defaults (sized for a TurtleBot).

| Key (where) | Set to | Why |
|---|---|---|
| `robot_radius` (`local_costmap` and `global_costmap`) | half the robot's widest size + 0.05 m | Paths keep this clearance |
| `inflation_radius` (both costmaps) | `robot_radius` + 0.2–0.3 m | Keeps the robot off walls |
| Controller max forward speed (`FollowPath`: `vx_max` for MPPI or `max_vel_x` for DWB, whichever the file has) | start at 0.2 m/s | A balancing robot needs gentle commands |
| `max_velocity` / `min_velocity` (`velocity_smoother`) | already `speed.nav_max_vx`/`nav_max_wz` from install | Last limit before `/cmd_vel`; raise only after testing |
| `max_accel` / `max_decel` (`velocity_smoother`) | low, e.g. `[0.3, 0.0, 1.0]` / `[-0.5, 0.0, -1.0]` | Sudden speed changes upset the balance |
| `scan` `max_obstacle_height` / `raytrace_max_range` | leave, check after a test | 2D LiDAR, defaults fine |

Speed and acceleration limits come from the balance controller on the ESP32 and must be found by testing at low speed first.

## 7. Debugging

Run `./diagnose.sh` first; codes in `TROUBLESHOOTING.md`.

| Symptom | Likely cause / fix |
|---|---|
| `/opt/ros/jazzy/setup.bash: No such file` | ROS 2 not installed. Do the ROS step (section 3, step 3) |
| `/usr/bin/env: 'bash\r'` | CRLF line endings. `sed -i 's/\r$//' *.sh *.py` |
| `ERROR: lidar.port ... not found` | Set `lidar.port` in the config from `ls -l /dev/serial/by-id/` |
| `ERROR: config ...: unknown key` / `must be` / `is outside` | Typo or bad value in the JSON; the message names the key |
| `ERROR: LiDAR driver not built` | Run `./install.sh` (same `--config`) first |
| `ERROR: no odom -> <BASE_FRAME> transform` | `wl_base_node` not running, gives no odometry, or uses another frame name. Section 4.2 a |
| `ERROR: /cmd_vel missing ...` / `nothing subscribes to /cmd_vel` | The base does not take `/cmd_vel`. Open item: bridge node needed (section 9) |
| `ERROR: log_module.h not found` | Upstream driver changed layout. Find the file defining `pthread_mutex_init` usage and add `#include <pthread.h>` by hand, then `colcon build` in `~/ldlidar_ws` |
| `AMENT_TRACE_SETUP_FILES: unbound variable` | A script sourced ROS setup after `set -u`. Both scripts source first; keep it that way if you edit them |
| `WARNING: base_footprint still appears` (or `base_link`) | Open the named param file and change the remaining frame name to `robot.base_frame` by hand |
| Driver prints `communication is abnormal` | Wrong adapter (RS485 one), wrong baud, or LiDAR has no 5 V |
| `Permission denied` on the port | Not logged out since `install.sh` (dialout group) |
| Build error `pthread_mutex_init was not declared` | Fix not applied; run `install.sh` again or uncomment `#include <pthread.h>` in `log_module.h` by hand |
| `/scan` fine, no map | TF chain broken. `ros2 run tf2_tools view_frames` and look at the PDF (4.2 a) |
| Map mirrored | Flip `lidar.ccw` |
| Map smeared or doubled | Odometry wrong, driven too fast, or the robot pitching while balancing |
| Robot's own legs appear as an obstacle ring | `lidar.crop.enabled: true`, set the angles that see the body |
| Nav goal accepted, robot does not move | SWA not at 2, or the base ignores the commands. `ros2 topic echo /cmd_vel` while a goal runs; repeat bench test 4.2 b |
| Robot keeps moving after Ctrl+C | No command timeout in the base. SWA = 0 now; fix before any further autonomous run (4.2 b) |
| AMCL particles scatter, robot lost | Set 2D Pose Estimate again, closer to the real pose; check the map still matches the lab |
| RViz2 does not open | No desktop session on the Pi; `install.sh --desktop`, then log in on the Pi screen |
| People detected on table/chair legs | Expected with a 2D LiDAR; tune `LEG_MIN/LEG_MAX`, or add a camera later |

## 8. Limitations

- The STL-19P is not named in the vendor driver's model list; LD19 mode is an inference from the shared protocol.
- 2D LiDAR sees one horizontal slice. Table tops, overhangs and anything below or above the scan plane are invisible to both mapping and avoidance.
- The robot pitches while balancing, so the scan plane tilts. Expect noise and some floor hits; slow driving reduces it.
- People detection is a geometric heuristic: chair and table legs look like human legs, and a person standing side-on may be missed. There is no ROS 2 Jazzy leg-detector package (Mowito `ros2_leg_detector` targets Foxy), so the simple detector was written instead. A camera with a person detector is the upgrade path.
- Nav2 runs on the default TurtleBot-style tuning until section 6 is done.
- Running RViz2 on the Pi costs CPU. On a Pi 4, if Nav2 lags, view from a laptop with ROS 2 Jazzy on the same network instead.
- The web view has no login or password: anyone on the network can view it. It is read-only and cannot move the robot. Set `display.web` to `false` on an untrusted network.
- The control panel has a PIN but uses plain HTTP: someone who can sniff the network can read the PIN and session. Never expose port 8081 to the internet. Keep the RC remote as the backup stop.

## 9. Open items (handover checklist)

Tick and date each one as it is confirmed on the robot.

- [ ] Pi model and free CPU with `run.sh nav` + RViz2 running (`htop`).
- [ ] STL-19P works in `LDLiDAR_LD19` mode: `/scan` at ~10 Hz, sensible ranges.
- [ ] `lidar.tf` measured and set.
- [ ] **Odometry:** does `wl_base_node` publish `odom -> BASE_FRAME` (and `/odom`), and what is that frame called? If not, add wheel odometry from the wheel motor encoders in `wl_base_node`, or try laser odometry (`rf2o_laser_odometry`, Jazzy support unverified). Record the child frame name in `BASE_FRAME`.
- [ ] TF tree checked (4.2 a): one parent per frame, `odom -> BASE_FRAME -> base_laser`.
- [ ] **Velocity input:** does `wl_base_node` subscribe to `/cmd_vel` (`geometry_msgs/msg/Twist`)? Known so far: `/cmd_robot_joint` (all 6 joints by position, effort only). If there is no `/cmd_vel`, a small bridge node is needed: `/cmd_vel` → wheel commands, including a command timeout.
- [ ] **Safety gate (4.2 b) passed:** direction, command timeout ≤ 0.5 s, base-node-killed behaviour, RC stop, odometry distance. Record results and date here.
- [ ] Section 6 tuning done; safe max speed recorded here.
- [ ] Angle crop set if the body shows in the scan.
- [ ] First full lab map saved and checked.
- [ ] First successful Nav2 goal.

## 10. Change log

| Date | Change |
|---|---|
| 2026-12-22 | First version: install/run scripts, people/wall detector, docs. Not yet tested on hardware. |
| 2026-12-22 | Review round 1 (ChatGPT): run.sh stops only its own processes; preflight checks for odometry and `/cmd_vel`; base_footprint alias replaced by `BASE_FRAME` patch; speed caps; safety gate (4.2); scan seam join; targeted pthread fix; ROS setup sourced before `set -u`. |
| 2026-12-22 | Review round 2 (ChatGPT, PASS): faster cleanup (no zombie wait), TF commands use `BASE_FRAME`, install.txt safety summary matches README 4.2. |
| 2026-12-22 | Review round 3 (ChatGPT): run.sh children now receive SIGINT (bash ignores it for background jobs), so Ctrl+C shuts nodes down cleanly; cleanup polls process state instead of `$(jobs)` in a subshell. Tested in WSL Ubuntu with Python test children. |
| 2026-12-22 | Review round 4 (ChatGPT): no second SIGINT after a terminal Ctrl+C (children already got it); SIGTERM to run.sh forwards SIGINT. Both paths tested in WSL (3/3 clean exits, nothing left). Status note lists the off-robot tests. |
| 2026-12-22 | Review round 5 (ChatGPT): **PASS**, no critical/major/minor findings. Status note now names both shutdown tests. |
| 2026-12-22 | Settings moved from `config/robot.env` to `program_config_files/slam_config.json` (Tita-style JSON), loaded and checked by `config.py`; `--config <file>` on `install.sh` and `run.sh` for other robots; new settings: LiDAR model, detector on/off and thresholds, RViz on/off, map folder, driver path. |
| 2026-12-22 | Added ROS 2 Jazzy install step. |
| 2026-12-22 | Added web view (web_view.py) and diagnosis script (diagnose.sh, TROUBLESHOOTING.md). |
| 2026-12-22 | `slam` config section (range, map refresh, travel) applied at run time; bench mode (`fake_odom`) now uses every scan; smaller people/wall markers |
| 2026-12-22 | LiDAR-only SLAM verified in a ROS 2 Jazzy container with a simulated STL-19P (real run.sh, slam_toolbox, web_view): pose error mean 0.08 m / 0.8 deg over a 106 s handheld-style path. Defaults now 0.025 m resolution, every scan, 0.2 s scan interval. Web view: LiDAR marker, 2D / Blocks / Cloud views |
| 2026-12-22 | `run.sh map` is a toggle: first call starts mapping in the background (survives SSH logout), second call auto-saves `maps/map_<date>_<time>` and stops. Each node now runs in its own process group, so stopping also stops the programs `ros2 run` starts (before, TF publishers and the LiDAR driver were left running). Tested in the ROS 2 Jazzy container: 0 processes left after stop, stop in 3 s, Ctrl+C path clean. QUICKSTART.md added |

## References

- LiDAR driver (vendor): <https://github.com/ldrobotSensorTeam/ldlidar_stl_ros2> (issue #23: GCC 13 pthread fix)
- LiDAR driver (fallback): <https://github.com/Myzhar/ldrobot-lidar-ros2>
- STL-19P datasheet: <https://files.waveshare.com/wiki/D500-LiDAR-Kit/LDROBOT_STL-19P_Datasheet_EN_v1.0(1).pdf>
- LDROBOT protocol family: <https://github.com/kaiaai/LDS/wiki>
- slam_toolbox: <https://index.ros.org/p/slam_toolbox/>
- Nav2 docs: <https://docs.nav2.org/>
- Nav2 TwistStamped default (Jazzy = Twist): <https://docs.nav2.org/configuration/packages/configuring-velocity-smoother.html>
- Pi + LiDAR SLAM on Jazzy: <https://docs.ros.org/en/jazzy/p/create3_lidar_slam>
- Leg detector (Foxy, not used): <https://github.com/mowito/ros2_leg_detector>
- Earlier LiDAR-only notes: `../LiDAR SLAM Install Guide.md` (superseded by this folder)
