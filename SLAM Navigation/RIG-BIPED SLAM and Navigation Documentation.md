---
type: project
tags: [robot, ros2, slam, nav2, documentation, handover]
created: 2026-12-22
updated: 2026-12-22
sources: 0
---

# RIG-BIPED SLAM and Navigation Documentation

| | |
|---|---|
| **For** | Students taking over the RIG-BIPED wheel-legged robot; assumes basic Linux and ROS 2 |
| **Platform** | Raspberry Pi, Ubuntu 24.04, ROS 2 Jazzy |
| **LiDAR** | LDROBOT STL-19P (LD19 protocol, 230400 baud) |
| **Version** | v1, 22 Dec 2026 |
| **Owner** | [NAME] |

This document covers installing, running and extending the mapping and navigation system for the [[Wheel-Legged Robot]]. The robot builds a map of the lab with the LiDAR, saves it, and then navigates to points clicked on that map, while avoiding walls and people. Everything is viewed in RViz2 on the Pi's own screen; a read-only web page also shows it on a phone or laptop [refer to 2.4].

> [!warning] Status
> LiDAR-only mapping (no robot, `robot.fake_odom: true`) runs on the Pi and was tested in a ROS 2 Jazzy simulation (pose error about 0.08 m). Mapping and navigation **with the robot base have not been run yet**. The vendor source (`_base/.../wl_base_node.cpp`) shows `/odom`, the `odom -> base_link` transform and a `/cmd_vel` subscriber, but this is unconfirmed on the robot [refer to 3.4].

**Where to start**
- Just want to see the LiDAR map, no robot? → `QUICKSTART.md` (step by step, with screenshots)
- Setting up a new Pi? → [1. Installation](#1-installation)
- Pi already set up and you want to map or drive? → [2. Running](#2-running)
- Changing or adding features? → [3. System Explanation](#3-system-explanation)

The longer reference (debugging table, tuning, review history) is in `README.md` in the same folder.

## Contents
1. [Installation](#1-installation)
2. [Running](#2-running)
3. [System Explanation](#3-system-explanation)

---

## 1. Installation

Done once per Pi. Takes about 20–30 min, mostly downloads (up to about 60 min if ROS 2 is not installed yet).

### 1.1 Install ROS 2 Jazzy

The robot software needs ROS 2, including the vendor node (`ros2 run wheeled_legged_pkg wl_base_node`). The vendor image may already have it, so check first:

```bash
ls /opt/ros             # [cheesecake] shows jazzy = already installed
```

If `jazzy` is listed, skip to 1.2 (if `printenv ROS_DISTRO` prints nothing, run only the last two lines below first). Otherwise install it. This needs internet, about 2–3 GB and 10–30 min on a Pi. The desktop version includes RViz2, which is needed to view SLAM on the Pi.

```bash
sudo apt install -y software-properties-common
sudo add-apt-repository universe
sudo apt update && sudo apt install -y curl
export ROS_APT_SOURCE_VERSION=$(curl -fsSL -o /dev/null -w '%{url_effective}' https://github.com/ros-infrastructure/ros-apt-source/releases/latest | awk -F/ '{print $NF}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb
grep Suites /etc/apt/sources.list.d/ubuntu.sources   # [cheesecake] must list noble-updates and noble-backports; add them if missing
sudo apt update && sudo apt upgrade
sudo apt install ros-dev-tools ros-jazzy-desktop
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

Check: `printenv ROS_DISTRO` prints `jazzy`.

### 1.2 Copy the Folder to the Pi

With git (preferred). The repo is private, so log in first with `gh auth login` or a GitHub token. On the Pi:

```bash
git clone https://github.com/TablesSquared/Wheel-Legged-Robot.git ~/BIPED
ln -s ~/BIPED/"SLAM Navigation" ~/slam_nav   # [cheesecake] keeps every ~/slam_nav command in this doc valid
```

Later updates: `cd ~/BIPED && git pull`.

Without GitHub access, copy from the laptop instead (replace the user name and IP; `hostname -I` on the Pi shows the IP):

```bash
scp -r "SLAM Navigation" student@192.168.1.50:~/slam_nav
```

Then on the Pi:

```bash
cd ~/slam_nav
sed -i 's/\r$//' *.sh *.py   # [cheesecake] removes Windows line endings
chmod +x install.sh run.sh scan_objects.py config.py web_view.py diagnose.sh
```

### 1.3 Connect the LiDAR

Plug the STL-19P into the Pi through its USB-UART adapter (the LiDAR runs on 5 V). Then find its port:

```bash
ls -l /dev/serial/by-id/
```

The robot's ESP32 adapter (USB-RS485) also shows up here. To tell them apart, unplug the LiDAR, run the command again, and see which entry disappears. Always use this `by-id` path, not `/dev/ttyUSB0`, because the two adapters can swap numbers after a reboot.

### 1.4 Edit the Settings

Open `program_config_files/slam_config.json` and set (JSON: keep the quotes, commas and brackets):

| Setting | What to put | Example |
|---|---|---|
| `lidar.port` | The `by-id` path from 1.3 | `"/dev/serial/by-id/usb-Silicon_Labs_CP2102_...-if00-port0"` |
| `robot.base_frame` | The frame the robot's odometry uses (usually `base_link`) | `"base_link"` |
| `lidar.tf` | Where the LiDAR sits on the robot: x y z (m), yaw pitch roll (rad) | `[0.0, 0.0, 0.18, 0.0, 0.0, 0.0]` |
| `display.web` | Web view on or off (default on) [refer to 2.4] | `true` |
| `display.web_port` | Web view port, 1024–65535 | `8080` |

Check the file with `python3 config.py --shell program_config_files/slam_config.json`: it prints the settings, or an error naming any misspelt key or bad value. Other settings (detector thresholds, RViz on/off, map folder) are listed in `README.md` section 3.

Leave the speed settings (`speed.nav_max_vx` 0.15 m/s, `speed.teleop_speed` 0.1 m/s) at their defaults for the first runs. Set `robot.base_frame` before 1.5, because the installer writes it into the Nav2 and SLAM settings files.

### 1.5 Run the Installer

```bash
./install.sh             # [cheesecake] add --desktop if the Pi has no desktop yet
```

This installs slam_toolbox, Nav2, RViz2 and keyboard teleop, then downloads and builds the LiDAR driver. **Log out and back in** afterwards so the serial port permission takes effect.

### 1.6 Check It Works

```bash
./run.sh lidar
ros2 topic hz /scan      # [cheesecake] in a second terminal; should read about 10 Hz
```

If `/scan` shows about 10 Hz, installation is done. If not, see the debugging table in `README.md`.

[Back to contents](#contents)

---

## 2. Running

All commands are run from `~/slam_nav`. `map` runs in the background until you run `./run.sh map` again; Ctrl+C stops the other modes. **One person always holds the RC remote: SWA = 0 stops the motors, SWA = 2 hands control to ROS 2.**

| Command | What it does |
|---|---|
| `./run.sh lidar` | LiDAR and people/wall detector only |
| `./run.sh map` | Starts mapping in the background; run it **again** to save the map and stop |
| `./run.sh teleop` | Drive with the keyboard (second terminal) |
| `./run.sh save <name>` | Saves the current map to `maps/<name>` |
| `./run.sh nav <name>` | Navigates on a saved map |

### 2.1 Safety Check (First Time Only)

Before the robot ever moves on its own, prove that it stops when it should. With `wl_base_node` running, the wheels off the ground and SWA = 2:

```bash
ros2 topic pub --rate 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.05}}"
```

1. The wheels should turn forward.
2. Press Ctrl+C on that command; the wheels must stop within 0.5 s. If they keep turning, **stop here**: the base needs a command timeout before anything else.
3. Switch SWA to 0; the motors must stop.

The full checklist is in `README.md` section 4.2. `run.sh` also refuses to map or navigate if odometry or `/cmd_vel` is missing.

### 2.2 Make a Map

1. Place the robot at a known starting spot, SWA = 2.
2. `./run.sh map`. Mapping starts in the background and prints the web view address [refer to 2.4]. You can close the SSH window; mapping keeps going.
3. Drive **slowly** around the whole lab with the RC remote (or `./run.sh teleop` in a terminal) and finish back at the start, so the map joins up.
4. `./run.sh map` again. It saves the map as `maps/map_<date>_<time>.pgm` and `.yaml`, then stops everything.

To save under your own name while mapping, run `./run.sh save lab` before step 4.

Open `maps/lab.pgm` to check it: walls black, free space white, unknown grey. If walls look doubled or bent, drive the lab again more slowly.

[SCREENSHOT: RViz2 during mapping]

### 2.3 Navigate

1. `./run.sh nav lab`. RViz2 opens with the saved map.
2. Click **2D Pose Estimate**, then click where the robot actually is and drag in the direction it faces.
3. Click **Nav2 Goal**, then click the destination. The robot plans a route and drives it, going around anything new the LiDAR sees.

To see detected people (red) and walls (blue) in RViz2: **Add → By topic → `/scan_objects` → MarkerArray**.

[SCREENSHOT: RViz2 during navigation with a goal set]

### 2.4 Web View

`./run.sh lidar`, `map` and `nav` also start a web page. At start, `run.sh` prints its addresses (`http://<IP of the Pi>:8080` and `http://<hostname>.local:8080` by default). Open one on any phone or laptop on the same network; no internet is needed.

The page shows the map, LiDAR points (green), the LiDAR's position and heading (cyan), people (red), walls (blue) and the planned path (yellow). It only displays data and cannot move the robot. It has no password, so anyone on the network can view it.

The buttons in the top bar switch between three views. In the 3D views, drag to orbit and scroll or pinch to zoom.

| View | Shows |
|---|---|
| **2D map** | Top-down map: white free, black walls, grey unknown |
| **Blocks** | Walls as 3D blocks (the height is visual only; the LiDAR measures one flat slice) |
| **Cloud** | Wall points as a point cloud, blue near the LiDAR to red far; live scan in white |

![2D map view](images/web-2d.png)

![Blocks view](images/web-blocks.png)

![Cloud view](images/web-cloud.png)

*Screenshots from a simulated test room. Step-by-step use: `QUICKSTART.md`.*

### 2.5 When Something Fails

Run the diagnosis first:

```bash
./diagnose.sh            # [cheesecake] add --config <file> for another robot
```

Each check (E01–E13) prints `PASS`, `FAIL`, `SKIP` or `INFO`, with a one-line fix for each failure. Fix the first failure and run it again; look up its code in `TROUBLESHOOTING.md`. For the live checks (E08–E12), keep `wl_base_node` and `./run.sh` running in other terminals. E08–E10 are skipped when `robot.fake_odom` is `true`.

[Back to contents](#contents)

---

## 3. System Explanation

This section is for whoever extends the system next.

### 3.1 How the Parts Connect

```mermaid
flowchart LR
  L[STL-19P LiDAR] -- /scan --> S[slam_toolbox<br/>map mode]
  L -- /scan --> N[Nav2<br/>nav mode]
  L -- /scan --> P[scan_objects.py<br/>people/walls]
  S -- /map --> R[RViz2 on Pi]
  P -- markers --> R
  N -- /cmd_vel --> B[wl_base_node]
  B -- odometry --> S
  B -- odometry --> N
  B -- RS485 2 Mbaud --> E[ESP32 + motors]
```

*Figure 1. Data flow between the LiDAR, mapping, navigation and the robot base.*

- **Mapping (slam_toolbox)** matches each LiDAR scan against the map so far and works out where the robot is while drawing the map.
- **Navigation (Nav2)** loads the saved map, locates the robot on it (AMCL), plans a route, and sends speed commands on `/cmd_vel`.
- **Obstacle avoidance** comes from Nav2's costmaps, which treat every LiDAR point as an obstacle. People and walls are avoided even without the detector.
- **The detector (`scan_objects.py`)** only labels things for display. It splits each scan into clusters; a cluster 5–25 cm wide is a leg, two legs within 50 cm are one person, and a straight cluster longer than 60 cm is a wall.
- **The web view (`web_view.py`)** is one more node: it reads the map, scan, detector markers, path and TF, and serves them as a web page. To show something new, subscribe to its topic in `WebView.__init__`, include the data in the snapshot sent by `tick`, and draw it in the `PAGE` script.

### 3.2 Files

| File | Purpose | Change it when |
|---|---|---|
| `program_config_files/slam_config.json` | All robot settings: LiDAR, frames, speeds, detector, RViz, paths | Setting up or tuning the robot; copy it for another robot and use `--config` |
| `config.py` | Loads and checks the settings file | Adding a new setting |
| `config/nav2_params.yaml` | Nav2 settings (made by the installer) | Tuning navigation [refer to 3.3] |
| `config/slam_params.yaml` | Mapping settings (made by the installer) | Maps come out poor |
| `run.sh` | Starts each mode, checks odometry and `/cmd_vel` first | Adding a new mode or node |
| `install.sh` | One-time install; safe to run again | Adding a package |
| `scan_objects.py` | People/wall detector | Changing detection; thresholds are at the top |
| `web_view.py` | Read-only web page of the robot's view | Showing more data on the page |
| `diagnose.sh` | Checks the set-up and reports a code and fix | Adding a new check |
| `TROUBLESHOOTING.md` | What each diagnosis code means | A check is added or changed |
| `maps/` | Saved maps | Generated |

### 3.3 Tuning Before Real Use

In `config/nav2_params.yaml`, set `robot_radius` (both costmaps) to half the robot's widest size plus 5 cm, and `inflation_radius` about 20–30 cm larger. Raise speeds slowly from the 0.15 m/s cap; a balancing robot tips if commands change too quickly.

### 3.4 Open Items

| Item | Why it matters |
|---|---|
| Does `wl_base_node` publish odometry (`odom -> base_link`)? | Mapping and navigation both need it. If not, add wheel-encoder odometry to the base node. |
| Does `wl_base_node` subscribe to `/cmd_vel`? | Nav2 drives the robot through it. If not, write a small bridge node that turns `/cmd_vel` into wheel commands. |
| Does the STL-19P work in the driver's LD19 mode? | Expected from the shared protocol, but not tested. |
| Robot measurements and safe top speed | Needed for 3.3. |

### 3.5 Ideas for Expansion

- **Camera person detection:** the LiDAR detector confuses chair legs with human legs; a camera with a person-detection model would be more reliable.
- **Auto docking:** a charging-dock pose can be saved on the map and sent as a Nav2 goal.
- **Tilt compensation:** the robot pitches while balancing, which tilts the scan; feeding the IMU pitch into the LiDAR transform would clean up the map.
- **Waypoint patrols:** Nav2's waypoint follower can drive a fixed route round the lab.

### 3.6 Limitations

- The LiDAR sees one horizontal slice only, so table tops and anything above or below that height are invisible.
- Nothing has been run on the robot yet; see the status note at the top.

[Back to contents](#contents)

---

**For editors:** `[SCREENSHOT: ...]` marks where a screenshot should go, and `[NAME]` is the document owner. Replace both after the first run on the robot.
