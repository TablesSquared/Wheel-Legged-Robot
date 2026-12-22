# Troubleshooting

Run the diagnosis first:

```bash
cd ~/slam_nav
./diagnose.sh                      # or ./diagnose.sh --config program_config_files/<robot>.json
```

Each check prints `PASS`, `FAIL`, `SKIP` (an earlier check failed or the check does not apply) or `INFO`. The script exits with the code of the **first** failure (`echo $?`), or `0` when everything passes. Fix the first failure, then run it again: later failures are often caused by the first one.

Live checks (E08–E12) look at running ROS nodes. For a complete result, start the vendor base node and `./run.sh lidar` (or `map`) in other terminals before running `./diagnose.sh`.

## Code table

| Code | Meaning | Fix |
|---|---|---|
| E00 | All checks passed | Nothing to do |
| [E01](#e01-config-invalid) | Config file invalid | Edit the key named in the message |
| [E02](#e02-ros-2-jazzy-not-installed) | ROS 2 Jazzy not installed | install.txt step 3 |
| [E03](#e03-ros-packages-missing) | ROS packages missing | `./install.sh` |
| [E04](#e04-lidar-driver-not-built) | LiDAR driver not built | `./install.sh` |
| [E05](#e05-param-files-missing) | Nav2/SLAM param files missing | `./install.sh` |
| [E06](#e06-lidar-port-not-found) | LiDAR port not found | Plug in, set `lidar.port` |
| [E07](#e07-no-access-to-the-serial-port) | No access to the serial port | `dialout` group, log out and in |
| [E08](#e08-vendor-base-node-not-running) | Vendor base node not running | Start `wl_base_node` |
| [E09](#e09-no-odometry-transform) | No `odom -> base_link` transform | Check frame name, restart base |
| [E10](#e10-nothing-subscribes-to-cmd_vel) | Nothing subscribes to `/cmd_vel` | Restart base, SWA = 2 |
| [E11](#e11-no-scan-data) | LiDAR node running but no `/scan` | Model, baud, cable |
| [E12](#e12-web-view-problem) | Web view port busy or not answering | Change `display.web_port` |
| E13 | Info only: saved maps count | `./run.sh save <name>` before `nav` |

## Details

### E01 Config invalid

`program_config_files/slam_config.json` (or the file given with `--config`) is not valid JSON, has a misspelt key, or has a value out of range. The message names the key, for example `unknown key "lidar.prot" (typo?)` or `"speed.nav_max_vx" = 1.5 is outside 0.01..1.0`. Fix that key. The other checks still run, using the default values.

### E02 ROS 2 Jazzy not installed

`/opt/ros/jazzy/setup.bash` is missing. Do install.txt step 3 (Install ROS 2 Jazzy). Check with `printenv ROS_DISTRO`, which must print `jazzy` in a new terminal.

### E03 ROS packages missing

One of `slam_toolbox`, `nav2_bringup`, `nav2_map_server`, `teleop_twist_keyboard`, `tf2_ros` is not installed. Run `./install.sh`. If apt fails, run `sudo apt update` and read the first error.

### E04 LiDAR driver not built

The `ldlidar_stl_ros2` workspace (`paths.ldlidar_ws`, default `~/ldlidar_ws`) is missing or failed to build. Run `./install.sh` and read the `colcon build` output. If `paths.ldlidar_ws` was changed in the config, check that it points to the right folder.

### E05 Param files missing

`config/nav2_params.yaml` and `config/slam_params.yaml` are copied and patched by `./install.sh`. Run it again. It does not overwrite files that are already there.

### E06 LiDAR port not found

The path in `lidar.port` does not exist.
1. Check the LiDAR USB adapter is plugged in and its LED is on.
2. Run `ls -l /dev/serial/by-id/` and copy the full path into `lidar.port`.
3. If nothing is listed, try another USB port or cable.

### E07 No access to the serial port

The user cannot open the LiDAR port.
- If the message says the group is "added but not active yet": log out and back in, or reboot.
- Otherwise: `sudo usermod -aG dialout $USER`, then log out and back in.

### E08 Vendor base node not running

`wl_base_node` is not in `ros2 node list`. Start it in another terminal:

```bash
source ~/ros_ws/install/setup.bash
ros2 run wheeled_legged_pkg wl_base_node
```

Set the remote's SWA switch to 2 (ROS2 mode). E08–E10 are skipped when `robot.fake_odom` is `true` (bench test without the robot).

### E09 No odometry transform

The base node is running but `odom -> base_link` is not published. The vendor node publishes `odom -> base_link` (from `wl_base_node.cpp`), so `robot.base_frame` must be `base_link`. Restart the base node and check that the ESP32 is connected (USB-RS485).

### E10 Nothing subscribes to /cmd_vel

Nav2 and teleop send speed commands on `/cmd_vel` and nothing is listening. Restart `wl_base_node`. Check the remote SWA switch is at 2; at 0 or 1 the robot ignores ROS commands.

### E11 No scan data

The LiDAR node runs but `/scan` is empty.
- `lidar.product_name` must match the model (`LDLiDAR_LD19` for the STL-19P).
- `lidar.baud` must be `230400`.
- Check the cable and that the LiDAR spins.
- Stop `./run.sh` (Ctrl+C) and start it again.

### E12 Web view problem

- **Port already used:** another program listens on `display.web_port` (default 8080). Change the port in the config, or stop the other program.
- **Node running but not answering:** restart `./run.sh`. If it still fails, set `display.web` to `false` and use RViz2.

The page address is printed when `./run.sh lidar`, `map` or `nav` starts. The viewing device must be on the same network as the robot.

## Problems the script cannot detect

| Symptom | Likely cause | Fix |
|---|---|---|
| Map smears or doubles | Odometry wrong or `robot.fake_odom` used while moving | Use real odometry; drive slowly |
| Map is mirrored | `lidar.ccw` wrong | Flip `lidar.ccw` |
| Map is rotated or walls are offset | `lidar.tf` wrong | Measure the LiDAR position and yaw again |
| Robot does not move in `nav` | SWA not at 2, or the speed limit is too low | Set SWA = 2; check `speed.nav_max_vx` |
| Web page shows "lost connection" | `run.sh` stopped or the network changed | Restart `run.sh`; use the newly printed address |

More: README.md section "Debugging".
