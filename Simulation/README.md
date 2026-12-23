# RIG-BIPED simulation

Test the robot's LiDAR SLAM without the robot. Gazebo simulates a house; you drive.
Needs: Windows 11, WSL2 distro `Ubuntu`, Docker running inside it.

## Start
Open PowerShell in this folder (Explorer: right-click the folder, Open in Terminal).

```
.\run_sim.bat
```
Or double-click `run_sim.bat`. The first run builds the image (several GB, slow).
Wait for the box with the addresses. A Gazebo window opens.

| Open in the Windows browser | What |
|---|---|
| http://localhost:8080 | live map and LiDAR scan |
| http://localhost:8081 | control panel: drive, map, goals, named places |

## Drive
Open the control panel, http://localhost:8081, press **Take control** (only one device drives at a time; no PIN in the simulation), then hold a key to move:

| Key | Action |
|---|---|
| W / S or up / down | forward / back |
| A / D or left / right | turn |
| R / F | raise / lower |
| Space | stop, and cancel the current goal |

The page also has a joystick, a height slider and gamepad support. Drive slowly through every room.
Without a browser: `.\run_sim.bat drive` in a second terminal (`i` `,` `j` `l`, `k` stops; no height).

## Save the map
While it runs: `.\run_sim.bat save myhouse` -> `maps\myhouse.pgm` and `.yaml`.

## Stop
Press Ctrl+C in the first terminal (answer `Y` if Windows asks "Terminate batch job").

## Robot drives itself
| Command | What |
|---|---|
| `.\run_sim.bat nav` | maps and navigates at the same time |
| `.\run_sim.bat nav myhouse` | navigates on a saved map. Start position = where the robot spawns |

Send a goal by clicking the map on the control panel (port 8081).

## Calibrate and test (no window)
- `.\run_sim.bat calibrate`: drives about 2.5 m, then prints PASS/FAIL for odometry, LiDAR mounting and IMU.
- `.\run_sim.bat test` (about 10 min): drives a loop, checks the map against the real walls, saves it,
  restarts, sends 4 goals. Ends with `TEST PASSED` or `TEST FAILED`.
- Add `--headless` to `map` or `nav` for no Gazebo window.

`map` and `nav` use the house with people (`worlds\house_people.sdf`). `test` and `calibrate` use the empty house.

![Web view](images/web_view.png)
![Robot in Gazebo](images/gazebo.png)

## Digital twin of the real robot
Gazebo shows the real robot moving inside walls built from its live SLAM map.
On the robot, start mapping or navigation with the control panel (`./run.sh map`). On the PC:

```
.\run_sim.bat twin <robot-ip>
```
Add `:port` if the panel is not on 8081. Type the 6-digit panel PIN (not shown; printed by the robot's `run.sh`).

- **Drive from the control panel**, at the address the terminal prints. The twin is view only: it sends nothing but the login.
- Walls are 1 m boxes on occupied map cells, updated about once a second, a few 2 m tiles at a time.
- Green lines are the live LiDAR scan, the orange post is the Nav2 goal.
- A red cube above the robot = link lost. The pose freezes and the twin reconnects by itself.
- Not real: no physics or balance. Legs are drawn from the leg height (both sides equal, no roll).
- No driving from the Gazebo window: its key plugin reports key presses but no releases, so
  motion would stutter or continue after you let go.
- Stop with Ctrl+C. Self-check: `python3 twin.py --selftest` (inside the image).

## What is and is not simulated
- Same SLAM settings as the real robot, read from `..\SLAM Navigation\` at each start.
  Exception: plain `nav` maps every 0.1 m of travel instead of constantly, or Nav2 aborts.
- Nav2 robot radius is 0.28 m (stock 0.22 m is too small for this robot).
- Legs move: height 0.13 to 0.37 m (150 mm legs, firmware limits), default 0.25 m, at 0.05 m/s. No jumping.
- Leg joints are driven rigidly, so hip and knee loads are not the real motor loads.
- Walking people do not stop for the robot and can knock it over.
- The balance controller is our own, not the vendor's firmware. Nothing has been compared with the real robot.
- Odometry TF has no pitch (like the vendor's), so a leaning robot's forward beams can hit the floor.
- Isolated from a real robot on your network (own ROS domain, discovery limited to the container).

## Troubleshooting
| Problem | Fix |
|---|---|
| "Docker is not running" | In Ubuntu: `sudo service docker start` |
| "container already exists" | `wsl -d Ubuntu docker stop rig_sim` |
| Gazebo window closes at once (`failed to create drisw screen`) | Run again. Still failing: `wsl --shutdown`, or add `--headless` |
| Page does not load | Wait for the address box; check nothing else uses port 8080 or 8081 |
| Map gets slow or jumpy after several minutes | Known with these SLAM settings. Save the map and restart |
| Python traceback from `scan_objects.py` while stopping | Harmless |
