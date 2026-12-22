# Quick Start: See the LiDAR Map (No Robot Needed)

This guide shows how to start the LiDAR map and watch it on a laptop or phone. It assumes the Pi is already set up. If it is not, do `install.txt` first.

**You need:**
- The Raspberry Pi switched on, with the LiDAR plugged into a USB port
- A laptop on the **same Wi-Fi** as the Pi
- About 5 minutes

> [!tip] Copy-paste
> Grey boxes are commands. Copy them exactly, one box at a time, and press Enter after each.

---

## Step 1. Connect to the Pi

On the laptop, open **PowerShell** (Windows) or **Terminal** (Mac/Linux) and type:

```bash
ssh rig@192.168.42.167
```

Type the password when asked. Nothing appears on screen while you type it; that is normal. The password is in `docs/RaspberryPiSSH.md`, or ask the project owner.

You are in when the line starts with `rig@RIG-BIPED:~$`.

| If you see | Do this |
|---|---|
| `WARNING: REMOTE HOST IDENTIFICATION HAS CHANGED!` | Type `ssh-keygen -R 192.168.42.167` on the laptop, then try again. Type `yes` when asked |
| `Connection timed out` | The laptop is not on the same Wi-Fi, or the Pi is off. The Pi's IP may also have changed: run `hostname -I` on the Pi with a screen attached |

## Step 2. Get the Latest Version

```bash
cd ~/BIPED && git pull
```

`Already up to date.` or a list of changed files both mean it worked.

## Step 3. Check the Settings (First Time Only)

Without the robot, the program must be told to use the LiDAR alone:

```bash
cd ~/slam_nav
grep fake_odom program_config_files/slam_config.json
```

It must show `"fake_odom": true`. If it shows `false`, run this once:

```bash
sed -i 's|"fake_odom": false|"fake_odom": true|' program_config_files/slam_config.json
```

## Step 4. Start the Map

```bash
cd ~/slam_nav
./run.sh map
```

After about 10 seconds it prints:

```
Starting mapping (up to 20 s)...
WARNING: robot.fake_odom is true, map is only valid while the robot is still
================================================
 SLAM web view (open on any device on this network):
   http://192.168.42.167:8080
   http://RIG-BIPED.local:8080
================================================

Mapping is running in the background (you can close this window).
To save the map and stop:  ./run.sh map   (run it again)
```

The warning is expected without the robot. Mapping now **keeps running on its own**, even if you close PowerShell. The same command turns it off again (Step 8).

## Step 5. Open the Web Page

On the laptop or phone, open a browser and type the first address from the box, for example `http://192.168.42.167:8080`.

![2D map view](images/web-2d.png)

*Example from a test room. The real lab will look different.*

| On screen | Meaning |
|---|---|
| White | Free space the LiDAR has seen |
| Black lines | Walls and objects |
| Grey | Not seen yet |
| Green dots | What the LiDAR sees right now |
| Cyan circle + line, `LiDAR` | Where the LiDAR is, and the direction it faces |
| Top bar | Map size and resolution (each map cell is 0.025 m) |

Distances are real: the map is in metres.

## Step 6. Build the Map

Carry the LiDAR (or the Pi with the LiDAR) slowly around the room.

| Do | Do not |
|---|---|
| Walk slowly (about one small step per second) | Walk fast or swing it around |
| Turn slowly (a full turn should take about 20 s) | Spin it quickly |
| Keep it level, at the same height | Tilt it up or down |
| Start where walls or furniture are in view | Start in the middle of a big empty space |
| Finish back where you started, so the map joins up | Cover your hand over the LiDAR |

The map updates about once per second. If it smears or doubles, go back to where it last looked right and move slower.

## Step 7. Look at It in 3D (Optional)

Click the buttons in the top bar.

**Blocks:** the walls as 3D blocks. The block height is for looks only; this LiDAR measures distance in one flat slice, not height.

![Blocks view](images/web-blocks.png)

**Cloud:** every wall point as a dot. Blue is close to the LiDAR, red is far. White dots are what the LiDAR sees right now.

![Cloud view](images/web-cloud.png)

In both 3D views:
- **Drag** to rotate (on a phone: one finger)
- **Scroll** to zoom (on a phone: pinch)
- Click **2D map** to go back

On a phone the page looks like this:

<img src="images/web-phone.png" width="260" alt="Web view on a phone">

## Step 8. Save and Stop

When the map looks complete, run the **same command again** (connect with Step 1 first if you closed the window):

```bash
cd ~/slam_nav
./run.sh map
```

It prints:

```
Mapping is running. Saving the map, then stopping...
Map saved: /home/rig/slam_nav/maps/map_20261222_153000.pgm (+ .yaml)
Mapping stopped.
```

The map is two files in `~/slam_nav/maps/`, named with the date and time: the `.pgm` is the picture, the `.yaml` holds its size and position. The web page then shows `lost connection to robot`.

**Want your own file name?** While mapping is still running, run `./run.sh save lab1` (any name, no spaces) before stopping.

---

## Something Wrong?

First, run the automatic check:

```bash
cd ~/slam_nav
./diagnose.sh
```

It ends with `RESULT: E00` when everything is fine, or a code such as `E06`. Look the code up in `TROUBLESHOOTING.md`.

| Problem | Fix |
|---|---|
| The web page does not load | Mapping must be running (Step 4). The laptop must be on the same Wi-Fi as the Pi. Use the address printed in Step 4 |
| `lost connection to robot` | Mapping stopped. Start Step 4 again. If it stopped by itself, read `~/slam_nav/map.log` |
| Not sure if mapping is still running | Open the web page. If it loads, mapping is running. Running `./run.sh map` would stop it |
| No green dots | The LiDAR is not spinning or not plugged in. Unplug and replug its USB, then restart Step 4 |
| Map smears or doubles | Moving too fast. Go slower (Step 6) |
| Map is a mirror image of the room | Change `"ccw": true` to `"ccw": false` in `program_config_files/slam_config.json`, then restart |
| Page is slow, or the map lags behind | The Pi is overloaded. Add `"slam": {"scan_interval": 0.5}` to the settings file (see README section 3) |
| `ERROR: ...` when starting | Read the message; it says what to fix. Otherwise run `./diagnose.sh` |

**More detail:** `RIG-BIPED SLAM and Navigation Documentation.md` (full guide) and `README.md` (reference).
