---
type: project
tags: [robot, power, charging, dock, battery, concept]
created: 2026-12-22
updated: 2026-12-22
sources: 1
---

# RIG-BIPED Charging Dock (Concept)

| | |
|---|---|
| **For** | Students building or maintaining the RIG-BIPED charging dock |
| **Robot battery** | 6S LiPo, 22.2 V nominal, 6200 mAh, 45C ([[Wheel-Legged Robot]]) |
| **Status** | **Concept, v8, 22 Dec 2026.** Not built. Values marked *verify* must be checked on the real parts before use. |
| **Owner** | [NAME] |

The robot drives onto a dock, lowers itself onto a cradle, and charges through spring contacts without anyone plugging anything in. This document sets out the design, the voltages, the safety layers and the operating limits. The parts list is in [BOM.md](BOM.md).

The design starts from the earlier power discussion (ChatGPT chat "Autonomous Robot Modification", Nov 2026): a 6S 40 A common-port BMS, a separate 5 V buck for the Pi, pogo contacts and battery data on the Pi. Section 1.2 lists what changed and why.

> [!warning] Operating limit
> Autonomous charging runs **only during supervised lab hours** (dock charging window, default 09:00–18:00). LiPo safety guidance says packs should not charge unattended. Charging outside the window, or overnight, is a decision for the lab supervisor after the system has been built and validated (section 8).

## Contents
1. [Design Overview](#1-design-overview)
2. [Voltages](#2-voltages)
3. [Safety](#3-safety)
4. [Wiring](#4-wiring)
5. [Dock Logic and Docking Sequence](#5-dock-logic-and-docking-sequence)
6. [Software Integration](#6-software-integration)
7. [Settings and Procedures](#7-settings-and-procedures)
8. [Verify Before Building](#8-verify-before-building)
9. [Limitations](#9-limitations)

---

## 1. Design Overview

### 1.1 Architecture

```mermaid
flowchart LR
  subgraph DOCK
    AD[Mean Well GST160A48<br/>48 V desktop adapter] --> RD[Riden RD6006<br/>CC/CV, max 24.6 V, 3 A]
    RD --> F1[Fuse 5 A] --> RL[Relay contacts]
    MS[Cradle microswitch] -- in series with coil --> RC[Relay coil]
    MCU[ESP32-C3] -- transistor --> RC
    MCU -- Modbus --> RD
    T[DS18B20 at contacts] --> MCU
    RL --> SP[Spring contacts]
  end
  subgraph ROBOT
    PAD[Contact pads] --> F2[Fuse 5 A] --> D[Schottky diode]
    BAT[6S LiPo] -- pack + --> MF[MIDI fuse 30 A] --> CJ((charge<br/>junction)) --> KEY[XT90-S loop key<br/>main switch] --> J((bus +))
    D --> CJ
    BAT -- pack − --> BMS[Daly smart BMS 6S 40 A<br/>switches the − side]
    BMS -- P− = system ground --> J2((bus −))
    J --> OLD[Existing buck<br/>ESP32 + motors]
    J --> F3[Fuse 3 A] --> PB[Pololu 5 V buck] --> PI[Raspberry Pi]
    BMS -. Bluetooth .-> PI
  end
  SP === PAD
  PI -. WiFi HTTP .-> MCU
```

*Figure 1. Dock and robot power paths. Dashed lines are data only.*

### 1.2 Key Decisions

| Decision | Choice | Why |
|---|---|---|
| Charger location | **In the dock** | No charger heat or weight on a balancing robot; a faulty charger is swapped without opening the robot. The robot carries only passive parts on the charge path. |
| Dock supply | **Closed 48 V desktop adapter** (Mean Well GST160A48, IEC mains lead) | No mains wiring inside the dock at all; students only plug in a standard lead. |
| Charger | **Riden RD6006** CC/CV module | One module acts as charger, output switch and current meter, with its own screen. The ESP32 sets voltage and current over Modbus and reads the charge current, so the dock can confirm contact, detect full charge and detect faults. It gives voltage with no battery attached, so the robot's diode does not stop it starting. |
| Charge target | **RD6006 set to 24.6 V (4.10 V/cell), 3 A, then stop** | Charging stops when the pack is full and restarts when it has dropped (5.1, 5.2), so the pack does not sit at full voltage all day. 24.6 V is the dock's output setting and a hard ceiling; the robot's diode drops 0.3–0.6 V, so the pack ends at roughly 24.0–24.3 V (~4.00–4.05 V/cell). The real endpoint is measured at commissioning (8). |
| BMS | **Daly smart BMS, 6S Li-ion, 40 A, common port, Bluetooth** | Protection, balancing, SOC, current, cell voltages and temperature in one module. Read by the Pi over **Bluetooth**, so no data wire connects the BMS to the Pi (avoids the ground problem in 4.3). |
| Balancing | BMS passive balancing near full charge, plus a cell-difference limit on the Pi | Passive balancing is slow (tens of mA, *verify*), but the robot finishes most charges docked, which gives it time to work. Beyond the limit, charging stops and a student balance-charges the pack (7.2). |
| Robot charge input | **5 A fuse + Schottky diode** | Keeps the robot's pads dead when undocked and blocks reverse polarity. It does not set the charge voltage. |
| Contacts | **Spring contacts on the dock, flat pads on the robot** | Springs wear; replacing them on the dock is easy. |
| Contact switching | **Socketed Finder 40.31 relay; cradle microswitch in series with its coil** | Hardware interlock: coil current flows only while the robot presses the microswitch, so the relay opens as soon as the robot starts to stand up, whatever the ESP32 is doing. In normal use the ESP32 switches the RD6006 output off first, so the relay opens with almost no current; it only breaks the full 3 A in the fault case, which is within its published DC breaking capacity (10 A at 30 V DC1, *verify*). The coil is driven through a charge pump, so a hung ESP32 also drops the relay. |
| Main protection | **MIDI fuse at the pack + XT90-S anti-spark loop key** | The fuse breaks a LiPo short circuit (2 kA at 32 V DC for the Littelfuse 498 series). The loop key is keyed, shows its state at a glance (key in = on) and limits the spark when plugging in. |
| Resting | **Robot lowers onto a cradle and turns motors off** | It cannot balance for hours. Sitting cuts the load to the Pi and LiDAR, and its weight presses the pads onto the springs. |
| USB-C and manual charge ports | **None** | IP2366-type boards were never confirmed to balance or to carry a load while charging. Manual charging = set the robot on the dock by hand, or balance-charge the pack (7.2). Fewer ports, fewer ways to get it wrong. |

### 1.3 Charge Numbers

| Value | Figure | Note |
|---|---|---|
| RD6006 setting / current | 24.6 V / 3 A | Pack endpoint ~24.0–24.3 V, measured at commissioning |
| Robot load while docked | ~0.5–1 A (Pi + LiDAR, motors off) | *estimated*; measure |
| Net charge current | ~2–2.5 A | |
| Time, 25 % to end of charge | ~2.5 h | *estimated*; re-measure at commissioning |
| Dock power | ~80 W from the adapter | GST160A48 is rated 160 W (*verify*) |

[Back to contents](#contents)

---

## 2. Voltages

| Point | Voltage | Per cell | Note |
|---|---|---|---|
| Pack absolute full | 25.2 V | 4.20 V | Never reached by the dock |
| **RD6006 output setting** | **24.6 V** | **4.10 V** | Hard ceiling. The pack sees this minus the diode drop: ~24.0–24.3 V (~4.00–4.05 V/cell), measured at commissioning |
| Pack nominal | 22.2 V | 3.70 V | |
| Storage (long breaks) | 22.8 V | 3.80 V | 7.2 |
| Go-to-dock | SOC 25 % | | Pi decides from BMS SOC |
| Pi shutdown | SOC 10 % | | Pi powers down cleanly |
| BMS cell over-voltage cut-off | 25.5 V | 4.25 V | Set in the Daly app (7.1) |
| BMS cell under-voltage cut-off | 18.0 V | 3.00 V | Set in the Daly app (7.1) |
| RD6006 over-voltage protection | 25.0 V | | Second limit inside the dock |
| TVS at Pi buck input (SMBJ26A) | stand-off 26 V, clamps ≤42.1 V | | Above 25.5 V so it never conducts in normal use; 8 V below the buck's 50 V limit |
| Pi buck (Pololu D36V50F5) | 5.5–50 V in | | |
| Existing robot buck | must accept ≥25.5 V | | *verify* the rating |
| Dock adapter output | 48 V | | Inside the dock only; never on the contacts |

Everything is below 60 V DC (safety extra-low voltage); the exposed contacts are a low-voltage hazard under normal dry conditions. The hazards are **short-circuit current** (a 45C LiPo can deliver hundreds of amps) and **LiPo fire**. Section 3 is built around those two.

[Back to contents](#contents)

---

## 3. Safety

### 3.1 Protection Layers

Each layer works on its own. Layers 1–9 need **no software on the robot and no network**; layer 10 adds monitoring and can stop charging on top.

| # | Layer | Protects against |
|---|---|---|
| 1 | RD6006 CV 24.6 V, CC 3 A, OVP 25.0 V, OCP 3.5 A | Overcharge and overcurrent from the dock |
| 2 | Dock fuse 5 A | Short in the dock wiring or contacts |
| 3 | Microswitch in series with the relay coil; charge-pump coil drive | Live contacts with no robot; arcing on undock; hung dock firmware |
| 4 | Dock firmware: charging window, contact confirm, full-charge stop, CC-phase timer, contact temperature cut-off (60 °C) | Unsupervised charging, bad contact, sitting at full voltage, a pack that will not charge, hot contacts |
| 5 | Robot fuse 5 A on the charge input | Short in the robot's charge wiring |
| 6 | Schottky diode | Live robot pads, reverse polarity, battery back-feeding the dock |
| 7 | BMS: cell over/under-voltage, over-current, short, charge temperature 0–45 °C | Cell damage and fire |
| 8 | MIDI fuse 30 A at the pack, 3 A branch fuse for the Pi buck | Short circuits on the bus and in the Pi branch |
| 9 | XT90-S loop key | Clear manual power cut |
| 10 | Pi monitoring: SOC, cell difference, temperature, data age; heartbeat `want: off` or `/charge/block` on a problem | Slow problems: imbalance, aging, a warm pack |

### 3.2 Fire Safety

- Charging only in the supervised window. The dock keeps the relay open outside it.
- Pack in a LiPo-safe bag or an aluminium tray, away from the Pi and the bucks.
- Daly NTC fixed to the pack surface; charging stops outside 0–45 °C.
- Dock base of aluminium or steel plate on a hard floor, nothing flammable within 1 m, and a smoke detector above the dock area.
- A puffed, dented or hot pack is retired, not charged.

### 3.3 Short-Circuit Safety

- **MIDI fuse** (e.g. Littelfuse 498 series, 32 V DC, 2 kA breaking capacity) on the pack + lead, as close to the pack as possible. Start at 30 A; final size goes between the measured robot peak current and the BMS 40 A rating.
- **3 A fuse** at the start of the Pi buck branch, so the thin 18 AWG wire is protected.
- The existing ESP32/motor buck keeps its own wiring. If its branch has no fuse, add one matched to its wire gauge.
- Main wiring 12 AWG silicone; charge and Pi wiring 18 AWG.
- Robot pads on an insulating plate, 15 mm or more apart, with a raised divider so a screw or coin cannot bridge them.

### 3.4 What "Off" Means

Key **out**: the bus is dead (Pi, motors, both bucks), on or off the dock. The **pack, BMS, MIDI fuse, charge junction, diode and charge pads stay connected to the pack**, and on the dock the pack keeps charging. Key-out charging has **no Pi monitoring** (no cell-difference or data checks), only the BMS and the dock's own rules, so it is allowed only under supervision, like all charging.

**Maintenance procedure:** (1) take the robot off the dock or unplug the dock adapter, (2) key out, (3) unplug the pack XT60 before touching anything on the pack side of the key.

### 3.5 Student-Proofing

- One main switch: the XT90-S loop key, on a lanyard, labelled ON = key in.
- Keyed connectors only: XT60 for the pack, XT90-S for the key.
- No mains wiring anywhere: the dock uses a closed adapter with a standard IEC lead.
- Labels on every connector: voltage, polarity, fuse rating.
- Battery visible on the robot's screen (via the Pi) and on the RD6006 screen while docked.
- Dock LEDs: green = ready, blue = charging, blue blinking = full / paused, red = fault (reason on `GET /status`).

[Back to contents](#contents)

---

## 4. Wiring

### 4.1 Robot Charge Input

```
Dock spring + ──► pad + ──► 5 A fuse ──► Schottky anodes (MBR2045CT pins 1 and 3, joined)
                                         Schottky cathode (pin 2 / tab) ──► charge junction (between MIDI fuse and loop key)
Dock spring − ──► pad − ──► BMS P−
```

*Figure 2. Charge input. The MBR2045CT holds two diodes with a common cathode; both anodes are joined. The tab is the cathode, so mount it with an insulating pad and shoulder washer if the heatsink touches anything else.*

**Heat:** worst case, assume all 3 A flows through one diode at ~0.6 V forward drop: ~1.8 W. A clip-on TO-220 heatsink of ~20 °C/W gives ~36 °C rise, so ~70 °C on a 35 °C day. At commissioning, measure the tab temperature after 30 min at 3 A; it must stay below 80 °C, otherwise fit a larger heatsink.

The charge input joins **between the MIDI fuse and the loop key**. The MIDI fuse protects the charge wiring from the pack side, and key out always leaves the bus dead, even on the dock (the pack can still charge from the dock with the key out, protected by the BMS).

### 4.2 Robot Power

| From | To | Wire |
|---|---|---|
| Pack balance lead (7-pin: B−, B1–B5, B+) | Daly balance connector | Supplied harness. **Check the pin order against the Daly diagram before plugging in**, and follow the Daly manual's connection order (*verify*) |
| Pack − (XT60) | BMS B− | 12 AWG |
| BMS P− | System ground: bus −, charge −, all electronics | 12 AWG |
| Pack + (XT60) | MIDI fuse → charge junction → XT90-S loop key → bus + | 12 AWG |
| Bus + | Existing buck (ESP32 + motors), unchanged | As existing |
| Bus + | 3 A fuse → Pololu D36V50F5 IN (SMBJ26A across IN+/IN−, 470 µF 50 V capacitor at IN (rated above the TVS's 42.1 V clamp)) → Pi 5 V | 18 AWG |

### 4.3 Ground Rule

The Daly common-port BMS switches the **negative** side. Pack − (B−) connects **only** to the BMS. Nothing else may touch B−: not the chassis, not the Pi, not a USB adapter, not a motor driver, or the BMS protection is bypassed. All grounds go to **P−**. The Pi talks to the BMS over Bluetooth, so no data cable can create such a path.

### 4.4 Dock

```
5 V ──► microswitch NO ──► Finder 40.31 coil (+) ──► coil (−) ──► AO3400 drain (on a SOT-23 adapter board)
                           1N4148 across the coil (cathode to +)    AO3400 source ──► GND

Charge pump (ESP32-C3 GPIO outputs a 1 kHz square wave): 100 nF from the GPIO to node X; 1N5817 #1 from GND (anode) to X (cathode);
             1N5817 #2 from X (anode) to the AO3400 gate (cathode); 1 µF and 100 kΩ from gate to GND.
```

*Figure 3. Relay coil interlock. Coil current needs the microswitch closed **and** a running 1 kHz square wave from the ESP32. If the firmware hangs with the pin stuck high or low, or the ESP32 loses power, the gate discharges through 100 kΩ (time constant ~0.1 s) and the relay drops. The ESP32's hardware watchdog is also enabled. Expected gate voltage is roughly 2.5–2.8 V (3.3 V minus two diode drops, which vary with current and temperature); the AO3400 is specified at 2.5 V gate drive. **Measure the gate voltage and relay release time at commissioning.***

| From | To | Wire |
|---|---|---|
| Mains | GST160A48 via its IEC lead | Standard lead |
| GST160A48 output | RD6006 input | 18 AWG, connector to suit the adapter plug |
| RD6006 output + | 5 A fuse → relay COM; relay NO → spring contacts + (2 pins) | 18 AWG |
| RD6006 output − | Spring contacts − (2 pins) | 18 AWG |
| RD6006 TTL port | ESP32-C3 UART (*verify* the RD6006 TTL level is 3.3 V) | 4 wires |
| 5 V USB adapter | ESP32-C3 5 V and the coil circuit in Figure 3 | USB cable + 22 AWG |
| Microswitch NO side | ESP32-C3 GPIO via 10 k/20 k divider (reads "robot seated") | 22 AWG |
| DS18B20 (on the spring contact block) | ESP32-C3 GPIO, 4.7 kΩ pull-up | 3 wires |
| LEDs (green, blue, red) | ESP32-C3 GPIOs, 330 Ω each | |

Mount the microswitch at the bottom of a 10 mm wide, 25 mm deep guarded hole in the cradle, with a shroud around its actuator; a pin under the robot's body enters the hole and presses it. This keeps fingers out; a thin probe could still reach it, which is acceptable because of the next point. **Margin:** the switch must release within the first 1 mm of the robot rising, and the spring contacts must stay in contact for at least 4 mm more (spring travel ≥6 mm), so the relay opens at least 4 mm (200 ms at 20 mm/s) before the contacts part. **If the switch is jammed or held down with no robot**, the dock never sees charge current, retries 3 times (5 s each, ≤24.6 V, 3 A limit, 5 A fuse) and locks in FAULT.

[Back to contents](#contents)

---

## 5. Dock Logic and Docking Sequence

### 5.1 Dock State Machine (ESP32-C3)

On every power-up the ESP32 first writes **output off**, then CV 24.6 V, CC 3.0 A, OVP 25.0 V and OCP 3.5 A to the RD6006, and sets the RD6006's own boot setting to "output off" (*verify* the setting name). The relay coil stays off until the ESP32 drives it.

| State | Enter when | Dock does | Leave when |
|---|---|---|---|
| IDLE (green) | Robot not seated, or outside charging window | Relay off, RD6006 output off | Seated **and** inside window **and** not BLOCKED **and** not FAULT → ARMING |
| ARMING | Seated for 2 s without interruption | RD6006 output on; relay on | Current > 0.3 A within 5 s → CHARGING; else → RETRY |
| CHARGING (blue) | Current flowing | Watches current, contact temperature, window, seated, heartbeat, session timers | Unseated → IDLE (relay already open in hardware); fresh heartbeat with `want: off` → PAUSED; no fresh heartbeat and 60 min in CV mode → PAUSED; **session limit reached (any heartbeat) → REST**; fault → FAULT |
| PAUSED (blue blinking) | Pi wants off, or dock-only full-charge stop | Output off | Fresh heartbeat with `want: on` → ARMING. Only when there is **no fresh heartbeat**: 2 h in PAUSED → ARMING. Unseated → IDLE. Window gates both |
| REST (blue blinking) | Session counters reach 5 h output-on **or** 3 h in CV mode | Output off for 2 h; heartbeats cannot shorten it | 2 h passed → counters reset → ARMING (if seated, inside window, and `want: on` or no fresh heartbeat); unseated → IDLE (REST time keeps counting) |
| BLOCKED (red blinking) | Robot sent `/charge/block` (imbalance, temperature, stale BMS data) | Output off; block saved in flash, so it survives a dock restart and the robot leaving | Robot sends `/charge/unblock` (6.2), or reset button |
| RETRY | No current, or current dropped to 0 while seated | Output off, wait 10 s | Up to 3 tries → ARMING; then → FAULT |
| FAULT (red) | 3 failed tries, contact temperature > 60 °C, constant-current phase > 4 h, RD6006 not responding | Output off, relay off, reason on `/status` and saved in flash | Reset button only, after a student has checked the reason |

**Full-charge stop without the Pi:** once the RD6006 has been in constant-voltage mode for 60 min, the dock pauses. This is deliberately simple: it cannot stop before the pack has reached the voltage limit, and an early stop only means a top-up 2 h later. With the Pi running, the Pi's SOC rule (5.2 step 5) normally acts first.

**Heartbeat:** the Pi sends `POST /heartbeat` with `want: on` or `want: off` every 10 s. A heartbeat is fresh for 30 s. While it is fresh, the dock follows `want` and never resumes on a timer, so the Pi's 80–95 % rule is always respected. When heartbeats stop (Pi off, key out, WiFi down), the dock falls back to its own rule: pause after 60 min in CV mode, resume after 2 h. The Pi sends `want: on` only while its BMS readings are less than 5 s old; with stale readings it sends `want: off` and `/charge/block`. Whatever the heartbeat says, the dock's **session limit** (REST) caps time at full voltage.

**Session counters:** the dock counts output-on time and time in CV mode **cumulatively** across every PAUSED → ARMING restart. They are stored in ESP-IDF NVS (wear-levelled flash) using a **reserve-ahead** rule: before switching the output on, and then every 5 min, the dock saves the counters *plus the next 5 min*. A reboot can therefore only over-count, never lose time. One write per 5 min is ~105,000 writes a year, spread by NVS wear levelling over its pages (*verify* against the module's flash endurance; give NVS at least 5 pages). The counters reset only when a 2 h REST completes, or when the dock has **stayed powered** and seen the robot off the dock for 2 h. The ESP32-C3 has no battery-backed clock, so after a dock power loss the counters are kept as they were (never reset). If they cannot be read at boot, the dock starts in REST.

**Priority:** FAULT and BLOCKED override everything, and only clear as stated. The charging window gates every start, including the 2 h resume and `want: on`.

When the window closes, the dock goes to IDLE and resumes by itself when it opens, as long as the robot is still seated and not BLOCKED.

### 5.2 Docking Sequence (Robot)

1. **Go home.** SOC below 25 %, or a user sends the robot home. Nav2 drives to a staging point 0.7 m in front of the dock.
2. **Approach.** The robot drives slowly into the cradle. V-shaped guide rails funnel it in (design tolerance ±50 mm sideways, ±10° heading).
3. **Sit.** The robot lowers its body; a locating cone on the cradle enters a matching hole in the body to centre it. Motors are turned off. The body presses the microswitch and the pads onto the springs.
4. **Confirm.** Current into the pack > 0.3 A within 15 s (from the BMS) means docked. If not, stand up, back out 0.3 m and retry once, then alert.
5. **Charge rule.** The Pi's heartbeat says `want: off` from the charge end point until SOC ≤ 80 %, then `want: on`, so the pack cycles between ~80 % and its end point while docked. The Daly SOC is calibrated to 4.20 V/cell, so it reads below 100 % at the dock's end point. **Setting the end point (commissioning):** let a docked charge run until the RD6006 has been in CV mode for 60 min, note the SOC the Pi reports (e.g. 92 %), and set the end point to that value minus 2 % (e.g. 90 %) in the battery node's config. Record the value in 7.3.
6. **Problems.** If the cell difference exceeds 50 mV, a cell temperature leaves 0–45 °C, or BMS data is older than 30 s, the Pi sends `/charge/block` and alerts. It sends `/charge/unblock` only after fresh readings (less than 5 s old) show a cell difference below 30 mV and all temperatures within 5–40 °C; after a manual balance charge, a student can also clear it with the dock's reset button.
7. **Leave.** The Pi switches its heartbeat to `want: off`, then polls `/status` until it reports output off **and** current < 0.1 A. Only then does it stand up, rising slowly for the first 10 mm (≤20 mm/s), and drive away. If the dock does not confirm within 5 s, the robot stays and alerts. The microswitch interlock still opens the relay if the robot is moved anyway.

**If WiFi is down entirely:** the dock still charges while the robot is seated and the window is open, using its own full-charge stop, protected by layers 1–9. A block that was already sent stays in force, because BLOCKED is held in the dock.

[Back to contents](#contents)

---

## 6. Software Integration

### 6.1 Battery Node (Robot)

Reads the Daly BMS over Bluetooth (Python libraries exist for Daly over BLE and UART, e.g. `python-daly-bms`; *verify* BLE support for the chosen module) and publishes `sensor_msgs/BatteryState` on `/battery_state`: voltage, current (positive = charging, the ROS convention), SOC, cell voltages, temperature. It runs the charge rule and problem checks in 5.2 steps 5–6.

### 6.2 Dock API

ESP32-C3 on the lab WiFi: `POST /heartbeat` (`want: on|off`), `POST /charge/block`, `POST /charge/unblock`, `GET /status` (state, voltage, current, contact temperature, fault reason). Requests never override the dock's own rules in 5.1; `want: on` cannot start charging outside the window or without the robot seated.

### 6.3 Nav2 Docking

Nav2 Jazzy's docking server (`opennav_docking`) with the `simple_charging_dock` plugin reads `battery_state` and treats the robot as charging when the current is above `charging_threshold` (default 0.5 A), with a 0.7 m staging offset. Set `charging_threshold` against the **net** battery current with the Pi and LiDAR running (expected ~2 A while charging); 0.3 A is a sensible value. v1 uses the dock pose saved on the map; a LiDAR dock detector feeding `detected_dock_pose` can be added later.

[Back to contents](#contents)

---

## 7. Settings and Procedures

### 7.1 Daly BMS (set in the Daly app, then check they stuck)

| Setting | Value | Why |
|---|---|---|
| Chemistry | Li-ion (NMC/LiPo), 6 cells | **Not** LiFePO4 |
| Cell over-voltage cut-off | 4.25 V | Backstop above the dock's 4.10 V limit |
| Cell over-voltage release | 4.15 V | |
| Cell under-voltage cut-off | 3.00 V | |
| Cell under-voltage release | 3.30 V | |
| Charge temperature | 0–45 °C | |
| Discharge temperature | −10–60 °C | |
| Balance start voltage | 3.90 V | So it balances near the top of each charge |
| Balance start difference | 20 mV | |

*Verify each setting exists on the chosen model; record the final values here.*

### 7.2 Manual Procedures

**Balance charge (recovery, when the Pi reports > 50 mV difference):** key out, unplug the pack XT60, then the balance lead from the BMS. Balance-charge on the SkyRC B6neo (LiPo, 6S, 3 A). Reconnect in the order the Daly manual gives, then key in and check the cell difference on the screen.

**Storage (breaks longer than a week):** take the robot off the dock, key out, and set the pack to 3.80 V/cell with the B6neo's storage mode. Store in the LiPo bag.

**Manual charge without docking:** lift the robot onto the cradle by hand so its pin presses the microswitch; the dock charges as normal.

### 7.3 Dock

| Setting | Value |
|---|---|
| RD6006 CV / CC | 24.6 V / 3.0 A (written by the ESP32 on every start) |
| RD6006 OVP / OCP | 25.0 V / 3.5 A |
| RD6006 boot output | Off |
| Charging window | 09:00–18:00 (lab hours) |
| Full-charge stop (no Pi) | 60 min in CV mode |
| PAUSED resume (only with no fresh heartbeat) | 2 h |
| Heartbeat interval / freshness | 10 s / 30 s |
| Contact temperature cut-off | 60 °C |
| Constant-current timer | 4 h |
| Session limit (any heartbeat) | 5 h output-on or 3 h in CV, cumulative, reserve-ahead saves every 5 min in NVS; then 2 h REST |
| Pi charge end point (SOC) | Set at commissioning (5.2 step 5); record here: ___ % |

[Back to contents](#contents)

---

## 8. Verify Before Building

| Check | Why |
|---|---|
| Robot peak current at the pack (clamp meter, hard manoeuvre) | Sizes the MIDI fuse and wire; confirms the 40 A BMS is enough |
| Pack has a 7-wire balance lead and no built-in BMS | Daly needs the balance lead |
| Daly model: 6S Li-ion, common port, Bluetooth, settings in 7.1 available; balancing current | Core of the design |
| RD6006: output with no battery, TTL Modbus and its voltage level, boot-output setting | Dock control depends on it |
| GST160A48 output rating, plug type | Dock supply |
| Existing robot buck input rating ≥25.5 V | Must survive a full pack |
| Robot can lower onto a cradle and stay stable with motors off | The resting concept depends on it |
| Robot idle current while docked | Sets the net charge rate |
| Relay drops (a) when the microswitch releases with the ESP32 driving it, (b) with the ESP32 held in reset, (c) with firmware halted mid-charge and the pin stuck high, and (d) stuck low; record gate voltage and release time | Proves the interlock and charge pump are independent of firmware |
| BMS settings: with the robot **off the dock**, read every value in 7.1 back in the Daly app and photograph the screen for the log. NTC: warm the probe (warm air, ≤50 °C) with no charging and confirm the app shows the temperature and the charge-protection flag. Do **not** test the cut-offs by lowering limits during a live charge; a trip demonstration, if wanted, is done by a supervisor following Daly's own procedure | Key-out charging relies on these alone |
| Microswitch cannot be pressed by a finger; with the switch jammed down and no robot, the dock reaches FAULT | Hand-safety and fail-safe of the interlock |
| Break-before-separation: with a real 3 A charge, raise the robot at 20 mm/s and record when the **relay contacts open** and when the pads part (meter or scope on the pads). Pass: switch releases within 1 mm, relay opens while the pads still touch, and the pads part at least 4 mm (200 ms) later | Undock interlock margin |
| Pack voltage at end of charge, and diode tab temperature at 3 A after 30 min | Sets the real end point, the Pi's charge rule and the time estimate; confirms the heatsink |
| Session limit: force repeated CV pauses with `want: on` heartbeats and restart the dock mid-session; confirm REST still starts at 5 h / 3 h and lasts 2 h | Proves the limit cannot be reset by restarts |

After building: run the full sequence 20 times under supervision and log every dock (time to confirm, retries, contact temperature, pack voltage). Only then consider changing the charging window.

[Back to contents](#contents)

---

## 9. Limitations

- Concept only; nothing has been built or measured.
- Cradle geometry depends on the robot's leg kinematics, which have not been checked.
- Docking accuracy with a balancing robot is unknown until tested.
- Passive BMS balancing is slow; packs that drift quickly will need the manual balance charge more often.
- Charging is limited to supervised hours by design.

## References

- Earlier design discussion: ChatGPT export 2026-11-01, chat "Autonomous Robot Modification" (`Raw Sources/ChatGPT Export 2026-11-01/`)
- Daly common-port wiring manual: <https://www.tme.eu/Document/0d3e7c4fd0b47f9b35879f6e97e3c216/DALY%20EN%20MANUAL.PDF>
- Daly balancing strategy: <https://www.dalybms.com/news/daly-smart-bms-control-strategy/>
- LiPo safety (balance charge, do not leave unattended): <https://www.spektrumrc.com/-/media/Files/Manuals/SMART%20Batteries%20Safety%20Sheet%20Update%20Manual-MULTI.pdf>
- LiPo storage voltage: <https://apps.associatedelectrics.com/ateamapps/reedy_power/LiPo-warnings/index.html>
- RD6006 manual (TTL/Modbus, boot output): <https://supereyes.ru/img/instructions/ruideng_riden_rd6006_eng.pdf>
- Littelfuse 498 MIDI fuses: <https://www.littelfuse.com/products/fuses-overcurrent-protection/fuses/automotive-fuses/bolt-down-fuses/midi/498>
- Nav2 docking (Jazzy): <https://docs.nav2.org/jazzy/tutorials/general_tutorials/using_docking/>
- Nav2 docking server config (Jazzy): <https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/configuring_docking_server/>
- ROS `BatteryState` message: <https://github.com/ros2/common_interfaces/blob/rolling/sensor_msgs/msg/BatteryState.msg>
- SMBJ TVS datasheet: <https://www.mouser.com/catalog/specsheets/Semtech_SMBJxxA.pdf>
- MBR2045CT datasheet: <https://www.alldatasheet.net/html-pdf/90633/FAIRCHILD/MBR2045CT/408/1/MBR2045CT.html>
- Pololu D36V50F5: <https://www.pololu.com/product/4091>
- Daly BMS from Python: <https://github.com/advoard/python-daly-bms>
- SLAM and navigation: [../SLAM Navigation/README.md](../SLAM%20Navigation/README.md)
