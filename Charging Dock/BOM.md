---
type: project
tags: [robot, power, charging, dock, bom]
created: 2026-12-22
updated: 2026-12-22
sources: 1
---

# RIG-BIPED Charging Dock BOM

Bill of materials for the concept in [README.md](README.md) (v8). Prices are **estimates in SGD (Dec 2026), not checked against listings**; confirm before ordering. Every row marked **critical** is a safety part: buy the named part or one with the same ratings, and check the listing against the "must meet" column.

## 1. Robot Side

| # | Part | Must meet | Example / search term | Qty | Est. S$ |
|---|---|---|---|---|---|
| R1 | **Smart BMS** (critical) | 6S **Li-ion** (4.2 V/cell, not LiFePO4), 40 A continuous, common port, balance harness, NTC, configurable cell limits (README 7.1) | `Daly smart BMS 6S 40A Li-ion common port` | 1 | 35–55 |
| R2 | Daly Bluetooth module | Plugs into the BMS port; read by the Pi and the Daly phone app | `Daly BMS Bluetooth module` | 1 | 10–15 |
| R3 | **Main fuse + holder** (critical) | MIDI type, 30 A, 32 V DC, 2 kA breaking capacity | Littelfuse 498 series 30 A + MIDI holder | 1 + 2 spare fuses | 10–15 |
| R4 | **Main switch** | XT90-S anti-spark connector pair, wired as a loop key on a lanyard | `XT90-S anti spark` | 1 pair | 3–5 |
| R5 | Pi 5 V buck | 5.5–50 V in, 5 V 5.5 A out | Pololu D36V50F5 | 1 | 30–55 |
| R6 | **Pi branch fuse + holder** (critical) | 3 A blade (ATO), inline, 32 V | `inline blade fuse holder 18AWG` | 1 | 3 |
| R7 | TVS diode | SMBJ26A (26 V stand-off, ≤42.1 V clamp) | `SMBJ26A` | 1 + 1 spare | 1–2 |
| R8 | Buck input capacitor | 470 µF, **50 V** (above the TVS 42.1 V clamp), low-ESR electrolytic | `470uF 50V low ESR` | 1 | 1 |
| R9 | **Charge diode** (critical) | Schottky, ≥40 V, ≥10 A, TO-220, e.g. MBR2045CT (45 V 20 A, dual common cathode) | `MBR2045CT` | 1 | 2–4 |
| R10 | Diode heatsink + insulator kit | Clip-on TO-220 heatsink ≤20 °C/W; silicone pad + shoulder washer (tab is the cathode) | `TO220 heatsink`, `TO220 insulator kit` | 1 | 2 |
| R11 | **Charge fuse + holder** (critical) | 5 A blade (ATO), inline, 32 V | as R6 | 1 | 3 |
| R12 | Contact pads | Brass or copper plate, ~10 × 40 mm, 1–2 mm thick | `brass sheet 1mm` | 2 | 3–5 |
| R13 | Pad mount | Insulating plate, pads ≥15 mm apart, raised divider, hole for the cradle's locating cone, and an 8 mm pin that presses the cradle microswitch | PETG print + M8 bolt or dowel | 1 | 2 |
| R14 | Wire | Silicone 12 AWG red/black 1 m each; 18 AWG red/black 2 m each | `silicone wire 12AWG` | 1 set | 8–12 |
| R15 | Pack enclosure | LiPo-safe bag or aluminium tray for 6S 6200 mAh | `lipo safe bag` | 1 | 5–10 |
| R16 | Labels, heat-shrink, ferrules | | | 1 set | 5 |

## 2. Dock Side

| # | Part | Must meet | Example / search term | Qty | Est. S$ |
|---|---|---|---|---|---|
| D1 | **Dock supply** (critical) | Closed desktop adapter, 48 V, ≥3 A, IEC C14 inlet, CE/UL marked | Mean Well GST160A48 (*verify* model and plug) + IEC C13 lead | 1 | 50–70 |
| D2 | **Charger module** (critical) | Riden RD6006 (0–60 V, 0–6 A, CC/CV, OVP/OCP, TTL Modbus port, boot-output setting) | Riden RD6006 | 1 | 70–100 |
| D3 | Dock controller | ESP32-C3 SuperMini | `ESP32-C3 SuperMini` | 1 | 4–6 |
| D4 | **Relay** (critical) | Through-hole relay, 5 V coil, NO contact with a **published DC breaking capacity ≥10 A at 30 V DC** and electrical life ≥100k operations | Finder 40.31.7.005.0000 + Finder 95.05 socket (*verify* DC1 rating and coil current on the datasheet) | 1 + 1 spare | 10–15 |
| D5 | Relay driver + charge pump | AO3400 logic-level N-MOSFET on a SOT-23-to-DIP adapter board, 1N4148 (flyback), 2 × 1N5817 Schottky, 100 nF + 1 µF ceramic, 100 kΩ, perfboard (README Figure 3) | | 1 set + spares | 4 |
| D6 | **Cradle microswitch** (critical) | Microswitch, NO contact ≥0.5 A at 5 V, release travel ≤1 mm, fits at the bottom of a 10 mm guarded hole | `micro switch roller lever` | 1 + 1 spare | 2 |
| D7 | **Spring contacts** (critical) | Spring-loaded, ≥5 A continuous each, gold-plated, **≥6 mm travel**, contact resistance ≤20 mΩ, published stroke/force/current; 2 per pole. *Verify*: pick an orderable part with a datasheet, then measure resistance and temperature at 3 A in the real cradle | e.g. 5 A brass pogo pin with 6.5 mm stroke (chinapogopinsupplier.com listing) | 4 + 2 spare | 10–25 |
| D8 | Contact temperature sensor | DS18B20 waterproof probe + 4.7 kΩ resistor | `DS18B20 probe` | 1 | 2 |
| D9 | **Dock fuse + holder** (critical) | 5 A blade, inline | as R6 | 1 | 3 |
| D10 | Divider resistors | 10 kΩ + 20 kΩ (microswitch sense) | | 1 set | 0.5 |
| D11 | Status LEDs + resistors | Green, blue, red, 5 mm, 330 Ω | | 1 set | 1 |
| D12 | Reset button | Panel push button | | 1 | 1 |
| D13 | USB 5 V adapter | 5 V 1 A, powers the ESP32-C3 and relay coil | | 1 | 5 |
| D14 | Dock base | Aluminium or steel plate, ~300 × 300 × 3 mm | `aluminium plate 3mm` | 1 | 10–20 |
| D15 | Cradle, guide rails, locating cone | PETG print, shaped to the robot's lowered body | PETG print | 1 | 5–10 |
| D16 | Electronics enclosure | Vented ABS box for D2–D13 (no mains inside) | `ABS project box vented` | 1 | 5–10 |
| D17 | Wire | 18 AWG silicone red/black 1 m each; 22 AWG hook-up | | 1 set | 4 |

## 3. Maintenance Tools

| # | Part | Must meet | Example | Qty | Est. S$ |
|---|---|---|---|---|---|
| M1 | Hobby balance charger | 6S LiPo balance and storage charging, XT60 | SkyRC B6neo | 1 | 50–65 |
| M2 | Clamp meter | DC current, for the peak current check | | 1 | owned? |
| M3 | IR thermometer or thermocouple | For the diode and contact temperature checks | | 1 | owned? |

## 4. Totals

| Group | Est. S$ |
|---|---|
| Robot side | 123.00–194.00 |
| Dock side | 186.50–278.50 |
| Maintenance | 50.00–65.00 |
| **Total** | **359.50–537.50** (sum of row estimates; clamp meter and thermometer assumed owned) |

## 5. Already Owned (Not Bought)

| Part | Check |
|---|---|
| 6S 22.2 V 6200 mAh 45C LiPo | 7-wire balance lead, no built-in BMS |
| Existing robot buck (ESP32 + motors) | Input rating ≥25.5 V |
| Raspberry Pi, LiDAR | Pi model (Pi 5 USB current note) |

## 6. Decided Against

| Part | Why |
|---|---|
| IP2366 / IP2369 USB-C board | Balancing and charge-while-running never confirmed |
| Fixed 25.2 V Li-ion charger brick | Holds the pack at 4.20 V/cell; some wait to detect a battery and will not start through the robot's diode |
| Open-frame mains supply (LRS-150-36) | Needs mains wiring inside the dock; a closed adapter avoids it |
| Relay module with the microswitch on its VCC | Release not guaranteed with the input still driven; bare relay with the switch in series with the coil is |
| Plain GPIO transistor drive | A hung ESP32 with its pin stuck high would keep the relay on; the charge pump needs a running square wave |
| XT30 manual charge port | Unclear second path; manual charging uses the dock or the balance charger |
| Generic 6S BMS without comms | No SOC or cell data |
| Wired UART from BMS to Pi | Risk of bypassing the low-side BMS through the data ground |
| 30 A thermal breaker as main switch | Breaking capacity at LiPo short-circuit current not confirmed |
| Separate INA226 current sensor | Not needed with the Daly |
