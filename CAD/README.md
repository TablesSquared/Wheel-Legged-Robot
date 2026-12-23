# RIG-BIPED CAD

Units mm. Robot frame: X forward, Y left, Z up, origin at the body centre.

| Folder | Content |
|---|---|
| `Parts/ASSEMBLY_v2.step` | Full robot with the new top case, Pi and LiDAR housing |
| `Parts/ASSEMBLY_vendor.step` | Full robot, vendor parts only |
| `Parts/top_case_v2`, `pi_lidar_housing`, `pi_lid` | New parts (draft, not printed yet) |
| `Parts/` (others) | 21 vendor parts rebuilt from STL as solids |
| `Components/` | Bought parts, downloaded or modelled |
| `renders/` | Pictures |
| `stl/`, `check/` | Vendor STLs and the solid-to-STL comparison results |
| `src/` | CadQuery source; main dimensions are at the top of `design.py` |

## New part fixings

| Joint | Screw |
|---|---|
| Housing to top case (6) | M3 through bolt, nut inside the case |
| Pi to posts (4) | M2.5 self-tapping |
| LiDAR to pedestal (3) | M2.5 or M2 bolt, nut from below. Fit before bolting the housing down |
| Lid (3) | M3 self-tapping |

LiDAR frame: x 45, y 0, z 103.85 from the body centre (vendor URDF: 45.07, -0.72, 103.85).

## Estimated, measure before use

- Component models: `cp2102_adapter`, `switch_16mm`, `voltmeter_48x29`, `esp32_imu_board`, `pdb_xt30_8way`, `overcurrent_190a`, `can_module`, `rs485_sp3485`, `buzzer_module`, `hotrc_f10a`.
- Positions in the assembly: battery, battery bar, board bracket. The loose boards are not placed.
- Leg set: the assembly uses the 150 mm links, as in the vendor URDF.

## Sources

- Raspberry Pi 5 STEP (201 MB, not copied): https://datasheets.raspberrypi.com/rpi5/RaspberryPi5-step.zip (MIT)
- Motor: part `6010-8` from the StackForce robot STEP hosted by Seeed Studio, licence not stated. That it equals FS6010-8 is inferred.
- `lidar_ld19_vendor`: Waveshare LD19 STEP, licence not stated, reference only.
- `lidar_stl19p`: modelled from the LDROBOT STL-19P datasheet.
