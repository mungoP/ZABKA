# ŻABKA

**Zero-moment Assisted Bipedal Kinetic Android**

By Mungo Prus-Shearer and Adam Chrostowski

**Why we made it:** we're passionate about robotics and decided a walking robot would be a fun project that connects multiple disciplines of engineering: mechanical design and 3D printing, PCB design, low-level firmware, and machine learning.

ŻABKA ("little frog" in Polish) is a DIY 3D-printed bipedal robot. The current focus is building the legs and getting ready to (hopefully) present our project at Shen Zhen Maker Faire 2026.

<p align="center">
  <img src="docs/images/onshape_assembly.png" alt="ŻABKA leg assembly in Onshape" height="300">
  <img src="docs/images/motor_board_3D-render.png" alt="Motor controller board 3D render" height="300">
  <img src="docs/images/motor_board_PCB.png" alt="Motor controller board PCB layout" height="300">
</p>
<p align="center"><em>Left: leg assembly (Onshape). Middle: motor controller board 3D render (KiCad). Right: motor controller PCB layout (KiCad).</em></p>

## Specs

|                      |                                                                                                |
| -------------------- | ---------------------------------------------------------------------------------------------- |
| **Height**           | 0.45m (without upper body) 0.85m (full body)                                                   |
| **Legs**             | 5 DoF each (3 hip, 1 knee, 1 ankle), 10 DoF total                                              |
| **Actuators**        | MAD 5008 EEE V2.0 BLDC motors (a mix of 170KV and 240KV), each with a custom STSPIN32G4 FOC controller board, on one CAN bus |
| **Compute**          | Raspberry Pi 4 running the walking policy, ESP32-C3 as the real-time CAN bridge                |
| **Power**            | 12S LiPo, two 6S 4000 mAh packs soldered in series (36–50.4 V)                                 |
| **Structure**        | 3D-printed PETG, 4 walls, 10–20 % infill                                                       |
| **Estimated weight** | ~8 kg without arms                                                                             |

## System overview

```mermaid
flowchart LR
    PI["Raspberry Pi 4<br/>RL policy"] <-- "USB serial" --> ESP["ESP32-C3<br/>CAN bridge"]
    IMU["IMU"] --> ESP
    ESP <-- "CAN 1 Mbps" --> J["10 × motor + FOC board<br/>(5 per leg)"]
    BAT["12S LiPo + BMS"] -- "36–50.4 V" --> J
    BAT -- "5 V buck" --> PI
```

The Pi runs the walking policy at 50 Hz. The ESP32 exchanges commands and joint state with all 10 motor boards over CAN at 200 Hz, and each board closes its own FOC current loop and PD position loop. See [`docs/system_architecture.md`](docs/system_architecture.md) for the full design.

## Motor controller schematics

Each joint has its own motor controller board, built around the STSPIN32G4. The full KiCad project is in [`pcb/motor_board/`](pcb/motor_board/).

<p align="center">
  <img src="docs/images/schematic_mcu.png" alt="Motor controller schematic: STSPIN32G4 MCU" width="49%">
  <img src="docs/images/schematic_half-bridge.png" alt="Motor controller schematic: half-bridge power stage" width="49%">
</p>
<p align="center"><em>Left: STSPIN32G4 controller. Right: half-bridge power stage.</em></p>
<p align="center">
  <img src="docs/images/schematic_encoder.png" alt="Motor controller schematic: magnetic encoder" width="49%">
  <img src="docs/images/schematic_CAN.png" alt="Motor controller schematic: CAN bus" width="49%">
</p>
<p align="center"><em>Left: AS5047P magnetic encoder. Right: CAN bus transceiver.</em></p>

## Repository map

| Path                     | Contents                                                                  |
| ------------------------ | ------------------------------------------------------------------------- |
| [`BOM.csv`](BOM.csv)     | Combined bill of materials with running total                             |
| [`docs/`](docs/)         | System architecture, CAN protocol, per-category BOMs, datasheets          |
| [`cad/`](cad/)           | Onshape link and STEP exports of the printed parts                        |
| [`pcb/`](pcb/)           | KiCad project and JLCPCB fabrication files for the motor controller board |
| [`lib/`](lib/)           | Custom KiCad symbols, footprints and 3D models                            |
| [`firmware/`](firmware/) | Motor board FOC firmware and ESP32 CAN bridge firmware                    |
| [`software/`](software/) | Simulation, policy training and the code that runs on the Pi              |

## Status

| Subsystem                     | Status                                                                   |
| ----------------------------- | ------------------------------------------------------------------------ |
| Mechanical design             | Done ([Onshape](cad/))                                                   |
| 3D printing                   | In progress                                                              |
| Motor controller board        | Ordered from JLCPCB, shipping                                            |
| Motors, bearings, fasteners   | In hand                                                                  |
| Control and power electronics | Being purchased ([`electronics_BOM.csv`](docs/BOMs/electronics_BOM.csv)) |
| Firmware                      | Planned                                                                  |
| Walking policy                | Planned                                                                  |

## License

ŻABKA is open source:

- **Hardware** (`pcb/`, `lib/`, `cad/`): [CERN-OHL-S-2.0](LICENSES/CERN-OHL-S-2.0.txt)
- **Firmware and software** (`firmware/`, `software/`): [GPL-3.0-or-later](LICENSES/GPL-3.0.txt)
- **Documentation** (`docs/`, READMEs, BOMs): [CC BY-SA 4.0](LICENSES/CC-BY-SA-4.0.txt)

Anyone may use, modify, build and sell the designs, as long as modified versions are released under the same licence. See [`LICENSE`](LICENSE) for details.

## Onshape Link 

https://cad.onshape.com/documents/36b9c1c47c9663627730077e/w/f549ec7524befbafc4d76888/e/eeef4c7501a8bac773f10d7f
