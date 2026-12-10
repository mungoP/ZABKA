# PCB

KiCad 10 project for the motor controller board. There's one on the back of every joint motor, 10 in total.

|  |  |
| --- | --- |
| Size | 58 mm round (72.97 × 69.84 mm including the mounting tabs) |
| Stackup | 4 layers, 1.6 mm, 1 oz outer / 0.5 oz inner, ENIG |
| Controller | STSPIN32G4 (STM32G431 + three-phase gate driver + buck) |
| Power stage | 6 × HYG053N10NS1C2 100 V MOSFETs, three 1 mΩ shunts, 36–50.4 V in |
| Sensing | AS5047P magnetic encoder, bus voltage, board and motor temperature |
| Interface | CAN (TCAN3414) on two JST-GH connectors, SWD on JST-GH |

The copper is thinner than we'd like for 20+ A phases, but JLC's Economic PCBA doesn't do 2 oz. Keep that in mind before pushing more current through it or narrowing any of the power traces.

The schematic is split into sheets: `power_input`, `half_bridge`, `controller`, `encoder`, `monitoring` and `CAN_bus`. How it fits into the robot is in [`docs/system_architecture.md`](../docs/system_architecture.md#motor-controller-board), and the MCU pin map is in the [firmware README](../firmware/motor_controller/README.md#pin-map).

## Ordering and assembly

Everything JLCPCB got is in `motor_board/JLC_fab/`: Gerbers, the BOM and CPL files, and `ORDER_SETTINGS.txt` with what we picked on the order page.

JLC assembles all the SMT parts on the top side. You solder three parts yourself: C17 (220 µF bulk cap), J2 (XT30) and J1 (SWD). They're in [`docs/BOMs/actuator_BOM.csv`](../docs/BOMs/actuator_BOM.csv).

## Bring-up so far

First board powered up from the battery on 4 Dec 2026: 3.3 V and the ~8 V gate drive rail both came up fine. It makes a quiet high-pitched whine. That's the STSPIN32G4's buck skipping pulses at light load, and it's harmless. It'll probably keep doing it at idle even with firmware running, because the board doesn't draw enough at 12S to stop it. A bigger or moulded inductor for L1 in a later revision should quieten it.

Flashing: power the board through the XT30 and plug an ST-Link into J1. Pin 1 on J1 is only a 3.3 V sense line, so the ST-Link won't power the board.

## Libraries

Basic JLC parts come from CDFER's [JLCPCB KiCad Library](https://github.com/CDFER/JLCPCB-Kicad-Library). Install it from KiCad's Plugin and Content Manager. Extended parts were pulled from LCSC with [easyeda2kicad](https://github.com/uPesy/easyeda2kicad.py) and live in [`lib/kicad/`](../lib/kicad/), which the project already points to.

Be careful with the easyeda2kicad symbols. A lot of them have unnamed pins, so you can't tell which end of a diode is the cathode from the pin numbers. Check polarity against the symbol graphics and the datasheet.
