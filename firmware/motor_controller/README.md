# Motor controller firmware

Firmware for the STSPIN32G4 on each motor board. CubeMX HAL project, built with PlatformIO.

Status (Dec 2026): builds and passes host tests. Only the blinky image has run on a board so far. Control ISR time is estimated at about 20 µs of the 50 µs period and still needs measuring.

## Folder overview

```
motor_controller/
├── Core/                    CubeMX: init code, main.c
│   ├── Inc/                 generated peripheral headers
│   └── Src/                 generated init, ISRs, main
├── Drivers/                 ST HAL + CMSIS (vendor)
├── control/                 pure C control core, no HAL
│   ├── include/control/     public core headers
│   ├── src/                 FOC math, encoder, PLL, gate-driver registers,
│   │                        config record, calibration, faults, state machine
│   └── library.json         builds it as a separate PIO library
├── board/                   thin HAL/LL wrappers per peripheral
│   ├── include/board/       driver interfaces app calls
│   ├── src/                 PWM + break, ADC/op-amps, encoder SPI, gate-driver
│   │                        I2C, FDCAN, flash config pages, IWDG/reset, LED
│   └── foc_test/            test doubles for env:FOC-test
├── app/                     glue: ISRs, 1 kHz tick, main loop, CAN handling
│   ├── include/app/         app_init / app_loop / app_tick_1khz / fault hooks
│   ├── src/                 wires board ↔ control
│   └── blinky/              bring-up image (env:blinky), used instead of src/
├── test/                    host unit tests for control/, one folder each
├── boards/stspin32g4.json   PlatformIO board definition
├── scripts/pio_extra.py     FPU/link flags, -Werror on board/ + app/
├── platformio.ini           firmware envs + native test env
└── motor_controller.ioc     CubeMX pins/clocks source of truth
```

`control/` is built without the HAL include paths, so it can't touch hardware and runs as host tests. Only `board/` touches hardware. The CAN frame format is in `../common/include/zabka/can_protocol.h`, shared with the ESP32 bridge.

## CubeMX hand edits

These were edited by hand in both the `.ioc` and the generated code. Regenerating from the CubeMX GUI reverts some of them. If you regenerate, check `git diff Core/` against this table.

| Setting | File | Why |
| --- | --- | --- |
| PE14 (READY) pull-up | `gpio.c` | READY is open-drain, no external pull-up |
| TIM1 OSSI = 1, OSSR = 1 | `tim.c` | Gate inputs driven low after a break instead of floating (RM0440 Table 282) |
| TIM1 TRGO2 = OC4REF | `tim.c` | Generated mode triggered the ADC twice per PWM period |
| FDCAN1 prescaler 2, seg1 67, seg2 17, SJW 17 | `fdcan.c` | 1 Mbit/s at 85 MHz, 80 % sample point (generated was 3.5 Mbit/s) |
| FDCAN1 auto-retransmission | `fdcan.c` | Replies lose arbitration to commands |
| FDCAN1 one standard filter | `fdcan.c` | Needed by `board/src/can.c` |

The `USER CODE` blocks in `main.c` and `stm32g4xx_it.c` (app calls, LED boot signature, `Error_Handler()`) and the linker script (`CONFIG` region, `.noinit`) survive regeneration. CubeMX also writes CMake files; they're unused and gitignored.

PWM outputs, the TIM1 break interrupt, op-amps, ADC calibration, SPI3, the CAN filter, IWDG and CSS are set up at run time in `board/`, not in the `.ioc`.

## Building and testing

Needs PlatformIO Core (`brew install platformio`).

```sh
pio run                          # debug build
pio run -e release               # -Os
pio run -t upload                # flash over ST-Link
pio run -e blinky -t upload      # bring-up image: gates low, LED blinks
pio run -e FOC-test -t upload    # spins an unloaded motor, no encoder or CAN
pio run -t compiledb             # compile_commands.json for clangd
pio test -e native               # host tests
pio test -e native -f test_foc_math -v
```

- Always pass `-e native` to `pio test`.
- The native build uses ASan and UBSan.
- Switching between `pio test` and `pio run` forces a full rebuild.
- clangd needs `--query-driver=**/arm-none-eabi-gcc`.
- New test: copy `test/test_control_version/`. Tests only link `control/`, so hardware needs a fake in the test folder.

## Bench supply below 30 V

Below 30 V, ENABLE is refused and an armed board faults. For a lab supply, override it in a local env:

```ini
build_flags = -DMC_VBUS_UV_V=10.0f
```

The other voltage and temperature limits in `mc_faults.h` can be overridden the same way. The current limits can't.

## FOC test (`env:FOC-test`)

Full firmware with three `board/` files replaced by fakes in `board/foc_test/`:

- `can_script.c`: plays ZERO, ENABLE and 200 Hz COMMANDs.
- `encoder_virtual.c`: fake AS5047P angle that follows the script speed.
- `flash_config_preset.c`: configured and calibrated in RAM (node 1, 170KV, gear 1, 14 pole pairs).

The rotor follows the rotating field open-loop. After boot it waits 5 s, ramps to 200 rpm and holds that speed while the current steps down from 6 A to 1 A (2.5 s per step). Then it ramps down, times out into DAMPING and reboots into IDLE. Reset to run it again. The profile is `PROFILE` in `can_script.c`, and progress is in `g_foc_test` over SWD.

Never use this image on a motor in a leg. It ignores the real encoder.

## Run-time structure

| Context | Priority | Rate | Work |
| --- | --- | --- | --- |
| TIM1 break | 0 | on nFAULT | Latch the fault (hardware already cut the gates) |
| ADC1_2 (control ISR) | 1 | 20 kHz | Currents, VBUS, encoder, FOC, PWM |
| FDCAN1 RX | 2 | per frame | Decode commands, send STATE / ACK / INFO |
| SysTick → `app_tick_1khz()` | 15 | 1 kHz | Temperatures, CAN timeout, watchdog, LED |
| `app_loop()` | — | free-running | Gate-driver I²C, flash writes |

Only the control ISR changes state; everything else posts requests. `control/` is built at `-O2` in every env. The ISR's worst-case time is reported in CAN `INFO` page 3, and an overrun is fault 16.

## Fault shutdown

1. `app_fault_trip()` latches the first fault, triggers a TIM1 software break (all six gate inputs low) and saves the code in `.noinit`.
2. In FAULT the main loop unlocks the gate driver, which forces all gates low on its own.
3. nFAULT is wired to `TIM1_BKIN`, so driver faults cut the gates without the CPU. CPU lockup and HSE failure use the same break. Once configured, nFAULT latches a fault even in IDLE.
4. The IWDG times out after 5 ms. It's only kicked if the control ISR and main loop are both running. A watchdog reset or HardFault reboots into FAULT.
5. CLEAR reboots the board. It's refused while ARMED, DAMPING or CALIBRATING.

If VBUS stays above 65 V for 1 ms in FAULT, all low sides turn on until it drops below 60 V (STSPIN32G4 VM max is 75 V).

A VDS fault clears itself in the driver after about 160 µs, so it rarely shows in STATUS. Check the TIM1 `BIF` flag and the `DRIVER_NFAULT` code instead.

## Status LED (PD2)

| Pattern | Meaning |
| --- | --- |
| 3 quick flashes after reset | Boot signature (every image). Repeating means a reset loop |
| 20 Hz flicker | `Error_Handler()`, usually the HSE crystal didn't start |
| Even 1 Hz | Blinky image |
| Short flash every second | IDLE, ready |
| Double flash every second | IDLE, not configured or not calibrated |
| On | ARMED |
| 4 Hz | DAMPING |
| 10 Hz | CALIBRATING |
| N flashes, pause | FAULT code N ([table](../../docs/can_protocol.md#fault-codes)) |

## Setting up a new board

A blank board answers on ID 15 with 170KV limits, 20:1 gear ratio and no motor NTC. It won't arm until it's configured, calibrated and zeroed.

1. Configure: with only this board on the bus, send `CONFIG` to `0x07F` with node ID (1–14), variant (0 = 170KV, 1 = 240KV), gear ratio × 100 and the motor-NTC flag. Changing the variant clears the calibration.
2. Calibrate: VM on, joint free to move about 10°. Send `CALIBRATE` (byte 0 = `0xCA`). It takes about 8 s and measures R, L, pole pairs (must be 14), encoder direction and offset. Results are in `INFO` page 1. Line-to-line R = 2 × phase R.
3. Zero at every power-up: put the robot in a known pose, send `ZERO` with the joint angle (DLC 4) or DLC 0 for 0 rad, then `ENABLE`. The encoder is single-turn behind a 20:1 gearbox, so the joint angle is lost on power-off.

Positive direction is the rotor direction for field steps U → V → W. Per-joint sign flips belong in the bridge.

Config is stored in flash pages 62 and 63, alternating, with a sequence number and CRC. It's only written in IDLE.

## Motors and limits

5 × 170KV and 5 × 240KV MAD 5008. The variant sets the current limits and Kt.

Only the pole pairs (14) and magnet rating (150 °C) are confirmed from MAD. Resistance and the 240KV current rating are estimates, so use the R measured at calibration.

| | 170KV | 240KV |
| --- | --- | --- |
| Kt (8.27 / KV) | 0.049 N·m/A | 0.034 N·m/A |
| `I_CONT_A` | 8 A | 11 A |
| `I_LIMIT_A` | 20 A | 27 A |
| `I2T_LIMIT` | 672 A²·s | 1216 A²·s |
| `I_TRIP_A` | 25 A | 34 A |

Continuous current is about 60 % of MAD's 180 s rating, since that rating assumes propeller airflow. Current sense range is ±49 A (1 mΩ shunt, gain ≈ 33).

| Limit | Value |
| --- | --- |
| VBUS regen cut-back | 53 V |
| VBUS overvoltage | 58 V |
| VBUS undervoltage (armed) | 30 V |
| FET temp derate / fault | 80 / 100 °C |
| Motor temp derate / fault (NTC fitted) | 80 / 100 °C |

VBUS is corrected with VREFINT because the 3.3 V rail can be 3.1–3.5 V.

## Pin map

From `motor_controller.ioc`, net names from the KiCad schematic.

| Pin | Function | Net | Notes |
| --- | --- | --- | --- |
| PA0 | ADC1_IN1 | `VBUS_SENSE` | 75k / 3k divider |
| PC0 | ADC1_IN6 | `MOTOR_TEMP` | J3 |
| PA4 | ADC2_IN17 | `MOSFET_TEMP` | TH1 |
| PA1 / PA3 / PA2 | OPAMP1 + / − / out | `OPP1` `OPN1` `OPO1` | Phase U shunt |
| PA7 / PA5 / PA6 | OPAMP2 + / − / out | `OPP2` `OPN2` `OPO2` | Phase V shunt |
| PB0 / PB2 / PB1 | OPAMP3 + / − / out | `OPP3` `OPN3` `OPO3` | Phase W shunt |
| PA15 | GPIO out | `ENC_CS` | AS5047P CS |
| PB3 / PB4 / PB5 | SPI3 SCK / MISO / MOSI | `ENC_*` | AS5047P |
| PA11 / PA12 | FDCAN1 RX / TX | `CAN_RX` `CAN_TX` | TCAN3414 |
| PD2 | GPIO out | `STATUS_LED` | |
| PA13 / PA14 / PG10 | SWDIO / SWCLK / NRST | | J1 |
| PB8 | BOOT0 | `BOOT0` | Pulled down by R2 |
| PF0 / PF1 | HSE | `OSC_IN` `OSC_OUT` | 25 MHz crystal |
| PA10 | GPIO out, low | not connected | Keeps the UCPD dead-battery pull-down on PB4 off |

Internal pins (MCU to gate driver, inside the package):

| Pin | Function | Driver pin |
| --- | --- | --- |
| PE9 / PE8 | TIM1 CH1 / CH1N | INHU / INLU |
| PE11 / PE10 | TIM1 CH2 / CH2N | INHV / INLV |
| PE13 / PE12 | TIM1 CH3 / CH3N | INHW / INLW |
| PE15 | TIM1_BKIN | nFAULT |
| PE14 | GPIO in, pull-up | READY |
| PE7 | GPIO out | WAKE |
| PC8 / PC9 | I2C3 SCL / SDA | Driver config, address 0x47 |
