# CAN protocol

All 10 motor controller boards and the ESP32-C3 bridge share one CAN bus. This document defines the physical layer, timing and message format. For how the bus fits into the rest of the robot, see [`system_architecture.md`](system_architecture.md).

## Physical layer

| Setting | Value |
| ------- | ----- |
| Standard | Classic CAN 2.0, 11-bit IDs. **Not CAN FD**: the ESP32's TWAI controller treats FD frames as errors. The motor boards' TCAN3414 handles classic CAN without any hardware change. |
| Bit rate | 1 Mbps |
| Connectors | JST-GH 4-pin, J4 and J5 on each motor board (wired in parallel, one in, one out) |
| Cable | Twisted CANH/CANL pair, pin 1 to pin 1 on every cable. Total length about 2–3 m, well under the roughly 40 m limit at 1 Mbps. |

### Connector pinout (J4, J5)

| Pin | Signal |
| --- | ------ |
| 1 | CANL |
| 2 | CANH |
| 3 | GND |
| 4 | Spare |

This matches the motor board schematic (`pcb/motor_board/CAN_bus.kicad_sch`). The bridge's GH connectors must use the same pinout.

Many "JST 1.25 mm" listings are actually Molex PicoBlade, which does not mate with JST-GH.

### Topology

```text
 L ankle [TERM] ─ L knee ─ L hip ─ L hip ─ L hip ─┐                 ┌─ R hip ─ R hip ─ R hip ─ R knee ─ R ankle [TERM]
                                                  │                 │
                                          GH ─────┴── ESP32 bridge ─┴───── GH
                                                (SN65HVD230, 120 Ω REMOVED)
```

Electrically this is one linear bus. The bridge sits in the pelvis with two GH connectors wired in parallel (CANH to CANH, CANL to CANL, GND to GND), the same pass-through scheme as the motor boards.

### Termination

- Bridge solder jumpers **JP1 and JP2 only on the two ankle boards**, which are the ends of the bus. Leave them open on every other board.
- Remove the 120 Ω resistor across CANH/CANL on the Waveshare SN65HVD230 board, because the bridge is in the middle of the bus.
- Check with the power off: CANH to CANL should measure about 60 Ω.

## Timing

The ESP32 runs a fixed CAN cycle: one command to each of the 10 boards, then 10 replies, 20 frames in total. At 1 Mbps with 8-byte frames, one frame takes 111 µs at best and 135 µs in the worst case (worst-case bit stuffing).

| CAN cycle rate | Worst-case bus load (one bus, 10 motors) |
| -------------- | ---------------------------------------- |
| 50 Hz | 14 % |
| 100 Hz | 27 % |
| **200 Hz** | **54 % (chosen)** |
| 250 Hz | 68 % |
| 300 Hz | 81 % |
| 370 Hz | 100 % (absolute ceiling) |

200 Hz is 4× the typical 50 Hz policy rate while leaving the bus about half free.

## Messages

The protocol is defined in code in [`firmware/common/include/zabka/can_protocol.h`](../firmware/common/include/zabka/can_protocol.h), a header-only C file that both the motor boards and the ESP32 bridge compile. If this section and the header ever disagree, the header wins and this section is the bug.

### Identifiers

Every identifier is `function << 4 | node`, 11 bits.

| Node | Meaning |
| ---- | ------- |
| 0 | Broadcast. Accepted only by DISABLE, CLEAR and QUERY. |
| 1–14 | A configured board. The bridge's joint map assigns these (10 joints). |
| 15 | Setup ID. Every unconfigured board answers here. |

| Function | ID range | Direction | DLC | Purpose |
| -------- | -------- | --------- | --- | ------- |
| `DISABLE` 0x01 | 0x010–0x01F | bridge → board | any | Go to DAMPING. Node 0 = every board (e-stop). |
| `ENABLE` 0x02 | 0x020–0x02F | bridge → board | any | IDLE or DAMPING → ARMED. |
| `ZERO` 0x03 | 0x030–0x03F | bridge → board | 0 or 4 | Set the joint position here to 0 rad (DLC 0) or to a float32 value in rad (DLC 4, little endian). |
| `CLEAR` 0x04 | 0x040–0x04F | bridge → board | any | Clear a fault by rebooting the board. Refused (BAD_STATE) while ARMED, DAMPING or CALIBRATING, or while the over-voltage phase short is on. Node 0 allowed. |
| `COMMAND` 0x05 | 0x050–0x05F | bridge → board | 8 | MIT impedance command, 200 Hz. The only frame that feeds the timeout. |
| `CALIBRATE` 0x06 | 0x060–0x06F | bridge → board | 1 | Run motor calibration. Byte 0 must be `0xCA`. IDLE only. |
| `CONFIG` 0x07 | 0x070–0x07F | bridge → board | 8 | Set node ID, motor variant, gear ratio, motor-NTC flag. IDLE only. |
| `QUERY` 0x08 | 0x080–0x08F | bridge → board | 1 | Ask for an INFO page (byte 0 = page). Node 0 allowed. |
| `STATE` 0x10 | 0x100–0x10F | board → bridge | 8 | Reply to every COMMAND. |
| `INFO` 0x11 | 0x110–0x11F | board → bridge | 8 | Reply to QUERY; also sent unsolicited after CONFIG and after calibration. |
| `ACK` 0x12 | 0x120–0x12F | board → bridge | 8 | Reply to DISABLE, ENABLE, ZERO, CLEAR, CALIBRATE and CONFIG. |

Lower identifiers win arbitration, so the broadcast DISABLE (0x010) beats everything, and every reply loses to every command. Replies always come from the board's own node ID: 15 while unconfigured, and the new ID straight after a CONFIG.

### Units and packing

All positions, velocities and torques on the bus are **joint side**, at the output of the 20:1 cycloidal gearbox. Each board converts with the gear ratio stored in its flash config (default 20). The current field of STATE is the motor's q-axis current in amps (amplitude-invariant, so peak phase current). Joint torque is roughly `current × Kt × gear ratio`, with Kt ≈ 0.049 N·m/A (170KV) or 0.034 N·m/A (240KV), less gearbox losses.

Fields are packed like the MIT Mini Cheetah actuators: each value is clamped to its range and mapped linearly onto 0 … 2^bits − 1, rounding to the nearest code. A NaN packs as the code nearest zero.

| Field | Bits | Range | Resolution |
| ----- | ---- | ----- | ---------- |
| Position | 16 | −12.5 … 12.5 rad | 0.38 mrad |
| Velocity | 12 | −65 … 65 rad/s | 0.032 rad/s |
| Kp | 12 | 0 … 500 N·m/rad | 0.12 |
| Kd | 12 | 0 … 5 N·m·s/rad | 0.0012 |
| Feed-forward torque | 12 | −18 … 18 N·m | 0.0088 N·m |
| Current (reply) | 12 | −40 … 40 A | 0.020 A |

These are Mini Cheetah's ranges. They fit this joint: the fastest variant (240KV at 50 V) reaches about 63 rad/s at the output. The current clamp (20 A × 0.049 N·m/A × 20 ≈ 19.6 N·m for the 170KV, less for the 240KV) is close to the ±18 N·m torque range.

### COMMAND (bridge → board), 8 bytes

| Byte | Content |
| ---- | ------- |
| 0 | p_des[15:8] |
| 1 | p_des[7:0] |
| 2 | v_des[11:4] |
| 3 | v_des[3:0] << 4 \| kp[11:8] |
| 4 | kp[7:0] |
| 5 | kd[11:4] |
| 6 | kd[3:0] << 4 \| t_ff[11:8] |
| 7 | t_ff[7:0] |

The board computes `torque = kp·(p_des − p) + kd·(v_des − v) + t_ff` at 20 kHz. It converts that to a q-axis current and clamps it, in turn, to the I²t-derated limit, the temperature-derated `I_LIMIT_A`, and (while braking above 53 V) a regen cut-back. COMMANDs that arrived before the last ENABLE are ignored. Until a fresh one arrives, an ARMED board applies zero gains and zero torque.

### STATE (board → bridge), 8 bytes

| Byte | Content |
| ---- | ------- |
| 0 | position[15:8] |
| 1 | position[7:0] |
| 2 | velocity[11:4] |
| 3 | velocity[3:0] << 4 \| current[11:8] |
| 4 | current[7:0] |
| 5 | Fault code (0 = none). Same number as the LED blink count, see below. |
| 6 | Temperature, °C + 40: the hotter of the FET thermistor and the motor thermistor, if one is fitted |
| 7 | flags << 4 \| state |

States: 0 BOOT, 1 IDLE, 2 ARMED, 3 DAMPING, 4 FAULT, 5 CALIBRATING. Flags: bit 0 configured, bit 1 calibrated, bit 2 zeroed since power-up, bit 3 current limit derated (I²t, temperature or regen).

### ACK (board → bridge), 8 bytes

Byte 0 is the function being acknowledged, byte 1 the result, byte 2 the state after the command, byte 3 the fault code, and bytes 4–7 are 0.

| Result | Meaning |
| ------ | ------- |
| 0 | OK |
| 1 | Not allowed in this state |
| 2 | Bad arguments (DLC, key, range) |
| 3 | Not configured |
| 4 | Not calibrated |
| 5 | Not zeroed since power-up |
| 6 | A fault is latched |
| 7 | Flash write or verify failed |
| 8 | Gate driver not ready (usually VM is off) |
| 9 | Encoder or current-sense offsets not valid |
| 10 | VBUS outside 30–58 V |

An ENABLE is accepted only when the board is configured, calibrated and zeroed, the gate driver is ready, the sensors are valid, VBUS is in range and no fault is latched. An ACK of OK means the request was posted. The control loop applies it within one PWM period (50 µs) and checks again then.

### CONFIG (bridge → board), 8 bytes

| Byte | Content |
| ---- | ------- |
| 0 | New node ID, 1–14 |
| 1 | Motor variant: 0 = 170KV, 1 = 240KV |
| 2–3 | Gear ratio × 100, little endian (2000 = 20:1, allowed 1:1 to 100:1) |
| 4 | Flags: bit 0 = motor NTC fitted to J3 (default 0: I²t alone protects the motor) |
| 5–6 | 0 |
| 7 | `0xC5` |

Send CONFIG to the board's current ID (15 when unconfigured) **with only that board on the bus**. Changing the variant clears the calibration. The board writes flash, sends an ACK, then sends INFO page 0 from its new ID. See [`firmware/motor_controller/README.md`](../firmware/motor_controller/README.md#board-configuration-and-calibration) for the full setup flow.

### INFO (board → bridge), 8 bytes, byte 0 = page

| Page | Bytes 1–7 |
| ---- | --------- |
| 0 identity | [1] node ID, [2] variant, [3–4] gear ratio × 100, [5] config flags, [6] state flags (as STATE byte 7 high nibble), [7] firmware version major << 4 \| minor |
| 1 calibration | [1] pole pairs, [2] encoder direction (int8, ±1), [3–4] phase resistance in 0.1 mΩ, [5–6] phase inductance in 0.1 µH, [7] last calibration result (0 = OK) |
| 2 telemetry | [1–2] VBUS in 10 mV, [3] FET temperature + 40, [4] motor temperature + 40 (0xFF = not fitted), [5] I²t in % of the limit, [6] state, [7] fault code |
| 3 fault | [1] fault code, [2] last gate-driver STATUS register, [3] reset cause, [4] peak control-ISR load in % of the PWM period, [5] encoder bad-frame rate in 0.1 %, [6] last AS5047P DIAAGC[11:8] |

Calibration results: 0 OK, 1 could not reach the test current, 2 resistance out of range, 3 inductance out of range, 4 encoder invalid, 5 rotor did not move, 6 pole pairs ≠ 14, 7 offset samples inconsistent, 8 aborted. Reset-cause bits: 0x01 power-on/BOR, 0x02 NRST pin, 0x04 software, 0x08 IWDG, 0x10 WWDG, 0x20 low-power, 0x40 option-byte load, 0x80 a fault code survived the reset.

### Fault codes

| Code | Fault |
| ---- | ----- |
| 1 | Phase overcurrent (`I_TRIP_A`) |
| 2 | VBUS overvoltage (58 V) |
| 3 | VBUS undervoltage (30 V) while the power stage is on |
| 4 | FET overtemperature (100 °C) |
| 5 | Motor overtemperature (100 °C, only with an NTC fitted) |
| 6 | I²t |
| 7 | Encoder (bad frames, parity, DIAAGC) |
| 8 | Current sense (ADC rail or offset) |
| 9 | Gate driver nFAULT (hardware break) |
| 10 | Gate driver STATUS (VDS, thermal, VCC UVLO, reset, or unlocked while armed) |
| 11 | Gate driver I²C (3 failed STATUS reads while armed) |
| 12 | Thermistor open or shorted |
| 13 | Watchdog reset |
| 14 | HardFault |
| 15 | System (NMI, clock failure, flash ECC, CPU lockup) |
| 16 | Control ISR overrun |
| 17 | Internal consistency check |

### Stop states and timeout

| State | Power stage | Entered by | Left by |
| ----- | ----------- | ---------- | ------- |
| IDLE | PWM off | Power-up | ENABLE, CALIBRATE |
| ARMED | Impedance control | ENABLE | DISABLE, timeout, fault |
| **DAMPING** | Current-controlled: Kp = 0, small Kd (1 N·m·s/rad at the joint), current clamped to `I_CONT_A`, all fault checks active. **Not a phase short.** | DISABLE (including the broadcast e-stop), the 50 ms timeout | ENABLE, fault |
| **FAULT** | All six gates off, latched | Any measured fault, or a watchdog/HardFault reset | CLEAR (reboots the board) or a power cycle |

If a motor board receives no valid COMMAND for **50 ms** while ARMED, it goes to DAMPING on its own. If damping itself cannot run, because the encoder or current sense has failed, that is a measured fault and the board goes to FAULT.

DAMPING is not a phase short because shorting the phases gives an uncontrolled current of about back-EMF / R. That is roughly 24 A for a 170KV motor back-driven at about 1000 rpm, enough to overheat the windings. In FAULT the gates are simply off, and the motor coasts. A coasting motor only pumps the bus once its back-EMF exceeds the bus voltage (about 8500 rpm for the 170KV at 50 V). The one exception: if VBUS keeps rising above 65 V while in FAULT, the board switches every low-side FET on (a phase short) until VBUS falls below 60 V, to protect the STSPIN32G4 (75 V maximum).

### Joint zero

The board does **not** store a joint zero. The AS5047P is a single-turn sensor on the motor shaft and the gearbox is 20:1, so after a power cycle the joint angle is only known within 1/20 of a turn. At every power-up, put the robot in a known pose and send ZERO to each joint (DLC 4 carries the joint angle of that pose). A board refuses ENABLE until it has been zeroed.

### Typical bridge sequence

1. Power up. Every board is IDLE with PWM off.
2. QUERY page 0 (broadcast) and check each node's variant and flags.
3. With the robot in its known pose, send ZERO to every node.
4. ENABLE each node, then send COMMAND frames at 200 Hz, each answered by STATE.
5. E-stop: broadcast DISABLE (ID 0x010). Every board goes to DAMPING.
