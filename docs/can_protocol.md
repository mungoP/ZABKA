# CAN protocol

One CAN bus, 10 motor boards and the ESP32-C3 bridge. Classic CAN 2.0, 11-bit IDs, 1 Mbps. The Pi ↔ bridge link is in [`bridge_protocol.md`](bridge_protocol.md).

Not CAN FD, even though the TCAN3414 on the motor boards could do it: the ESP32's TWAI controller treats FD frames as errors.

## Wiring

Every board has two JST-GH 4-pin connectors (J4 and J5) wired in parallel, so the bus just daisy-chains through the leg. Pinout on both: 1 CANL, 2 CANH, 3 GND, 4 spare. Run cables pin 1 to pin 1, with CANH/CANL twisted.

Watch out when buying cables: lots of "JST 1.25 mm" listings are actually Molex PicoBlade, which looks the same and doesn't mate with GH.

```text
 L ankle [TERM] ─ L knee ─ L hip ─ L hip ─ L hip ─┐                 ┌─ R hip ─ R hip ─ R hip ─ R knee ─ R ankle [TERM]
                                                  │                 │
                                          GH ─────┴── ESP32 bridge ─┴───── GH
                                                (SN65HVD230, 120 Ω REMOVED)
```

The bridge sits in the pelvis, in the middle of what is electrically one long bus. That means:

- Bridge solder jumpers JP1 and JP2 on the two ankle boards only. Leave them open everywhere else.
- Desolder the 120 Ω resistor on the Waveshare SN65HVD230 board.
- With power off, CANH to CANL should read about 60 Ω. If you get 40 Ω, a third terminator is still in somewhere.

## Timing

Every 5 ms (200 Hz) the bridge sends one COMMAND to each board and gets 10 STATE replies back, 20 frames in total. A worst-case 8-byte frame takes 135 µs, so that's about 54 % bus load. That's 4× the 50 Hz policy rate with half the bus spare. The absolute ceiling on one bus is about 370 Hz.

## Messages

The real definition is [`firmware/common/include/zabka/can_protocol.h`](../firmware/common/include/zabka/can_protocol.h). Both the motor boards and the bridge compile it. If this doc and the header disagree, go with the header and fix the doc.

An identifier is `function << 4 | node`. Node 0 is broadcast (only DISABLE, CLEAR and QUERY accept it), 1–14 are configured boards, and 15 is where every unconfigured board answers. Replies always come from the board's own node ID.

| Function | IDs | Dir | DLC | What it does |
| --- | --- | --- | --- | --- |
| `DISABLE` 0x01 | 0x010–0x01F | → board | any | Go to DAMPING. Broadcast is the e-stop |
| `ENABLE` 0x02 | 0x020–0x02F | → board | any | IDLE or DAMPING → ARMED |
| `ZERO` 0x03 | 0x030–0x03F | → board | 0 or 4 | Set the current joint position to 0 rad, or to a float32 (little endian) |
| `CLEAR` 0x04 | 0x040–0x04F | → board | any | Reboot to clear a fault |
| `COMMAND` 0x05 | 0x050–0x05F | → board | 8 | MIT impedance command, 200 Hz |
| `CALIBRATE` 0x06 | 0x060–0x06F | → board | 1 | Byte 0 must be `0xCA`. IDLE only |
| `CONFIG` 0x07 | 0x070–0x07F | → board | 8 | Node ID, variant, gear ratio, flags. IDLE only |
| `QUERY` 0x08 | 0x080–0x08F | → board | 1 | Ask for INFO page N |
| `STATE` 0x10 | 0x100–0x10F | → bridge | 8 | Reply to every COMMAND |
| `INFO` 0x11 | 0x110–0x11F | → bridge | 8 | Reply to QUERY, also sent after CONFIG and calibration |
| `ACK` 0x12 | 0x120–0x12F | → bridge | 8 | Reply to everything else |

Lower IDs win arbitration, so the broadcast DISABLE (0x010) beats everything and every command beats every reply. That's deliberate. It's also why the boards have auto-retransmission turned on.

Only COMMAND resets the 50 ms timeout. Sending QUERYs to a board doesn't keep it armed.

### Units

Everything on the bus is joint side, after the 20:1 cycloidal gearbox. The board converts using the gear ratio in its config. The one exception is the current field in STATE, which is the motor's q-axis current in amps. To get joint torque, multiply by Kt (about 0.049 N·m/A for the 170KV, 0.034 for the 240KV) and by 20.

Values are packed the Mini Cheetah way: clamp to the range, then map linearly onto the integer codes. We kept Mini Cheetah's ranges because they happen to fit. The 240KV at 50 V tops out around 63 rad/s at the joint, and the 170KV's 20 A clamp works out to about 19.6 N·m.

| Field | Bits | Range |
| --- | --- | --- |
| Position | 16 | ±12.5 rad |
| Velocity | 12 | ±65 rad/s |
| Kp | 12 | 0–500 N·m/rad |
| Kd | 12 | 0–5 N·m·s/rad |
| Feed-forward torque | 12 | ±18 N·m |
| Current (STATE only) | 12 | ±40 A |

### COMMAND and STATE

Same layout as the Mini Cheetah:

| Byte | COMMAND | STATE |
| --- | --- | --- |
| 0 | p_des[15:8] | position[15:8] |
| 1 | p_des[7:0] | position[7:0] |
| 2 | v_des[11:4] | velocity[11:4] |
| 3 | v_des[3:0] << 4 \| kp[11:8] | velocity[3:0] << 4 \| current[11:8] |
| 4 | kp[7:0] | current[7:0] |
| 5 | kd[11:4] | fault code (0 = none) |
| 6 | kd[3:0] << 4 \| t_ff[11:8] | temperature + 40 °C (hotter of FET and motor) |
| 7 | t_ff[7:0] | flags << 4 \| state |

The board runs `torque = kp·(p_des − p) + kd·(v_des − v) + t_ff` at 20 kHz. It then clamps the result by I²t, by temperature and, above 53 V, by a regen cut-back. After an ENABLE it holds zero torque until a fresh COMMAND arrives, so a stale command from before the stop never gets applied.

States: 0 BOOT, 1 IDLE, 2 ARMED, 3 DAMPING, 4 FAULT, 5 CALIBRATING. Flags: bit 0 configured, bit 1 calibrated, bit 2 zeroed since power-up, bit 3 current limit derated.

### ACK

Byte 0 is the function being acked, byte 1 the result, byte 2 the state afterwards and byte 3 the fault code.

Results: 0 OK, 1 wrong state, 2 bad arguments, 3 not configured, 4 not calibrated, 5 not zeroed, 6 fault latched, 7 flash write failed, 8 gate driver not ready (usually VM is off), 9 sensor offsets invalid, 10 VBUS outside 30–58 V.

An OK means the request was accepted, not that it's done. The control loop applies it within one PWM period and checks everything again then. To be sure the board armed, check the state in the next STATE.

### CONFIG

| Byte | |
| --- | --- |
| 0 | New node ID, 1–14 |
| 1 | Variant: 0 = 170KV, 1 = 240KV |
| 2–3 | Gear ratio × 100, little endian (2000 = 20:1) |
| 4 | Bit 0: motor NTC fitted on J3 |
| 5–6 | 0 |
| 7 | `0xC5` (key) |

Only have one board on the bus when you send this. Two unconfigured boards would both answer on ID 15 and both take the new ID. The full setup steps are in the [firmware README](../firmware/motor_controller/README.md#setting-up-a-new-board).

### INFO pages

Byte 0 is the page number.

- Page 0, identity: node ID, variant, gear ratio × 100, config flags, state flags, firmware version.
- Page 1, calibration: pole pairs, encoder direction, phase R (0.1 mΩ), phase L (0.1 µH), result code.
- Page 2, telemetry: VBUS (10 mV), FET temp + 40, motor temp + 40 (0xFF if none), I²t %, state, fault code.
- Page 3, debugging: fault code, last gate-driver STATUS, reset cause, peak control-ISR load (% of the 50 µs period), encoder bad-frame rate (0.1 %), last AS5047P DIAAGC[11:8].

Byte offsets are in the header. Calibration result codes: 0 OK, 1 couldn't reach test current, 2 R out of range, 3 L out of range, 4 encoder invalid, 5 rotor didn't move, 6 pole pairs ≠ 14, 7 inconsistent offsets, 8 aborted.

### Fault codes

These match the LED blink count.

| Code | Fault |
| --- | --- |
| 1 | Phase overcurrent (`I_TRIP_A`) |
| 2 | VBUS over 58 V |
| 3 | VBUS under 30 V with the power stage on |
| 4 | FET over 100 °C |
| 5 | Motor over 100 °C (only with an NTC fitted) |
| 6 | I²t |
| 7 | Encoder |
| 8 | Current sense |
| 9 | Gate driver nFAULT |
| 10 | Gate driver STATUS |
| 11 | Gate driver I²C (3 failed reads) |
| 12 | Thermistor open or shorted |
| 13 | Watchdog reset |
| 14 | HardFault |
| 15 | System (NMI, clock failure, flash ECC, lockup) |
| 16 | Control ISR overrun |
| 17 | Internal consistency check |

## Stopping

There are two ways a board stops, and they're different on purpose.

DAMPING is the soft stop. It's what DISABLE, the broadcast e-stop and the 50 ms timeout all do. The current loop keeps running with Kp = 0, Kd = 1 N·m·s/rad and the current clamped to the continuous rating, so the legs sag down slowly instead of dropping. It is not a phase short. Shorting the phases on a back-driven motor gives an uncontrolled current of about back-EMF / R. That's roughly 24 A for a 170KV at 1000 rpm, which is enough to cook the windings. ENABLE takes a board back out of DAMPING.

FAULT is the hard stop, for anything a board actually measures going wrong. All six gates go off and the motor coasts. It stays latched until CLEAR (which reboots the board) or a power cycle. If DAMPING can't run because the encoder or current sense died, the board goes to FAULT instead.

The one time FAULT shorts the phases is when VBUS keeps climbing above 65 V. That only happens if something spins a coasting motor fast enough to pump the bus, which takes about 8500 rpm for the 170KV at 50 V. The short is released below 60 V. CLEAR is refused while it's on.

## Joint zero

Boards don't remember where zero is. The encoder is single-turn on the motor side of a 20:1 gearbox, so after a power cycle the joint could be in any of 20 positions. A board won't ENABLE until it's been zeroed since power-up.

Startup sequence for the bridge:

1. Power up. All boards are IDLE.
2. Broadcast QUERY page 0 and check that every node is there with the right variant.
3. Put the robot in its known pose and send ZERO to each node with that pose's joint angle.
4. ENABLE each node, then stream COMMANDs at 200 Hz.
5. E-stop is a broadcast DISABLE (ID 0x010).
