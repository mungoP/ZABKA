# Bridge protocol (Pi ↔ ESP32)

How the Raspberry Pi talks to the ESP32-C3 CAN bridge. The CAN side, bridge to motor boards, is in [`can_protocol.md`](can_protocol.md).

The real definition is [`firmware/common/include/zabka/bridge_protocol.h`](../firmware/common/include/zabka/bridge_protocol.h). The bridge firmware compiles it, and the Pi side, [`software/bridge/zabka_bridge/protocol.py`](../software/bridge/zabka_bridge/protocol.py), is a straight port of it. If this doc and the header disagree, go with the header and fix the doc. Both sides test against the same golden bytes in [`firmware/common/test_vectors/bridge_vectors.h`](../firmware/common/test_vectors/bridge_vectors.h).

## Link

One USB cable from the Pi to the C3's built-in USB port. It's the chip's own USB-Serial-JTAG, so it shows up as a CDC serial port (`/dev/ttyACM0` on the Pi). It runs at full-speed USB whatever baud rate the Pi asks for, so the baud setting doesn't matter.

Upward traffic is one 138-byte frame every 5 ms, about 28 kB/s, a small fraction of what the link can carry.

The bridge's log output goes to the UART pins (GPIO 20/21), not to USB, so it can't break up the binary stream. Bridge messages meant for the Pi go in LOG packets instead.

## Framing

```text
raw packet  = type (1) | seq (1) | payload (0–160) | CRC16 (2, little endian)
on the wire = 0x00 | COBS(raw packet) | 0x00
```

- **COBS** (consistent overhead byte stuffing) removes every zero byte from the packet, so `0x00` only ever marks a frame boundary. A receiver that joins mid-stream or loses a byte just waits for the next `0x00`.
- The **leading** `0x00` matters too. Anything that sneaks onto the line before a frame, such as the C3's ROM boot banner, ends up in a frame of its own, fails its CRC and is dropped, instead of corrupting the real frame. Empty frames (two zeros in a row) are ignored.
- **CRC** is CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection, no final XOR. It covers type, seq and payload. The check value for `"123456789"` is 0x29B1.
- **seq** counts up per direction and wraps at 255. It's only there so a receiver can count drops. Nothing is ever retransmitted: the next STATE or TARGETS replaces the lost one.

## Slots, nodes and signs

TARGETS and STATE address joints by **slot**, 0–9, in the policy's joint order. ADMIN and REPLY address boards by **CAN node ID**, 1–14 (0 = broadcast, 15 = an unconfigured board).

The bridge holds the map from slot to node, and a sign per slot, in `firmware/esp32_bridge/core/src/joint_map.c`. PONG reports it, so the Pi can check it matches the robot model. For an inverted slot, the bridge negates position, velocity and torque in COMMAND, position, velocity and current in STATE, and the angle in a ZERO. It does this on the integer codes (code → max − code), which is exact because every one of those ranges is symmetric about zero. Kp and Kd are never touched.

Everything the Pi sends and receives is therefore in the robot model's frame. The motor boards' own convention (positive = field stepping U → V → W) never reaches the Pi.

## Packets

### Pi → bridge

| Type | Payload | What it does |
| --- | --- | --- |
| `PING` 0x01 | none | Answered with PONG |
| `TARGETS` 0x02 | 82 bytes | Joint targets. Feeds the 50 ms watchdog |
| `ADMIN` 0x03 | 11 bytes | One CAN frame for a board |
| `ARM` 0x04 | 1 byte, `0xA5` | Clear the stop latch: STOPPED → RUNNING |
| `STOP` 0x05 | none | Latch STOPPED (a software e-stop) |

**TARGETS** is a 16-bit slot mask, then ten 8-byte COMMAND payloads exactly as in [`can_protocol.md`](can_protocol.md#command-and-state), in slot order. The bridge keeps the latest TARGETS and sends each masked slot's COMMAND every 5 ms. The policy runs at 50 Hz, so each target goes out about four times. A slot whose bit is clear gets no COMMAND at all, so that board times out into DAMPING after 50 ms. That's how you leave one joint out.

**ADMIN** is `function, node, DLC, data[8]`. The bridge queues it and sends it between COMMANDs, up to two per cycle with eight waiting. Only DISABLE, ENABLE, ZERO, CLEAR, CALIBRATE, CONFIG and QUERY are allowed. COMMAND is not, because COMMANDs come from TARGETS. ENABLE and CALIBRATE also need the bridge to be RUNNING, because both make a motor move and the e-stop has to be able to stop them. The board's answer comes back as a REPLY. The bridge's own answer, whether it queued the frame, comes back as a BRIDGE_ACK.

**ARM** is refused unless all of these are true:
- the e-stop reads "run"
- CAN isn't bus-off
- no battery cut-off is latched, and the pack isn't already below the cut-off
- a TARGETS packet arrived in the last 50 ms

The last condition means the Pi must already be streaming before it arms. Otherwise the watchdog would trip at once. A successful ARM clears every latched stop reason.

### Bridge → Pi

| Type | Payload | When |
| --- | --- | --- |
| `STATE` 0x81 | 132 bytes | Every 5 ms |
| `REPLY` 0x82 | 11 bytes | Each ACK or INFO frame from a board: `CAN ID (2), DLC, data[8]` |
| `BRIDGE_ACK` 0x83 | 4 bytes | After each ADMIN, ARM or STOP: `type, seq, result, state` |
| `LOG` 0x84 | text | Bridge events worth a human reading |
| `PONG` 0x85 | 16 bytes | Reply to PING: protocol version, firmware version, joint count, node per slot, inverted mask |

**STATE** layout:

| Bytes | Field |
| --- | --- |
| 0–3 | Bridge uptime, ms |
| 4 | Bridge state: 0 BOOT, 1 STOPPED, 2 RUNNING |
| 5–6 | Latched stop reasons (below) |
| 7 | Inputs: bit 0 e-stop reads "stop", 1 battery low, 2 IMU fresh, 3 battery fields fresh, 4 battery guard off (bench firmware) |
| 8, 9 | CAN transmit and receive error counters |
| 10 | Bus-off count since boot |
| 11 | CAN frames lost since boot (RX overruns, TX queue full) |
| 12–13 | Fresh mask: bit i = slot i answered in the last cycle |
| 14–23 | Age per slot in cycles since its last STATE reply (255 = none for over a second) |
| 24–103 | Ten 8-byte STATE payloads ([`can_protocol.md`](can_protocol.md#command-and-state)), the latest from each slot |
| 104–115 | Gyro x, y, z, rad/s (float32) |
| 116–127 | Accelerometer x, y, z, m/s² (float32) |
| 128–129 | Average cell, mV: pack voltage / 12 (0 = unknown) |
| 130–131 | Pack voltage, 10 mV (0 = unknown) |

Gyro and accel are zero whenever bit 2 is clear, meaning the IMU is missing or its last sample is over 20 ms old. Each sample is read just after a STATE goes out, so it is one cycle (about 5 ms) old when sent. The axes are the robot model's base link.

There's no BMS on the robot. The battery fields come from the pack voltage the motor boards measure (their INFO page 2): the median across boards that reported in the last 2 s. They're zero while bit 3 is clear. The bridge can't see single cells, so the cell field is the pack average.

A STATE packet reports the replies that arrived during the previous 5 ms cycle, so joint data is at most one cycle old when it leaves the bridge.

**BRIDGE_ACK** results: 0 OK, 1 bad length, 2 bad arguments (function not allowed, bad node, DLC over 8, bad key), 3 needs RUNNING, 4 e-stop active, 5 no recent TARGETS, 6 ADMIN queue full, 7 CAN bus-off, 8 battery cut-off.

## Bridge states

```text
BOOT ──► STOPPED ◄──────────── e-stop, Pi timeout, STOP, bus-off, battery
            │   ▲
        ARM │   │ any stop reason
            ▼   │
          RUNNING
```

**RUNNING:** every 5 ms the bridge sends each masked slot its COMMAND, then up to two queued ADMIN frames. Every 50 ms it also sends one QUERY for page 2 to the next board in turn, so each board's pack voltage is at most about 500 ms old. It forwards every reply. If no TARGETS packet arrives for 50 ms, it latches STOPPED.

**STOPPED** is latched, and it does three things at once:

1. It broadcasts DISABLE (CAN ID 0x010) immediately, then again every 50 ms. Every board goes to DAMPING.
2. It sends **no COMMANDs**, so a board that somehow missed every DISABLE still times out into DAMPING on its own within 50 ms.
3. It broadcasts QUERY for INFO page 2 (telemetry) every 50 ms, so the Pi still sees each board's state, fault and temperatures as REPLYs.

ADMIN DISABLE, ZERO, CLEAR, CONFIG and QUERY still work while stopped. Joint positions don't, because they only come back in answer to a COMMAND.

Stop reasons, latched until a successful ARM:

| Bit | Reason |
| --- | --- |
| 0 | Boot (every power-up starts stopped) |
| 1 | E-stop pressed, or its wire broken |
| 2 | No TARGETS for 50 ms while RUNNING (Pi crashed, USB unplugged) |
| 3 | STOP packet from the Pi |
| 4 | CAN bus-off |
| 5 | Battery cut-off: average cell below 3.3 V for 3 s (see below). ARM is refused until the bridge reboots |
| 6 | The last reset was a crash (panic or watchdog), for information |

### Battery guard

With no BMS on the robot, the bridge watches the pack voltage itself:
- below 3.5 V per cell (42.0 V) for 2 s, it sets input bit 1 (battery low). The Pi should sit the robot down.
- below 3.3 V per cell (39.6 V) for 3 s, it latches STOPPED with reason 5 and refuses ARM.

Both latch until the bridge reboots, so a pack that recovers a little at rest can't stand the robot back up. The hold times ride out the voltage sag of walking current peaks. ARM is also refused while the pack already reads below the cut-off, so rebooting on a flat pack doesn't buy 3 s of standing.

The guard can only act on readings it gets. If no board has reported VBUS for 2 s, bit 3 clears and nothing can trip. The Pi should treat bit 3 clear while RUNNING as unsafe and sit down.

The `esp32c3_bench` firmware build turns the guard off for bench supplies (36 V is only 3.0 V per cell). It still reports the voltage. It sets input bit 4 in every STATE and announces itself in a LOG at every boot, so the Pi can refuse to walk on it.

If the bridge itself dies, COMMANDs stop and every board drops into DAMPING after 50 ms. That's the motor boards' own safety layer, and it needs nothing from the bridge.

## Startup from the Pi

1. Open the port and send PING. Check the protocol version and the joint map in PONG.
2. Send ADMIN QUERY page 0 to node 0 (broadcast). Check that every node answers with the right variant.
3. Put the robot in its known pose and send ADMIN ZERO to each node with that pose's angle.
4. Start streaming TARGETS with Kp = Kd = 0 and no torque, all slots masked. Wait for ARM to be accepted.
5. Now the boards answer every COMMAND, so STATE carries real positions. Set each target to the current position with the gains you want, then send ADMIN ENABLE to each node.
6. Keep streaming. STOP, or simply stopping the stream, brings everything down into DAMPING.

`python -m zabka_bridge` in [`software/bridge/`](../software/bridge/) does each of these steps from the command line.
