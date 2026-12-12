# ESP32-C3 CAN bridge firmware

Sits between the Raspberry Pi and the 10 motor boards. The Pi sends joint targets over USB at 50 Hz. Every 5 ms the bridge sends each board a COMMAND, collects the STATE replies and sends one STATE packet back up to the Pi. It also owns the e-stop and the Pi watchdog, so it can stop the robot without the Pi.

- The Pi link is in [`docs/bridge_protocol.md`](../../docs/bridge_protocol.md), defined in [`../common/include/zabka/bridge_protocol.h`](../common/include/zabka/bridge_protocol.h).
- The CAN bus is in [`docs/can_protocol.md`](../../docs/can_protocol.md), defined in [`../common/include/zabka/can_protocol.h`](../common/include/zabka/can_protocol.h), the same header the motor boards compile.
- The Pi side is [`software/bridge/`](../../software/bridge/): a Python client and a bench CLI.

Status: the CAN cycle, the Pi link, the watchdog and the e-stop are written and host-tested, but have **not run on hardware yet**. The IMU (LSM6DSV) and the BMS (JBD) come next; their STATE fields read zero until then.

## Building and flashing

ESP-IDF 5.5 through PlatformIO (`espressif32@6.13.0`), no Arduino.

```sh
cd firmware/esp32_bridge
pio run                  # build
pio run -t upload        # flash over the C3's USB port
pio test -e native       # host unit tests (Unity, ASan/UBSan); no board needed
pio run -t menuconfig    # browse the IDF config
```

The first `pio run` downloads the IDF and the RISC-V toolchain, which takes a few minutes.

The IDF config comes from `sdkconfig.defaults`. PlatformIO writes the full config to `sdkconfig.esp32c3`, which is git-ignored. To change a setting, put it in `sdkconfig.defaults`, then delete `sdkconfig.esp32c3` so it's regenerated.

If an upload can't find the chip (for example, the firmware has crashed in a loop), hold BOOT (GPIO 9), tap RESET, release BOOT and upload again.

**Don't use `pio device monitor` on the USB port.** It carries the binary Pi link, so you'd only see garbage. To watch the packets, use `python -m zabka_bridge monitor`. The text log (ESP_LOG, panic dumps) goes to UART0 on GPIO 21 (TX) and GPIO 20 (RX) at 115200 baud. Read it with any 3.3 V USB-UART adapter.

## Wiring

| C3 pin | To | Notes |
| --- | --- | --- |
| GPIO 5 | SN65HVD230 CTX | TWAI TX |
| GPIO 4 | SN65HVD230 CRX | TWAI RX |
| 3V3, GND | SN65HVD230 3V3, GND | |
| GPIO 3 | E-stop NC contact, other side to GND | Internal pull-up: button out = low = run. Pressed or wire broken = high = stop |
| GPIO 8 | On-board LED | Output only after boot (strapping pin) |
| GPIO 21 / 20 | USB-UART adapter RX / TX | Log console, optional |
| USB-C | Pi | Power, Pi link and flashing |
| GPIO 6 / 7, GPIO 1 / 0 | Reserved for the IMU (I²C) and BMS (UART) | Not used yet |

Desolder the 120 Ω terminator on the Waveshare SN65HVD230 board. The bridge sits mid-bus, and the two ankle boards terminate it (see [`docs/can_protocol.md`](../../docs/can_protocol.md#wiring)).

The C3's internal pull-up is weak, about 45 kΩ. If the e-stop lead is long or runs next to motor wires, add a 4.7–10 kΩ pull-up from GPIO 3 to 3V3. Noise can only make the bridge stop, never run, but spurious stops are annoying.

## How it runs

```text
esp_timer, 5 ms ──► cycle task (prio 20)
                      sample e-stop, CAN counters
                      br_tick(): watchdog, last cycle's replies, frames to send
                      twai_transmit() x up to 12, no wait
                      STATE packet ──► USB, no wait
                      LED, feed the task watchdog
TWAI RX queue ────► can_rx task (prio 19) ── br_on_can_rx() ── ACK/INFO ──► USB as REPLY
TWAI alerts ──────► can_err task (prio 18) ── bus-off: latch STOPPED, recover
USB RX ───────────► pi_rx task (prio 10) ─── br_on_packet() ── PONG/BRIDGE_ACK ──► USB
```

All the decisions are in [`core/`](core/): `bridge.c` (states, watchdog, cycle, ADMIN queue) and `joint_map.c` (slot → node, signs). That code has no IDF in it, so the host tests in [`test/`](test/) run it directly. [`src/`](src/) is the thin IDF layer: drivers, tasks and the one mutex that guards the `bridge_t`.

Nothing in the cycle task blocks. A full TWAI TX queue or a USB buffer the Pi isn't reading drops the frame and counts it, rather than delaying the next cycle.

## States and stopping

The bridge boots STOPPED. While STOPPED it:
- broadcasts DISABLE (0x010) at once, then every 50 ms
- sends **no COMMANDs**
- broadcasts QUERY page 2 every 50 ms, so the Pi still sees each board's state and faults

Only ARM from the Pi gets it RUNNING, and ARM is only accepted when all of these hold:
- the e-stop has read "run" for 20 ms
- CAN isn't bus-off
- a TARGETS packet arrived in the last 50 ms

Any one of these latches STOPPED again: the e-stop (one 5 ms sample is enough), 50 ms without TARGETS, a STOP packet, or CAN bus-off. Queued ENABLE and CALIBRATE frames are thrown away while STOPPED, so nothing queued before a stop can re-arm a board.

If the bridge itself hangs, COMMANDs stop and every board drops into DAMPING 50 ms later on its own. The task watchdog reboots the bridge after 1 s, and it comes back STOPPED with the "crash" reason set.

Full rules: [`docs/bridge_protocol.md`](../../docs/bridge_protocol.md#bridge-states).

## Status LED (GPIO 8)

| Pattern | Meaning |
| --- | --- |
| On | RUNNING |
| 4 Hz | STOPPED, e-stop pressed (or wire broken) |
| Short flash every second | STOPPED, e-stop released, waiting for ARM |
| Off | Not booted, or crashed |

## Joint map

[`core/src/joint_map.c`](core/src/joint_map.c) maps each policy slot (0–9) to a CAN node ID, with a sign per slot. For now it's a placeholder: slot i = node i + 1, nothing inverted. At bring-up:

1. Configure each board with the node ID of its slot ([motor README](../motor_controller/README.md#setting-up-a-new-board)).
2. Move each joint by hand in its model-positive direction (from the URDF) and watch its position in `python -m zabka_bridge monitor`. If it goes negative, set `inverted = true` for that slot.
3. Rebuild and flash. PONG reports the map, and `python -m zabka_bridge ping` prints it, so the Pi side can check it matches the model.

The bridge flips signs on the packed integer codes, so an inverted joint costs nothing and loses no precision.

## To check on the first board

These are assumptions made without hardware:

- **LED polarity.** `LED_ACTIVE_LOW` in `src/app.h` assumes the SuperMini LED is lit when GPIO 8 is low. If the patterns look inverted, flip it.
- **Cycle jitter.** Toggle a spare GPIO in the cycle task and check the 5 ms period on a scope. Expect well under 100 µs of jitter.
- **No dropped STATE replies with 10 boards.** Watch the "lost" counter and the per-slot age in `monitor`. Ages should stay at 0.
- **USB resets.** Opening the port must not reset the C3. The C3's USB-Serial-JTAG resets the chip on certain DTR/RTS patterns (that's how esptool gets in), so the Python client sets DTR and RTS both deasserted before it opens the port. Check that the uptime in STATE doesn't restart every time the Pi connects.
- **E-stop latency.** Scope the e-stop pin against CAN TX. DISABLE should go out within one cycle, 5 ms.
