# Bridge client (Pi side)

Python client and bench CLI for the ESP32-C3 CAN bridge. It speaks the serial protocol in [`docs/bridge_protocol.md`](../../docs/bridge_protocol.md). `zabka_bridge/protocol.py` is a port of [`bridge_protocol.h`](../../firmware/common/include/zabka/bridge_protocol.h) and of the packing in [`can_protocol.h`](../../firmware/common/include/zabka/can_protocol.h). It does the packing in float32 step by step, the way the C does, so a target packs to exactly the same CAN bytes on the Pi as on the boards.

Only dependency: `pyserial`.

```sh
cd software/bridge
python3 -m venv .venv && .venv/bin/pip install -e '.[test]'
.venv/bin/pytest                          # protocol + client tests, no hardware
.venv/bin/python -m zabka_bridge -h
```

The tests check against the same golden bytes as the firmware's C tests ([`bridge_vectors.h`](../../firmware/common/test_vectors/bridge_vectors.h)). If you change either side of the protocol, regenerate the vectors and both test suites must still pass.

## Bench CLI

The port defaults to `$ZABKA_BRIDGE_PORT`, or else the first `/dev/ttyACM*` (Pi) or `/dev/cu.usbmodem*` (Mac).

| Command | What it does |
| --- | --- |
| `ping` | Firmware and protocol version, joint map, bridge state, stop reasons |
| `monitor` | Live bridge status, IMU, battery (pack and average cell voltage, low/cut-off), and every slot's position, velocity, current, temperature, state and fault. Page-2 telemetry replies are folded into one `vbus:` line per board (`--replies` prints each one). Other ACK/INFO/LOG lines as they arrive |
| `scan` | Broadcast QUERY page 0: every board's ID, variant, gear, flags |
| `query NODE PAGE` | One INFO page (0 identity, 1 calibration, 2 telemetry, 3 fault), node 0 for all |
| `config --node N --variant 170\|240 [--gear 20] [--ntc]` | Set up a new board. **Only one board on the bus** |
| `calibrate NODE` | Arms the bridge (no COMMANDs), runs CALIBRATE, prints INFO page 1, stops |
| `zero NODES [ANGLE]` | ZERO at power-up in the known pose (angle in rad, model frame) |
| `disable NODES`, `clear NODES` | DISABLE or CLEAR (node 0 = every board) |
| `stop` | Latch the bridge STOPPED |
| `hold SLOTS [--kp 5] [--kd 0.2] [--seconds S]` | Bench test: ARM, read positions, hold those slots there with a gentle PD, then STOP |

Bringing up one board from scratch looks like this:

```sh
python -m zabka_bridge scan                          # it answers as node 15
python -m zabka_bridge config --node 1 --variant 170
python -m zabka_bridge calibrate 1                   # joint free to move ~10 deg
python -m zabka_bridge zero 1                        # every power-up
python -m zabka_bridge hold 0 --kp 2 --kd 0.1        # slot 0 = node 1 in the default map
```

Every command that arms the bridge streams TARGETS itself and sends STOP on the way out, Ctrl-C included. If the process dies instead, the bridge's 50 ms watchdog stops the robot anyway.

## In code

```python
from zabka_bridge import Bridge, Command

with Bridge.open("/dev/ttyACM0") as br:
    print(br.ping())
    with br.stream([Command()] * 10) as targets:   # 50 Hz, zero gains
        br.arm()
        st = br.wait_state()
        targets.set([Command(p_des=j.position, kp=5, kd=0.2) for j in st.joints])
        ...                                          # ADMIN ENABLE per node, then run
    # leaving the block stops TARGETS: the bridge drops to STOPPED within 50 ms
```

`wait_state()` returns each 5 ms STATE packet, with all 10 joints in the robot model's frame plus the bridge's stop reasons and CAN health. The policy loop belongs on top of this. It isn't here yet.
