# Firmware

Embedded code for the robot's custom motor controller and ESP32 (connecting to the IMU and CAN bus).

| Folder | What |
| --- | --- |
| [`motor_controller/`](motor_controller/) | STSPIN32G4 FOC firmware for the motor boards |
| [`esp32_bridge/`](esp32_bridge/) | ESP32-C3 CAN bridge between the Pi and the motor boards |
| [`common/`](common/) | Headers both compile: the CAN protocol, the Pi ↔ bridge protocol, and their test vectors |

See [`docs/system_architecture.md`](../docs/system_architecture.md) for how these fit together, [`docs/can_protocol.md`](../docs/can_protocol.md) for the bus format and [`docs/bridge_protocol.md`](../docs/bridge_protocol.md) for the Pi link.
