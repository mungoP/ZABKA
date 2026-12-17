# System architecture

How the electronics hang together. The CAN bus details are in [`can_protocol.md`](can_protocol.md), and parts and prices are in [`BOMs/`](BOMs/).

```mermaid
flowchart LR
    subgraph Compute
        PI["Raspberry Pi 4<br/>RL policy, 50 Hz"]
        ESP["ESP32-C3 CAN bridge<br/>200 Hz CAN cycle"]
        IMU["LSM6DSV IMU"]
        ESTOP["E-stop"]
    end
    subgraph Legs["CAN bus, classic CAN 1 Mbps"]
        L["Left leg<br/>5 motor boards"]
        R["Right leg<br/>5 motor boards"]
    end
    PI <-- "USB serial" --> ESP
    IMU -- "I²C" --> ESP
    ESTOP --> ESP
    ESP <-- "SN65HVD230" --> L
    ESP <-- "SN65HVD230" --> R
```

There are 10 joints, 5 per leg (3 hip, 1 knee, 1 ankle). Each one is a MAD 5008 BLDC through a 20:1 cycloidal gearbox, with one of our motor boards on the back.

The main idea is that only the motor boards have to be hard real-time. The Pi runs the walking policy at 50 Hz and doesn't close any loop itself, so Linux jitter doesn't matter. The ESP32 runs a fixed 200 Hz CAN cycle. Each motor board runs its own FOC current loop and a PD position loop at 20 kHz (MIT-style: every command carries a position, velocity, Kp, Kd and feed-forward torque). If the Pi hiccups, the joints just keep tracking their last target.

## ESP32-C3 bridge

Firmware is in [`firmware/esp32_bridge/`](../firmware/esp32_bridge/), and the Pi link is specified in [`bridge_protocol.md`](bridge_protocol.md). The CAN cycle, the Pi link, the watchdog, the e-stop, the IMU and the battery guard are written and host-tested, but have not run on hardware yet.

The obvious alternative is an MCP2515 CAN HAT on the Pi. It only has 2 receive buffers, though, and the 10 replies come back about 120 µs apart, faster than Linux can reliably service the interrupt. The ESP32-C3 has a CAN controller built in (TWAI), gives deterministic timing, and can stop the motors on its own if the Pi crashes. It connects through a Waveshare SN65HVD230 board, and one USB cable to the Pi carries power, serial and reflashing.

Every 5 ms it sends a COMMAND to each motor board and collects the replies, reads the IMU, checks the e-stop and the Pi watchdog, and sends one state packet up to the Pi. Every 50 ms it also asks one board for its bus voltage, which is how it watches the battery (see [Power](#power)). The serial link is the C3's own USB port (USB-Serial-JTAG), which runs at full-speed USB whatever baud rate is set. The 200 Hz state packet is about 28 kB/s, well within what it can carry.

Pins:

| Function | Pin | Notes |
| --- | --- | --- |
| TWAI TX / RX | GPIO 5 / 4 | SN65HVD230 CTX / CRX |
| I²C SDA / SCL | GPIO 6 / 7 | LSM6DSV |
| E-stop | GPIO 3 | NC contact to GND with internal pull-up, so a broken wire also reads as stopped |
| Status LED | GPIO 8 | The SuperMini's own LED, driven only after boot (GPIO 8 is a strapping pin) |
| Log console | GPIO 21 / 20 | UART0 TX / RX, 115200 baud. Keeps logs off the USB link |

Stay off GPIO 2, 8 and 9 (strapping), 18 and 19 (USB) and 12–17 (flash on most modules).

## Motor controller board

A 4-layer board, 58 mm round, built around the STSPIN32G4 (an STM32G431 with a three-phase gate driver and a buck converter in one package). Full details are in [`pcb/`](../pcb/).

```text
12S battery (36–50.4 V)
   │
   J2 XT30 ── VM ──┬── C17 220 µF bulk cap + D3 TVS (VM to PGND)
                   ├── 3 half-bridges (Q101–Q302) ── phase pads TP101 / TP201 / TP301 ── motor
                   └── U1 STSPIN32G4 ── buck (L1, D2) ── gate drive and 3.3 V logic

U1 ── SPI ──── U5 AS5047P encoder (reads a diametric magnet on the motor shaft)
U1 ── CAN ──── U2 TCAN3414 ── J4 / J5 (CAN in and out, daisy-chained board to board)
U1 ── ADC ──── current shunts (R108 / R208 / R308), board temp (TH1), motor temp (J3), bus voltage (R11 / R12)
J1 ── SWD programming
```

Connectors:

| | 1 | 2 | 3 | 4 | 5 |
| --- | --- | --- | --- | --- | --- |
| J2 power (XT30) | PGND (−) | VM (+) | | | |
| J4, J5 CAN (GH 4-pin) | CANL | CANH | GND | spare | |
| J1 SWD (GH 5-pin) | 3V3 | GND | SWDIO | SWCLK | NRST |
| J3 motor temp (GH 2-pin) | thermistor | GND | | | |

Firmware is in [`firmware/motor_controller/`](../firmware/motor_controller/).

## Power

The battery is two 6S 4000 mAh packs soldered in series to make 12S (36–50.4 V).

```text
 Pack A (−) ───────────────────────────── XT90-S (−) ── robot GND bus
 Pack A (+) ── series link ── Pack B (−)
 Pack B (+) ──── 30 A 58 V ATO fuse ──── XT90-S (+) ─┬─ L leg trunk (14 AWG) ── 5 × XT30 taps (16 AWG)
                                                     ├─ R leg trunk (14 AWG) ── 5 × XT30 taps (16 AWG)
                                                     └─ 3 A 58 V ATO fuse ── DROK buck ── USB-C ── Pi 4 ── USB ── ESP32

 Balance: Pack A and Pack B JST-XH leads, for the separate BMS when charging
```

The BMS isn't on the robot. It's a separate unit that charges and balances the packs through their balance leads. The current one is too bulky, so it may be swapped for a smaller one that fits the CAD. The motors never went through the BMS anyway. A 20 A BMS would trip on walking current peaks and drop the power mid-step. And if it opened while the motors were regenerating, there'd be nowhere for that energy to go, so the bus would shoot up toward the STSPIN32G4's 75 V limit.

That means over-discharge protection is up to us:

- Charge to about 80 % before a walking session, and stop well before the pack gets low.
- As a backstop, the ESP32 watches the pack voltage the motor boards measure. At 3.5 V per cell (average) the robot sits down, and at 3.3 V the motors are disabled ([details](bridge_protocol.md#battery-guard)). It only sees the pack average, so it can't catch one weak cell. Use matched packs and check the cell voltages on the BMS when charging.
- Each motor board's own 30 V undervoltage trip is the last line.

Other things worth knowing:

- Normal ATO car fuses are only rated for 32 V DC and won't reliably break a 50 V arc. Get the 58 V ones.
- The xiaoxiang app needs the chemistry set to Li-ion (4.2 V, cell overvoltage 4.20–4.25 V). The LiFePO4 preset stops charging at about 3.65 V per cell.
- The XT90-S anti-spark connector handles the inrush into ten 220 µF caps, and it's also the main power switch for now.
- The DROK buck takes up to 90 V, so regen spikes above 50.4 V don't bother it. It feeds the Pi's USB-C so the Pi's own input protection stays in the path.
- Use matched packs, and only charge with the robot idle.

## Safety

Three layers, from softest to hardest:

1. The e-stop button, a broken e-stop wire, or 50 ms without a TARGETS packet from the Pi all make the ESP32 broadcast DISABLE and stop sending COMMANDs. Every board goes into damping: current-controlled, legs sag rather than drop. This latches on the ESP32 until the Pi sends ARM with the e-stop released. The details are in [`bridge_protocol.md`](bridge_protocol.md#bridge-states).
2. If a motor board hears nothing on CAN for 50 ms, it goes into damping by itself. That covers a dead ESP32.
3. Anything a board measures going wrong (overcurrent, voltage, temperature, encoder, gate driver, watchdog) turns all six gates off and latches until a CLEAR or power cycle. The details are in [`can_protocol.md`](can_protocol.md#stopping).

After that, the XT90-S is the hard disconnect. We'd like to add a 48 V DC contactor in the main lead, driven off the e-stop's second contact.

## Later

If 200 Hz turns out not to be enough, there are two options. One is a second CAN bus on the spare Raspberry Pi Pico using [can2040](https://github.com/KevinOConnor/can2040), one leg per bus. The other is swapping the ESP32 for an STM32G4 and using CAN FD, which the motor boards' TCAN3414 already supports.

We originally planned a custom main board too (STM32G474, BMI088 IMU, two CAN transceivers). We dropped it once the ESP32 bridge turned out to do the same job off the shelf for a fraction of the cost and one less PCB to get wrong. If it ever comes back, swap the BMI088, which LCSC now lists as not recommended for new designs.
