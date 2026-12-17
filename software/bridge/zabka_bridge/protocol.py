"""Pi <-> bridge serial protocol and the CAN payload codec.

A straight port of two C headers, kept in step by hand and checked against the
same golden bytes (firmware/common/test_vectors/bridge_vectors.h):

- firmware/common/include/zabka/bridge_protocol.h  framing, packet layouts
- firmware/common/include/zabka/can_protocol.h     Mini Cheetah packing, ACK/INFO

The CAN packing reproduces the C code's float32 arithmetic step by step, so a
value packs to exactly the same code on the Pi as on the boards.

docs/bridge_protocol.md explains the protocol in prose.
"""

from __future__ import annotations

import struct
from dataclasses import dataclass, field
from typing import Iterable

# --------------------------------------------------------------------------
# bridge_protocol.h: sizes, types, enums
# --------------------------------------------------------------------------

PROTOCOL_VERSION = 1
JOINTS = 10
MAX_PAYLOAD = 160
PI_TIMEOUT_MS = 50
CYCLE_MS = 5

PKT_PING = 0x01
PKT_TARGETS = 0x02
PKT_ADMIN = 0x03
PKT_ARM = 0x04
PKT_STOP = 0x05
PKT_STATE = 0x81
PKT_REPLY = 0x82
PKT_BRIDGE_ACK = 0x83
PKT_LOG = 0x84
PKT_PONG = 0x85

ARM_KEY = 0xA5

STATE_BOOT, STATE_STOPPED, STATE_RUNNING = 0, 1, 2
BRIDGE_STATE_NAMES = {0: "BOOT", 1: "STOPPED", 2: "RUNNING"}

STOP_BATTERY = 0x0020  # average cell below the cut-off (from motor-board VBUS); latched until reboot

STOP_REASONS = {
    0x0001: "boot",
    0x0002: "e-stop",
    0x0004: "Pi timeout",
    0x0008: "STOP packet",
    0x0010: "CAN bus-off",
    0x0020: "battery",
    0x0040: "crash",
}

IN_ESTOP = 0x01
IN_BATTERY_LOW = 0x02  # average cell below the warning level: sit down (latched until reboot)
IN_IMU_OK = 0x04
IN_BATTERY_OK = 0x08  # battery fields are fresh: pack voltage from the motor boards' VBUS
IN_GUARD_OFF = 0x10  # bench firmware: the battery guard is off; never walk on the battery

RESULT_NAMES = {
    0: "OK",
    1: "bad length",
    2: "bad arguments",
    3: "needs RUNNING",
    4: "e-stop active",
    5: "no recent TARGETS",
    6: "ADMIN queue full",
    7: "CAN bus-off",
    8: "battery cut-off",
}

TARGETS_LEN = 2 + JOINTS * 8
ADMIN_LEN = 11
STATE_LEN = 132
REPLY_LEN = 11
BRIDGE_ACK_LEN = 4
PONG_LEN = 16

# --------------------------------------------------------------------------
# can_protocol.h: IDs, ranges, enums
# --------------------------------------------------------------------------

NODE_BROADCAST = 0
NODE_MIN = 1
NODE_MAX = 14
NODE_SETUP = 15

FN_DISABLE = 0x01
FN_ENABLE = 0x02
FN_ZERO = 0x03
FN_CLEAR = 0x04
FN_COMMAND = 0x05
FN_CALIBRATE = 0x06
FN_CONFIG = 0x07
FN_QUERY = 0x08
FN_STATE = 0x10
FN_INFO = 0x11
FN_ACK = 0x12

FN_NAMES = {
    FN_DISABLE: "DISABLE",
    FN_ENABLE: "ENABLE",
    FN_ZERO: "ZERO",
    FN_CLEAR: "CLEAR",
    FN_COMMAND: "COMMAND",
    FN_CALIBRATE: "CALIBRATE",
    FN_CONFIG: "CONFIG",
    FN_QUERY: "QUERY",
    FN_STATE: "STATE",
    FN_INFO: "INFO",
    FN_ACK: "ACK",
}

CONFIG_KEY = 0xC5
CALIBRATE_KEY = 0xCA

P_MIN, P_MAX = -12.5, 12.5
V_MIN, V_MAX = -65.0, 65.0
KP_MIN, KP_MAX = 0.0, 500.0
KD_MIN, KD_MAX = 0.0, 5.0
T_MIN, T_MAX = -18.0, 18.0
I_MIN, I_MAX = -40.0, 40.0

BOARD_STATE_NAMES = {0: "BOOT", 1: "IDLE", 2: "ARMED", 3: "DAMPING", 4: "FAULT", 5: "CALIBRATING"}
BOARD_FLAGS = {0x1: "configured", 0x2: "calibrated", 0x4: "zeroed", 0x8: "derating"}

ACK_NAMES = {
    0: "OK",
    1: "wrong state",
    2: "bad arguments",
    3: "not configured",
    4: "not calibrated",
    5: "not zeroed",
    6: "fault latched",
    7: "flash write failed",
    8: "gate driver not ready",
    9: "sensor offsets invalid",
    10: "VBUS out of range",
}

FAULT_NAMES = {
    0: "none",
    1: "phase overcurrent",
    2: "VBUS over 58 V",
    3: "VBUS under 30 V",
    4: "FET over 100 C",
    5: "motor over 100 C",
    6: "I2t",
    7: "encoder",
    8: "current sense",
    9: "gate driver nFAULT",
    10: "gate driver STATUS",
    11: "gate driver I2C",
    12: "thermistor open/short",
    13: "watchdog reset",
    14: "HardFault",
    15: "system",
    16: "control ISR overrun",
    17: "internal consistency",
}

VARIANT_NAMES = {0: "170KV", 1: "240KV"}

PAGE_IDENTITY, PAGE_CALIB, PAGE_TELEMETRY, PAGE_FAULT = 0, 1, 2, 3


def can_id(fn: int, node: int) -> int:
    return ((fn & 0x7F) << 4) | (node & 0x0F)


def id_fn(ident: int) -> int:
    return (ident >> 4) & 0x7F


def id_node(ident: int) -> int:
    return ident & 0x0F


# --------------------------------------------------------------------------
# float32 arithmetic, as the C code does it
# --------------------------------------------------------------------------

_F32 = struct.Struct("<f")


def f32(x: float) -> float:
    """Round to the nearest float32 (each C float operation does this)."""
    return _F32.unpack(_F32.pack(x))[0]


def float_to_uint(x: float, lo: float, hi: float, bits: int) -> int:
    """zc_float_to_uint(): clamp, map onto 0..2^bits-1, round. NaN packs as 0.0."""
    max_code = f32(float((1 << bits) - 1))
    x = f32(x)
    if x != x:
        x = 0.0
    if x < lo:
        x = lo
    if x > hi:
        x = hi
    span = f32(hi - lo)
    return int(f32(f32(f32(f32(x - lo) * max_code) / span) + 0.5))


def uint_to_float(u: int, lo: float, hi: float, bits: int) -> float:
    """zc_uint_to_float()."""
    max_code = f32(float((1 << bits) - 1))
    span = f32(hi - lo)
    return f32(f32(f32(f32(float(u)) * span) / max_code) + lo)


# --------------------------------------------------------------------------
# CAN payloads (can_protocol.h)
# --------------------------------------------------------------------------


@dataclass
class Command:
    """MIT impedance command, joint side: torque = kp*(p_des-p) + kd*(v_des-v) + t_ff."""

    p_des: float = 0.0
    v_des: float = 0.0
    kp: float = 0.0
    kd: float = 0.0
    t_ff: float = 0.0

    def pack(self) -> bytes:
        p = float_to_uint(self.p_des, P_MIN, P_MAX, 16)
        v = float_to_uint(self.v_des, V_MIN, V_MAX, 12)
        kp = float_to_uint(self.kp, KP_MIN, KP_MAX, 12)
        kd = float_to_uint(self.kd, KD_MIN, KD_MAX, 12)
        t = float_to_uint(self.t_ff, T_MIN, T_MAX, 12)
        return bytes(
            [
                p >> 8,
                p & 0xFF,
                v >> 4,
                ((v & 0xF) << 4) | (kp >> 8),
                kp & 0xFF,
                kd >> 4,
                ((kd & 0xF) << 4) | (t >> 8),
                t & 0xFF,
            ]
        )

    @classmethod
    def unpack(cls, d: bytes) -> "Command":
        p = (d[0] << 8) | d[1]
        v = (d[2] << 4) | (d[3] >> 4)
        kp = ((d[3] & 0xF) << 8) | d[4]
        kd = (d[5] << 4) | (d[6] >> 4)
        t = ((d[6] & 0xF) << 8) | d[7]
        return cls(
            uint_to_float(p, P_MIN, P_MAX, 16),
            uint_to_float(v, V_MIN, V_MAX, 12),
            uint_to_float(kp, KP_MIN, KP_MAX, 12),
            uint_to_float(kd, KD_MIN, KD_MAX, 12),
            uint_to_float(t, T_MIN, T_MAX, 12),
        )


def pack_temp(t_c: float) -> int:
    x = f32(f32(t_c) + 40.5)
    if not x >= 0.0:
        x = 0.0
    if x > 255.0:
        x = 255.0
    return int(x)


@dataclass
class JointState:
    """A board's STATE reply. Position/velocity joint side; current = motor q-axis A."""

    position: float = 0.0
    velocity: float = 0.0
    current: float = 0.0
    fault: int = 0
    temperature_c: float = -40.0
    state: int = 0
    flags: int = 0

    def pack(self) -> bytes:
        p = float_to_uint(self.position, P_MIN, P_MAX, 16)
        v = float_to_uint(self.velocity, V_MIN, V_MAX, 12)
        i = float_to_uint(self.current, I_MIN, I_MAX, 12)
        return bytes(
            [
                p >> 8,
                p & 0xFF,
                v >> 4,
                ((v & 0xF) << 4) | (i >> 8),
                i & 0xFF,
                self.fault & 0xFF,
                pack_temp(self.temperature_c),
                ((self.flags & 0xF) << 4) | (self.state & 0xF),
            ]
        )

    @classmethod
    def unpack(cls, d: bytes) -> "JointState":
        p = (d[0] << 8) | d[1]
        v = (d[2] << 4) | (d[3] >> 4)
        i = ((d[3] & 0xF) << 8) | d[4]
        return cls(
            uint_to_float(p, P_MIN, P_MAX, 16),
            uint_to_float(v, V_MIN, V_MAX, 12),
            uint_to_float(i, I_MIN, I_MAX, 12),
            d[5],
            float(d[6]) - 40.0,
            d[7] & 0xF,
            d[7] >> 4,
        )

    @property
    def state_name(self) -> str:
        return BOARD_STATE_NAMES.get(self.state, f"?{self.state}")

    @property
    def flag_names(self) -> list[str]:
        return [n for b, n in BOARD_FLAGS.items() if self.flags & b]


def pack_config(node_id: int, variant: int, gear_x100: int = 2000, motor_ntc: bool = False) -> bytes:
    """CONFIG payload (can_protocol.h). Validated by the board too."""
    if not NODE_MIN <= node_id <= NODE_MAX:
        raise ValueError(f"node ID must be {NODE_MIN}..{NODE_MAX}")
    if variant not in VARIANT_NAMES:
        raise ValueError("variant must be 0 (170KV) or 1 (240KV)")
    if not 100 <= gear_x100 <= 10000:
        raise ValueError("gear ratio x 100 must be 100..10000")
    return bytes([node_id, variant]) + struct.pack("<H", gear_x100) + bytes([1 if motor_ntc else 0, 0, 0, CONFIG_KEY])


def describe_can(ident: int, data: bytes) -> str:
    """One-line human description of an ACK or INFO frame."""
    fn, node = id_fn(ident), id_node(ident)
    if fn == FN_ACK and len(data) >= 4:
        what = FN_NAMES.get(data[0], f"fn 0x{data[0]:02x}")
        res = ACK_NAMES.get(data[1], f"?{data[1]}")
        st = BOARD_STATE_NAMES.get(data[2], f"?{data[2]}")
        fault = FAULT_NAMES.get(data[3], f"?{data[3]}")
        return f"node {node} ACK {what}: {res} (state {st}, fault {fault})"
    if fn == FN_INFO and len(data) >= 8:
        page = data[0]
        if page == PAGE_IDENTITY:
            gear = struct.unpack_from("<H", data, 3)[0] / 100
            flags = [n for b, n in BOARD_FLAGS.items() if data[6] & b]
            return (
                f"node {node} identity: id {data[1]}, {VARIANT_NAMES.get(data[2], '?')}, gear {gear:g}:1, "
                f"motor NTC {'yes' if data[5] & 1 else 'no'}, {','.join(flags) or 'no flags'}, "
                f"fw {data[7] >> 4}.{data[7] & 0xF}"
            )
        if page == PAGE_CALIB:
            r = struct.unpack_from("<H", data, 3)[0] / 10
            l_uh = struct.unpack_from("<H", data, 5)[0] / 10
            direction = struct.unpack_from("<b", data, 2)[0]
            return f"node {node} calibration: {data[1]} pole pairs, dir {direction:+d}, R {r:.1f} mOhm, L {l_uh:.1f} uH, result {data[7]}"
        if page == PAGE_TELEMETRY:
            vbus = struct.unpack_from("<H", data, 1)[0] / 100
            motor = "none" if data[4] == 0xFF else f"{data[4] - 40} C"
            return (
                f"node {node} telemetry: VBUS {vbus:.2f} V, FET {data[3] - 40} C, motor {motor}, "
                f"I2t {data[5]} %, {BOARD_STATE_NAMES.get(data[6], '?')}, fault {FAULT_NAMES.get(data[7], data[7])}"
            )
        if page == PAGE_FAULT:
            return (
                f"node {node} fault page: fault {FAULT_NAMES.get(data[1], data[1])}, driver STATUS 0x{data[2]:02x}, "
                f"reset cause 0x{data[3]:02x}, ISR load {data[4]} %, encoder errors {data[5] / 10:.1f} %, DIAAGC 0x{data[6]:x}"
            )
    return f"id 0x{ident:03x} " + data.hex(" ")


# --------------------------------------------------------------------------
# CRC and COBS
# --------------------------------------------------------------------------


def crc16(data: bytes) -> int:
    """CRC-16/CCITT-FALSE. crc16(b"123456789") == 0x29B1."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def cobs_encode(data: bytes) -> bytes:
    out = bytearray([0])
    code_at = 0
    code = 1
    for byte in data:
        if byte == 0:
            out[code_at] = code
            code_at = len(out)
            out.append(0)
            code = 1
        else:
            out.append(byte)
            code += 1
            if code == 0xFF:
                out[code_at] = code
                code_at = len(out)
                out.append(0)
                code = 1
    out[code_at] = code
    return bytes(out)


def cobs_decode(block: bytes) -> bytes | None:
    """Decode one block (no delimiters). None if malformed or empty."""
    out = bytearray()
    i = 0
    n = len(block)
    if n == 0:
        return None
    while i < n:
        code = block[i]
        i += 1
        if code == 0:
            return None
        end = i + code - 1
        if end > n or 0 in block[i:end]:
            return None
        out += block[i:end]
        i = end
        if code != 0xFF and i < n:
            out.append(0)
    return bytes(out)


def encode_frame(ptype: int, seq: int, payload: bytes = b"") -> bytes:
    """0x00 | COBS(type, seq, payload, crc16 LE) | 0x00"""
    if len(payload) > MAX_PAYLOAD:
        raise ValueError("payload too long")
    raw = bytes([ptype & 0xFF, seq & 0xFF]) + bytes(payload)
    raw += struct.pack("<H", crc16(raw))
    return b"\x00" + cobs_encode(raw) + b"\x00"


@dataclass
class Packet:
    type: int
    seq: int
    payload: bytes


def decode_block(block: bytes) -> Packet | None:
    raw = cobs_decode(block)
    if raw is None or len(raw) < 4:
        return None
    if crc16(raw[:-2]) != struct.unpack_from("<H", raw, len(raw) - 2)[0]:
        return None
    return Packet(raw[0], raw[1], raw[2:-2])


class FrameReader:
    """Streaming receiver: feed() whatever bytes arrive, get whole packets back."""

    MAX_BLOCK = 2 + MAX_PAYLOAD + 2 + 2

    def __init__(self) -> None:
        self._buf = bytearray()
        self._overflow = False
        self.bad_frames = 0

    def feed(self, data: bytes) -> list[Packet]:
        out: list[Packet] = []
        for byte in data:
            if byte != 0:
                if len(self._buf) < self.MAX_BLOCK:
                    self._buf.append(byte)
                else:
                    self._overflow = True
                continue
            if self._overflow:
                self.bad_frames += 1
            elif self._buf:
                p = decode_block(bytes(self._buf))
                if p is None:
                    self.bad_frames += 1
                else:
                    out.append(p)
            self._buf.clear()
            self._overflow = False
        return out


# --------------------------------------------------------------------------
# Packet payloads
# --------------------------------------------------------------------------


def pack_targets(commands: Iterable[Command | None]) -> bytes:
    """TARGETS payload. commands[i] is slot i; None leaves the slot unmasked."""
    cmds = list(commands)
    if len(cmds) != JOINTS:
        raise ValueError(f"need {JOINTS} slots")
    mask = 0
    body = bytearray()
    for i, c in enumerate(cmds):
        if c is None:
            body += bytes(8)
        else:
            mask |= 1 << i
            body += c.pack()
    return struct.pack("<H", mask) + bytes(body)


def pack_admin(fn: int, node: int, data: bytes = b"") -> bytes:
    if len(data) > 8:
        raise ValueError("CAN data is at most 8 bytes")
    return bytes([fn, node, len(data)]) + bytes(data) + bytes(8 - len(data))


@dataclass
class BridgeState:
    """A STATE packet.

    cell_mv is the AVERAGE cell (pack / cell count): the bridge only sees the
    pack voltage, as the motor boards measure it on VBUS. Both battery fields
    read 0 while the estimate is unknown; check battery_ok.
    """

    uptime_ms: int
    state: int
    reasons: int
    inputs: int
    tec: int
    rec: int
    bus_off_count: int
    lost: int
    fresh_mask: int
    age: list[int]
    joints: list[JointState]
    joints_raw: list[bytes]
    gyro: tuple[float, float, float]
    accel: tuple[float, float, float]
    cell_mv: int
    pack_v: float

    @classmethod
    def unpack(cls, p: bytes) -> "BridgeState":
        if len(p) != STATE_LEN:
            raise ValueError(f"STATE payload is {len(p)} bytes, expected {STATE_LEN}")
        raw = [bytes(p[24 + 8 * i : 32 + 8 * i]) for i in range(JOINTS)]
        return cls(
            uptime_ms=struct.unpack_from("<I", p, 0)[0],
            state=p[4],
            reasons=struct.unpack_from("<H", p, 5)[0],
            inputs=p[7],
            tec=p[8],
            rec=p[9],
            bus_off_count=p[10],
            lost=p[11],
            fresh_mask=struct.unpack_from("<H", p, 12)[0],
            age=list(p[14:24]),
            joints=[JointState.unpack(r) for r in raw],
            joints_raw=raw,
            gyro=struct.unpack_from("<3f", p, 104),
            accel=struct.unpack_from("<3f", p, 116),
            cell_mv=struct.unpack_from("<H", p, 128)[0],
            pack_v=struct.unpack_from("<H", p, 130)[0] / 100,
        )

    @property
    def state_name(self) -> str:
        return BRIDGE_STATE_NAMES.get(self.state, f"?{self.state}")

    @property
    def reason_names(self) -> list[str]:
        return [n for b, n in STOP_REASONS.items() if self.reasons & b]

    @property
    def estop(self) -> bool:
        return bool(self.inputs & IN_ESTOP)

    @property
    def imu_ok(self) -> bool:
        """True when gyro and accel hold a fresh sample. When False they are zeros, not data."""
        return bool(self.inputs & IN_IMU_OK)

    @property
    def battery_ok(self) -> bool:
        """True when cell_mv and pack_v are fresh. When False they are zeros, not data."""
        return bool(self.inputs & IN_BATTERY_OK)

    @property
    def battery_low(self) -> bool:
        """Average cell below the warning level: sit down. Latched until the bridge reboots."""
        return bool(self.inputs & IN_BATTERY_LOW)

    @property
    def guard_off(self) -> bool:
        """Bench firmware (esp32c3_bench): the battery guard never sets LOW or CUT-OFF."""
        return bool(self.inputs & IN_GUARD_OFF)

    @property
    def battery_cutoff(self) -> bool:
        """Average cell below the cut-off: the bridge is STOPPED and refuses ARM until it reboots."""
        return bool(self.reasons & STOP_BATTERY)


@dataclass
class Reply:
    can_id: int
    data: bytes

    @classmethod
    def unpack(cls, p: bytes) -> "Reply":
        if len(p) != REPLY_LEN:
            raise ValueError("bad REPLY length")
        ident = struct.unpack_from("<H", p, 0)[0]
        dlc = min(p[2], 8)
        return cls(ident, bytes(p[3 : 3 + dlc]))

    @property
    def fn(self) -> int:
        return id_fn(self.can_id)

    @property
    def node(self) -> int:
        return id_node(self.can_id)

    def __str__(self) -> str:
        return describe_can(self.can_id, self.data)


@dataclass
class BridgeAck:
    for_type: int
    for_seq: int
    result: int
    state: int

    @classmethod
    def unpack(cls, p: bytes) -> "BridgeAck":
        if len(p) != BRIDGE_ACK_LEN:
            raise ValueError("bad BRIDGE_ACK length")
        return cls(p[0], p[1], p[2], p[3])

    @property
    def ok(self) -> bool:
        return self.result == 0

    @property
    def result_name(self) -> str:
        return RESULT_NAMES.get(self.result, f"?{self.result}")


@dataclass
class Pong:
    protocol: int
    firmware: int
    joints: int
    nodes: list[int] = field(default_factory=list)
    inverted_mask: int = 0

    @classmethod
    def unpack(cls, p: bytes) -> "Pong":
        if len(p) != PONG_LEN:
            raise ValueError("bad PONG length")
        return cls(p[0], p[1], p[2], list(p[3:13]), struct.unpack_from("<H", p, 13)[0])

    @property
    def firmware_str(self) -> str:
        return f"{self.firmware >> 4}.{self.firmware & 0xF}"
