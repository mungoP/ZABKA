"""protocol.py against known answers and the golden vectors the C tests also check
(firmware/common/test_vectors/bridge_vectors.h)."""

from __future__ import annotations

import math
import re
import struct
from pathlib import Path

import pytest

from zabka_bridge import protocol as zp

VECTORS_H = Path(__file__).resolve().parents[3] / "firmware/common/test_vectors/bridge_vectors.h"


def _load_vectors() -> dict[str, bytes]:
    out = {}
    for m in re.finditer(r'^#define ZBV_(\w+) "([0-9a-f]*)"$', VECTORS_H.read_text(), re.M):
        out[m.group(1)] = bytes.fromhex(m.group(2))
    return out


V = _load_vectors()

CAN_STATE = zp.JointState(-1.0, 4.0, -5.0, 0, 35.0, 2, 0x1 | 0x2 | 0x4)


def test_vectors_file_parsed():
    assert {"CAN_COMMAND", "CAN_STATE", "PING", "ARM", "TARGETS", "ADMIN_ZERO", "BRIDGE_ACK", "STATE", "COBS_300"} <= V.keys()


# ---- CRC and COBS -----------------------------------------------------------------------


def test_crc16_check_value():
    assert zp.crc16(b"123456789") == 0x29B1
    assert zp.crc16(b"") == 0xFFFF


@pytest.mark.parametrize(
    "raw, enc",
    [
        (b"\x00", b"\x01\x01"),
        (b"\x00\x00", b"\x01\x01\x01"),
        (b"\x00\x11\x00", b"\x01\x02\x11\x01"),
        (b"\x11\x22\x00\x33", b"\x03\x11\x22\x02\x33"),
        (b"\x11\x22\x33\x44", b"\x05\x11\x22\x33\x44"),
        (b"\x11\x00\x00\x00", b"\x02\x11\x01\x01\x01"),
    ],
)
def test_cobs_known_answers(raw, enc):
    assert zp.cobs_encode(raw) == enc
    assert zp.cobs_decode(enc) == raw


def test_cobs_long_run_matches_c():
    raw = bytes(1 + i % 255 for i in range(300))
    assert zp.cobs_encode(raw) == V["COBS_300"]
    assert zp.cobs_decode(V["COBS_300"]) == raw
    enc254 = zp.cobs_encode(raw[:254])
    assert len(enc254) == 256 and enc254[0] == 0xFF and enc254[-1] == 0x01
    assert zp.cobs_decode(enc254) == raw[:254]


@pytest.mark.parametrize("bad", [b"\x05\x11\x22", b"\x03\x11\x00", b"\x00\x11", b""])
def test_cobs_rejects_malformed(bad):
    assert zp.cobs_decode(bad) is None


# ---- CAN payloads -----------------------------------------------------------------------


def test_can_command_matches_c():
    assert zp.Command(0.5, -2.0, 40.0, 1.0, 3.0).pack() == V["CAN_COMMAND"]


def test_can_state_matches_c():
    assert CAN_STATE.pack() == V["CAN_STATE"]
    js = zp.JointState.unpack(V["CAN_STATE"])
    assert js.position == pytest.approx(-1.0, abs=2e-4)
    assert js.state_name == "ARMED"
    assert js.flag_names == ["configured", "calibrated", "zeroed"]


def test_packing_saturates_and_handles_nan():
    assert zp.float_to_uint(100.0, zp.P_MIN, zp.P_MAX, 16) == 0xFFFF
    assert zp.float_to_uint(-100.0, zp.P_MIN, zp.P_MAX, 16) == 0
    # NaN packs as the code nearest 0.0, like the C (zero torque, not a limit).
    assert zp.float_to_uint(math.nan, zp.T_MIN, zp.T_MAX, 12) == zp.float_to_uint(0.0, zp.T_MIN, zp.T_MAX, 12)


def test_command_round_trip_and_bit_layout():
    c = zp.Command(1.2345, -3.21, 37.5, 0.42, -4.4)
    back = zp.Command.unpack(c.pack())
    assert back.p_des == pytest.approx(c.p_des, abs=2e-4)
    assert back.v_des == pytest.approx(c.v_des, abs=0.02)
    assert back.kp == pytest.approx(c.kp, abs=0.07)
    assert back.kd == pytest.approx(c.kd, abs=7e-4)
    assert back.t_ff == pytest.approx(c.t_ff, abs=5e-3)
    assert zp.Command(zp.P_MAX, zp.V_MAX, zp.KP_MAX, zp.KD_MAX, zp.T_MAX).pack() == b"\xff" * 8
    assert zp.Command(zp.P_MIN, zp.V_MIN, zp.KP_MIN, zp.KD_MIN, zp.T_MIN).pack() == b"\x00" * 8


def test_config_payload():
    d = zp.pack_config(3, 1, 2000, True)
    assert d == bytes([3, 1, 0xD0, 0x07, 1, 0, 0, zp.CONFIG_KEY])
    with pytest.raises(ValueError):
        zp.pack_config(15, 0)
    with pytest.raises(ValueError):
        zp.pack_config(1, 2)


def test_ids():
    assert zp.can_id(zp.FN_DISABLE, 0) == 0x010
    assert zp.can_id(zp.FN_CONFIG, zp.NODE_SETUP) == 0x07F
    assert zp.id_fn(0x123) == zp.FN_ACK and zp.id_node(0x123) == 3


# ---- frames ------------------------------------------------------------------------------


def _decode_one(frame: bytes) -> zp.Packet:
    r = zp.FrameReader()
    pkts = r.feed(frame)
    assert len(pkts) == 1 and r.bad_frames == 0
    return pkts[0]


def test_ping_and_arm_frames_match_c():
    assert zp.encode_frame(zp.PKT_PING, 0) == V["PING"]
    assert zp.encode_frame(zp.PKT_ARM, 7, bytes([zp.ARM_KEY])) == V["ARM"]


def test_admin_frame_matches_c():
    payload = zp.pack_admin(zp.FN_ZERO, 3, struct.pack("<f", -0.25))
    assert zp.encode_frame(zp.PKT_ADMIN, 1, payload) == V["ADMIN_ZERO"]


def test_targets_frame_matches_c():
    # The C test computes 0.1f * (float)k in float32.
    cmds = [zp.Command(zp.f32(zp.f32(0.1) * k), 0.0, 20.0, 0.5, 0.0) for k in range(10)]
    payload = bytearray(zp.pack_targets(cmds))
    struct.pack_into("<H", payload, 0, 0x0203)  # the vector masks slots 0, 1 and 9 only
    assert zp.encode_frame(zp.PKT_TARGETS, 200, bytes(payload)) == V["TARGETS"]


def test_pack_targets_mask():
    cmds = [None] * 10
    cmds[2] = zp.Command(kp=1.0)
    cmds[9] = zp.Command()
    p = zp.pack_targets(cmds)
    assert len(p) == zp.TARGETS_LEN
    assert struct.unpack_from("<H", p)[0] == (1 << 2) | (1 << 9)
    assert p[2:10] == bytes(8)
    with pytest.raises(ValueError):
        zp.pack_targets([None] * 9)


def test_bridge_ack_frame_matches_c():
    p = _decode_one(V["BRIDGE_ACK"])
    assert (p.type, p.seq) == (zp.PKT_BRIDGE_ACK, 9)
    a = zp.BridgeAck.unpack(p.payload)
    assert (a.for_type, a.for_seq, a.result, a.state) == (zp.PKT_ARM, 7, 4, zp.STATE_STOPPED)
    assert not a.ok and a.result_name == "e-stop active"


def test_state_frame_matches_c():
    p = _decode_one(V["STATE"])
    assert (p.type, p.seq) == (zp.PKT_STATE, 42)
    st = zp.BridgeState.unpack(p.payload)
    assert st.uptime_ms == 123456
    assert st.state_name == "RUNNING"
    assert st.reason_names == ["boot", "e-stop"]
    assert st.inputs == zp.IN_IMU_OK and not st.estop
    assert st.imu_ok
    assert (st.tec, st.rec, st.bus_off_count, st.lost) == (1, 2, 3, 4)
    assert st.fresh_mask == 1
    assert st.age == [0] + [255] * 9
    assert st.joints_raw[0] == V["CAN_STATE"]
    assert st.joints[1].position == pytest.approx(zp.P_MIN)  # all-zero payload
    assert st.gyro == (0.5, -0.25, 1.0)
    assert st.accel[2] == pytest.approx(9.81, abs=1e-6)
    assert st.cell_mv == 3950 and st.pack_v == pytest.approx(47.40)
    assert not st.battery_ok and not st.battery_low and not st.battery_cutoff  # the vector sets IMU_OK only
    # And Python builds the identical frame from the same fields.
    assert zp.encode_frame(zp.PKT_STATE, 42, p.payload) == V["STATE"]


def test_battery_flags_and_fields():
    assert (zp.IN_BATTERY_LOW, zp.IN_BATTERY_OK, zp.STOP_BATTERY) == (0x02, 0x08, 0x0020)
    assert not hasattr(zp, "IN_BMS_OK")
    assert zp.STOP_REASONS[zp.STOP_BATTERY] == "battery"
    p = bytearray(zp.STATE_LEN)
    struct.pack_into("<HH", p, 128, 3458, 4150)
    p[7] = zp.IN_BATTERY_OK | zp.IN_BATTERY_LOW
    st = zp.BridgeState.unpack(bytes(p))
    assert st.battery_ok and st.battery_low and not st.battery_cutoff
    assert st.cell_mv == 3458 and st.pack_v == pytest.approx(41.50)
    struct.pack_into("<H", p, 5, zp.STOP_BATTERY)
    assert zp.BridgeState.unpack(bytes(p)).battery_cutoff
    assert zp.IN_GUARD_OFF == 0x10 and not st.guard_off
    p[7] |= zp.IN_GUARD_OFF
    assert zp.BridgeState.unpack(bytes(p)).guard_off


# ---- streaming receiver ---------------------------------------------------------------------


def test_reader_resyncs_after_garbage():
    r = zp.FrameReader()
    assert r.feed(b"ESP-ROM:esp32c3-api1-20210207\r\n") == []
    pkts = r.feed(V["ARM"])
    assert [p.type for p in pkts] == [zp.PKT_ARM]
    assert r.bad_frames == 1  # the banner became its own frame and failed


def test_reader_byte_at_a_time_and_back_to_back():
    r = zp.FrameReader()
    stream = V["PING"] + V["STATE"] + zp.encode_frame(zp.PKT_STOP, 2)
    got = []
    for b in stream:
        got += r.feed(bytes([b]))
    assert [p.type for p in got] == [zp.PKT_PING, zp.PKT_STATE, zp.PKT_STOP]
    assert r.bad_frames == 0


def test_reader_drops_corrupt_and_oversized():
    r = zp.FrameReader()
    bad = bytearray(V["ARM"])
    bad[3] ^= 0x01
    assert r.feed(bytes(bad)) == [] and r.bad_frames == 1
    assert r.feed(b"\x55" * 400 + b"\x00") == [] and r.bad_frames == 2
    assert len(r.feed(V["PING"])) == 1


def test_encode_rejects_oversized_payload():
    with pytest.raises(ValueError):
        zp.encode_frame(0x42, 0, bytes(zp.MAX_PAYLOAD + 1))
    p = _decode_one(zp.encode_frame(0x42, 0xFE, bytes(i * 7 & 0xFF for i in range(zp.MAX_PAYLOAD))))
    assert len(p.payload) == zp.MAX_PAYLOAD


def test_describe_ack_and_info():
    ack = bytes([zp.FN_ENABLE, 5, 1, 0, 0, 0, 0, 0])
    assert zp.describe_can(zp.can_id(zp.FN_ACK, 4), ack) == "node 4 ACK ENABLE: not zeroed (state IDLE, fault none)"
    tel = bytes([2]) + struct.pack("<H", 4812) + bytes([65, 0xFF, 12, 1, 0])
    assert "VBUS 48.12 V, FET 25 C, motor none" in zp.describe_can(zp.can_id(zp.FN_INFO, 2), tel)
