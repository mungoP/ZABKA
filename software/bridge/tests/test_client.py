"""Bridge client against a fake serial port that plays the bridge's side."""

from __future__ import annotations

import struct
import threading
import time

import pytest

from zabka_bridge import protocol as zp
from zabka_bridge.client import Bridge, BridgeError


class FakeBridgePort:
    """Answers PING with PONG and ADMIN/ARM/STOP with BRIDGE_ACK; emits STATE on demand."""

    def __init__(self, arm_result: int = 0) -> None:
        self._rx = bytearray()
        self._lock = threading.Lock()
        self._reader = zp.FrameReader()
        self._seq = 0
        self.arm_result = arm_result
        self.written: list[zp.Packet] = []
        self.closed = False

    # pyserial surface used by Bridge
    def read(self, n: int) -> bytes:
        with self._lock:
            out = bytes(self._rx[:n])
            del self._rx[:n]
        if not out:
            time.sleep(0.002)
        return out

    def write(self, data: bytes) -> int:
        for p in self._reader.feed(data):
            self.written.append(p)
            self._answer(p)
        return len(data)

    def close(self) -> None:
        self.closed = True

    # bridge side
    def push(self, ptype: int, payload: bytes, seq: int | None = None) -> None:
        if seq is None:
            seq = self._seq
            self._seq = (self._seq + 1) & 0xFF
        with self._lock:
            self._rx += zp.encode_frame(ptype, seq, payload)

    def _answer(self, p: zp.Packet) -> None:
        if p.type == zp.PKT_PING:
            nodes = bytes(range(1, 11))
            self.push(zp.PKT_PONG, bytes([1, 0x01, 10]) + nodes + struct.pack("<H", 0x0002) + b"\x00")
        elif p.type in (zp.PKT_ADMIN, zp.PKT_STOP):
            self.push(zp.PKT_BRIDGE_ACK, bytes([p.type, p.seq, 0, zp.STATE_STOPPED]))
            if p.type == zp.PKT_ADMIN and p.payload[0] == zp.FN_QUERY:
                node = p.payload[1]
                for n in ([1, 2, 3] if node == 0 else [node]):
                    info = bytes([p.payload[3], n, 0, 0xD0, 0x07, 0, 0x3, 0x01])
                    self.push(zp.PKT_REPLY, struct.pack("<H", zp.can_id(zp.FN_INFO, n)) + bytes([8]) + info)
        elif p.type == zp.PKT_ARM:
            state = zp.STATE_RUNNING if self.arm_result == 0 else zp.STATE_STOPPED
            self.push(zp.PKT_BRIDGE_ACK, bytes([p.type, p.seq, self.arm_result, state]))


def state_payload(uptime: int = 1000) -> bytes:
    p = bytearray(zp.STATE_LEN)
    struct.pack_into("<I", p, 0, uptime)
    p[4] = zp.STATE_STOPPED
    struct.pack_into("<H", p, 5, 0x0001)
    p[24:32] = zp.JointState(0.5, 0, 0, 0, 30, 1, 0x3).pack()
    return bytes(p)


@pytest.fixture
def port():
    return FakeBridgePort()


@pytest.fixture
def bridge(port):
    b = Bridge(port)  # type: ignore[arg-type]
    yield b
    b.close()


def test_ping(bridge):
    p = bridge.ping()
    assert p.protocol == zp.PROTOCOL_VERSION
    assert p.nodes == list(range(1, 11))
    assert p.inverted_mask == 0x0002
    assert p.firmware_str == "0.1"


def test_admin_waits_for_matching_ack(bridge, port):
    a = bridge.admin(zp.FN_ZERO, 3, struct.pack("<f", 0.1))
    assert a.ok and a.for_type == zp.PKT_ADMIN
    sent = port.written[-1]
    assert sent.payload[:3] == bytes([zp.FN_ZERO, 3, 4])


def test_query_one_and_broadcast(bridge):
    r = bridge.query(2, zp.PAGE_IDENTITY)
    assert [x.node for x in r] == [2]
    r = bridge.query(0, zp.PAGE_IDENTITY, duration=0.1)
    assert sorted(x.node for x in r) == [1, 2, 3]
    assert "gear 20:1" in str(r[0])


def test_state_and_seq_gaps(bridge, port):
    port.push(zp.PKT_STATE, state_payload(1000), seq=10)
    st = bridge.wait_state()
    assert st.uptime_ms == 1000 and st.state_name == "STOPPED"
    assert st.joints[0].position == pytest.approx(0.5, abs=2e-4)
    port.push(zp.PKT_STATE, state_payload(1015), seq=13)  # 11 and 12 lost
    bridge.wait_state()
    assert bridge.state_seq_gaps == 2


def test_arm_refused_reports_reason():
    port = FakeBridgePort(arm_result=4)
    with Bridge(port) as b:  # type: ignore[arg-type]
        a = b.arm()
        assert not a.ok and a.result_name == "e-stop active"


def test_stream_sends_targets_and_stops(bridge, port):
    with bridge.stream([zp.Command(kp=2.0)] * 10, hz=200) as s:
        time.sleep(0.05)
        s.set([None] * 10)
        time.sleep(0.03)
    n = sum(1 for p in port.written if p.type == zp.PKT_TARGETS)
    assert n >= 5
    last = [p for p in port.written if p.type == zp.PKT_TARGETS][-1]
    assert struct.unpack_from("<H", last.payload)[0] == 0
    time.sleep(0.03)
    assert sum(1 for p in port.written if p.type == zp.PKT_TARGETS) == n  # really stopped


def test_timeouts_raise(bridge, port):
    port._answer = lambda p: None  # a bridge that never answers
    with pytest.raises(BridgeError):
        bridge.ping(timeout=0.05)
    with pytest.raises(BridgeError):
        bridge.wait_state(timeout=0.05)


def test_cli_parses_and_filters_background_replies():
    from zabka_bridge import cli

    args = cli.build_parser().parse_args(["--port", "x", "hold", "0,3", "--kp", "2"])
    assert args.slots == [0, 3] and args.kp == 2.0
    with pytest.raises(SystemExit):
        cli.build_parser().parse_args(["--port", "x", "hold", "10"])
    disable_ack = zp.Reply(zp.can_id(zp.FN_ACK, 1), bytes([zp.FN_DISABLE, 0, 3, 0, 0, 0, 0, 0]))
    enable_ack = zp.Reply(zp.can_id(zp.FN_ACK, 1), bytes([zp.FN_ENABLE, 0, 2, 0, 0, 0, 0, 0]))
    telemetry = zp.Reply(zp.can_id(zp.FN_INFO, 1), bytes([zp.PAGE_TELEMETRY]) + bytes(7))
    assert cli.is_background(disable_ack) and cli.is_background(telemetry)
    assert not cli.is_background(enable_ack)


def test_cli_formats_imu():
    from zabka_bridge import cli

    p = bytearray(state_payload())
    struct.pack_into("<3f", p, 104, 0.5, -0.25, 0.0)
    struct.pack_into("<3f", p, 116, 0.0, 0.0, 9.80665)
    p[7] = zp.IN_IMU_OK
    st = zp.BridgeState.unpack(bytes(p))
    assert st.imu_ok
    line = cli.format_imu(st)
    assert "gyro  +0.500  -0.250  +0.000 rad/s" in line
    assert "accel   +0.00   +0.00   +9.81 m/s^2" in line
    assert line.endswith("|a|  9.81")

    # IMU_OK clear: the bridge sends zeros, and the monitor must not show them as data.
    p[7] = 0
    stale = zp.BridgeState.unpack(bytes(p))
    assert not stale.imu_ok
    assert "no fresh sample" in cli.format_imu(stale)
    assert "rad/s" not in cli.format_imu(stale)
