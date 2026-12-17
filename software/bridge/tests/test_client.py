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


def _battery_state(cell_mv: int, pack_x100: int, inputs: int, reasons: int = 0x0001) -> zp.BridgeState:
    p = bytearray(state_payload())
    struct.pack_into("<H", p, 5, reasons)
    p[7] = inputs
    struct.pack_into("<HH", p, 128, cell_mv, pack_x100)
    return zp.BridgeState.unpack(bytes(p))


def test_cli_formats_battery():
    from zabka_bridge import cli

    ok = cli.format_battery(_battery_state(3950, 4740, zp.IN_BATTERY_OK))
    assert ok == "battery: pack 47.40 V  cell 3.950 V avg  OK"

    low = cli.format_battery(_battery_state(3458, 4150, zp.IN_BATTERY_OK | zp.IN_BATTERY_LOW))
    assert low.startswith("battery: pack 41.50 V  cell 3.458 V avg  LOW")
    assert "OK" not in low

    cut = cli.format_battery(
        _battery_state(3250, 3900, zp.IN_BATTERY_OK | zp.IN_BATTERY_LOW, reasons=zp.STOP_BATTERY)
    )
    assert "cell 3.250 V avg  CUT-OFF" in cut and "LOW" not in cut

    # No fresh VBUS: the zeros are not shown as volts, but a latched state still is.
    none = cli.format_battery(_battery_state(0, 0, 0))
    assert none == "battery: no data (no fresh VBUS from the boards)"
    stale_low = cli.format_battery(_battery_state(0, 0, zp.IN_BATTERY_LOW))
    assert "no data" in stale_low and "LOW" in stale_low and " V " not in stale_low

    # Bench firmware: always flagged, never "OK".
    bench = cli.format_battery(_battery_state(3000, 3600, zp.IN_BATTERY_OK | zp.IN_GUARD_OFF))
    assert bench.startswith("battery: pack 36.00 V  cell 3.000 V avg  GUARD OFF")
    assert not bench.endswith("OK")


def _telemetry(node: int, vbus_x100: int) -> zp.Reply:
    return zp.Reply(zp.can_id(zp.FN_INFO, node), bytes([zp.PAGE_TELEMETRY]) + struct.pack("<H", vbus_x100) + bytes(5))


def test_telemetry_folds_into_one_line():
    from zabka_bridge import cli

    t = cli.TelemetryTable()
    assert t.format(now=0.0) == "vbus: no telemetry from the boards"
    # A STOPPED second's worth: 20 broadcasts x 10 boards; only the latest per node is kept.
    for k in range(20):
        for node in range(1, 11):
            assert t.feed(_telemetry(node, 4700 + k), now=k * 0.05)
    line = t.format(now=1.0)
    assert line == "vbus: " + " ".join(f"{n}:47.19" for n in range(1, 11)) + " V"
    # Other replies are not telemetry.
    assert not t.feed(zp.Reply(zp.can_id(zp.FN_INFO, 3), bytes([zp.PAGE_IDENTITY]) + bytes(7)), now=1.0)
    assert not t.feed(zp.Reply(zp.can_id(zp.FN_ACK, 3), bytes([zp.FN_DISABLE]) + bytes(7)), now=1.0)
    assert not t.feed(zp.Reply(zp.can_id(zp.FN_INFO, 3), bytes([zp.PAGE_TELEMETRY, 1])), now=1.0)  # short
    # A node that went quiet drops out after max_age.
    t.feed(_telemetry(4, 3000), now=2.5)
    assert t.vbus(now=3.0) == {4: 30.0}


def test_monitor_prints_one_line_not_one_per_telemetry_reply(capsys):
    from zabka_bridge import cli

    t = cli.TelemetryTable()
    quiet = cli.monitor_reply_printer(t, show_all=False)
    for node in range(1, 11):
        quiet(_telemetry(node, 4740))
    quiet(zp.Reply(zp.can_id(zp.FN_ACK, 1), bytes([zp.FN_DISABLE, 0, 3, 0, 0, 0, 0, 0])))
    assert capsys.readouterr().out == ""
    assert sorted(t.vbus()) == list(range(1, 11))
    # Replies the user asked for are still printed.
    quiet(zp.Reply(zp.can_id(zp.FN_ACK, 2), bytes([zp.FN_ZERO, 0, 1, 0, 0, 0, 0, 0])))
    assert "node 2 ACK ZERO: OK" in capsys.readouterr().out
    # --replies prints everything, and still feeds the table.
    loud = cli.monitor_reply_printer(t, show_all=True)
    loud(_telemetry(5, 4100))
    assert "node 5 telemetry: VBUS 41.00 V" in capsys.readouterr().out
    assert t.vbus()[5] == pytest.approx(41.0)
