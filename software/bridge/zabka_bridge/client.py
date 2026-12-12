"""Serial client for the ESP32-C3 CAN bridge.

    with Bridge.open("/dev/ttyACM0") as br:
        print(br.ping())
        with br.stream([Command()] * 10):      # 50 Hz TARGETS in the background
            br.arm()
            state = br.wait_state()
            ...
        # leaving the stream stops TARGETS: the bridge times out into STOPPED

One reader thread decodes everything the bridge sends. STATE packets update
`latest_state`; REPLY, LOG and BRIDGE_ACK packets are queued for whoever is
waiting on them, and also passed to optional callbacks.
"""

from __future__ import annotations

import collections
import threading
import time
from typing import Callable, Iterable, Sequence

import serial

from . import protocol as zp


class BridgeError(RuntimeError):
    pass


class Bridge:
    def __init__(self, ser: "serial.Serial") -> None:
        self._ser = ser
        self._reader = zp.FrameReader()
        self._tx_lock = threading.Lock()
        self._seq = 0
        self._cv = threading.Condition()
        self._acks: dict[tuple[int, int], zp.BridgeAck] = {}
        self._replies: collections.deque[zp.Reply] = collections.deque(maxlen=512)
        self._pong: zp.Pong | None = None
        self._closing = False

        self.latest_state: zp.BridgeState | None = None
        self.state_count = 0
        self.state_seq_gaps = 0  # STATE packets lost on the way up
        self._last_state_seq: int | None = None
        self.logs: collections.deque[str] = collections.deque(maxlen=200)

        self.on_state: Callable[[zp.BridgeState], None] | None = None
        self.on_reply: Callable[[zp.Reply], None] | None = None
        self.on_log: Callable[[str], None] | None = None

        self._thread = threading.Thread(target=self._read_loop, name="bridge-rx", daemon=True)
        self._thread.start()

    # ---- opening and closing ------------------------------------------------

    @classmethod
    def open(cls, port: str) -> "Bridge":
        ser = serial.Serial()
        ser.port = port
        ser.baudrate = 115200  # ignored by USB-Serial-JTAG
        ser.timeout = 0.05
        # The C3's USB-Serial-JTAG resets the chip on some DTR/RTS patterns
        # (that's how esptool gets in). Keep both deasserted from the start.
        ser.dtr = False
        ser.rts = False
        ser.open()
        return cls(ser)

    def close(self) -> None:
        self._closing = True
        self._thread.join(timeout=1.0)
        self._ser.close()

    def __enter__(self) -> "Bridge":
        return self

    def __exit__(self, *exc: object) -> None:
        self.close()

    # ---- receive ------------------------------------------------------------

    def _read_loop(self) -> None:
        while not self._closing:
            try:
                data = self._ser.read(512)
            except (serial.SerialException, OSError):
                if self._closing:
                    return
                time.sleep(0.05)
                continue
            if data:
                for p in self._reader.feed(data):
                    self._dispatch(p)

    def _dispatch(self, p: zp.Packet) -> None:
        try:
            if p.type == zp.PKT_STATE:
                st = zp.BridgeState.unpack(p.payload)
                if self._last_state_seq is not None:
                    self.state_seq_gaps += (p.seq - self._last_state_seq - 1) & 0xFF
                self._last_state_seq = p.seq
                with self._cv:
                    self.latest_state = st
                    self.state_count += 1
                    self._cv.notify_all()
                if self.on_state:
                    self.on_state(st)
            elif p.type == zp.PKT_REPLY:
                r = zp.Reply.unpack(p.payload)
                with self._cv:
                    self._replies.append(r)
                    self._cv.notify_all()
                if self.on_reply:
                    self.on_reply(r)
            elif p.type == zp.PKT_BRIDGE_ACK:
                a = zp.BridgeAck.unpack(p.payload)
                with self._cv:
                    self._acks[(a.for_type, a.for_seq)] = a
                    self._cv.notify_all()
            elif p.type == zp.PKT_PONG:
                with self._cv:
                    self._pong = zp.Pong.unpack(p.payload)
                    self._cv.notify_all()
            elif p.type == zp.PKT_LOG:
                text = p.payload.decode("utf-8", "replace")
                self.logs.append(text)
                if self.on_log:
                    self.on_log(text)
        except ValueError:
            self._reader.bad_frames += 1

    @property
    def bad_frames(self) -> int:
        return self._reader.bad_frames

    # ---- send ---------------------------------------------------------------

    def send(self, ptype: int, payload: bytes = b"") -> int:
        """Send one packet. Returns its seq."""
        with self._tx_lock:
            seq = self._seq
            self._seq = (self._seq + 1) & 0xFF
            self._ser.write(zp.encode_frame(ptype, seq, payload))
            return seq

    def _wait_ack(self, ptype: int, seq: int, timeout: float) -> zp.BridgeAck:
        deadline = time.monotonic() + timeout
        with self._cv:
            while (ptype, seq) not in self._acks:
                left = deadline - time.monotonic()
                if left <= 0:
                    raise BridgeError(f"no BRIDGE_ACK for packet 0x{ptype:02x} seq {seq}")
                self._cv.wait(left)
            return self._acks.pop((ptype, seq))

    def ping(self, timeout: float = 0.5) -> zp.Pong:
        with self._cv:
            self._pong = None
        self.send(zp.PKT_PING)
        deadline = time.monotonic() + timeout
        with self._cv:
            while self._pong is None:
                left = deadline - time.monotonic()
                if left <= 0:
                    raise BridgeError("no PONG: is the bridge on this port and running?")
                self._cv.wait(left)
            return self._pong

    def send_targets(self, commands: Sequence[zp.Command | None]) -> None:
        self.send(zp.PKT_TARGETS, zp.pack_targets(commands))

    def admin(self, fn: int, node: int, data: bytes = b"", timeout: float = 0.5) -> zp.BridgeAck:
        """Queue one CAN frame on the bridge. The board's answer arrives as a Reply."""
        seq = self.send(zp.PKT_ADMIN, zp.pack_admin(fn, node, data))
        return self._wait_ack(zp.PKT_ADMIN, seq, timeout)

    def arm(self, timeout: float = 0.5) -> zp.BridgeAck:
        """STOPPED -> RUNNING. Needs TARGETS already streaming (see stream())."""
        seq = self.send(zp.PKT_ARM, bytes([zp.ARM_KEY]))
        return self._wait_ack(zp.PKT_ARM, seq, timeout)

    def stop(self, timeout: float = 0.5) -> zp.BridgeAck:
        seq = self.send(zp.PKT_STOP)
        return self._wait_ack(zp.PKT_STOP, seq, timeout)

    # ---- waiting for things ---------------------------------------------------

    def wait_state(self, timeout: float = 0.5) -> zp.BridgeState:
        """The next STATE packet to arrive."""
        deadline = time.monotonic() + timeout
        with self._cv:
            start = self.state_count
            while self.state_count == start:
                left = deadline - time.monotonic()
                if left <= 0:
                    raise BridgeError("no STATE packets from the bridge")
                self._cv.wait(left)
            assert self.latest_state is not None
            return self.latest_state

    def clear_replies(self) -> None:
        with self._cv:
            self._replies.clear()

    def collect_replies(
        self,
        match: Callable[[zp.Reply], bool],
        duration: float,
        count: int | None = None,
    ) -> list[zp.Reply]:
        """Replies matching `match` that arrive within `duration` s (or until `count` of them)."""
        out: list[zp.Reply] = []
        deadline = time.monotonic() + duration
        with self._cv:
            while True:
                while self._replies:
                    r = self._replies.popleft()
                    if match(r):
                        out.append(r)
                        if count is not None and len(out) >= count:
                            return out
                left = deadline - time.monotonic()
                if left <= 0:
                    return out
                self._cv.wait(left)

    def query(self, node: int, page: int, duration: float = 0.3) -> list[zp.Reply]:
        """INFO page from one node, or from every node with node 0."""
        self.clear_replies()
        ack = self.admin(zp.FN_QUERY, node, bytes([page]))
        if not ack.ok:
            raise BridgeError(f"QUERY refused by bridge: {ack.result_name}")

        def match(r: zp.Reply) -> bool:
            return r.fn == zp.FN_INFO and len(r.data) >= 1 and r.data[0] == page and (node == 0 or r.node == node)

        return self.collect_replies(match, duration, None if node == 0 else 1)

    # ---- streaming targets ----------------------------------------------------

    def stream(self, commands: Sequence[zp.Command | None], hz: float = 50.0) -> "TargetStream":
        return TargetStream(self, commands, hz)


class TargetStream:
    """Sends TARGETS at a fixed rate from a background thread, as a context manager.

    Change the targets with set(). Leaving the `with` block stops the stream, so
    the bridge's 50 ms watchdog stops the robot even if the caller forgets to.
    """

    def __init__(self, bridge: Bridge, commands: Sequence[zp.Command | None], hz: float) -> None:
        self._bridge = bridge
        self._period = 1.0 / hz
        self._lock = threading.Lock()
        self._commands: list[zp.Command | None] = list(commands)
        self._run = False
        self._thread: threading.Thread | None = None

    def set(self, commands: Iterable[zp.Command | None]) -> None:
        with self._lock:
            self._commands = list(commands)

    def _loop(self) -> None:
        next_t = time.monotonic()
        while self._run:
            with self._lock:
                cmds = list(self._commands)
            self._bridge.send_targets(cmds)
            next_t += self._period
            time.sleep(max(0.0, next_t - time.monotonic()))

    def __enter__(self) -> "TargetStream":
        self._run = True
        self._thread = threading.Thread(target=self._loop, name="bridge-targets", daemon=True)
        self._thread.start()
        time.sleep(2 * self._period)  # so the bridge has fresh TARGETS before an ARM
        return self

    def __exit__(self, *exc: object) -> None:
        self._run = False
        if self._thread:
            self._thread.join(timeout=1.0)
