"""Bench CLI for the bridge: python -m zabka_bridge <command> ...

Board setup, calibration, zeroing and a simple hold test, without the policy.
Run `python -m zabka_bridge -h` for the list. Every command that arms the
bridge streams TARGETS itself and sends STOP on the way out (Ctrl-C included),
so the boards always end in DAMPING.
"""

from __future__ import annotations

import argparse
import glob
import os
import struct
import sys
import time

from . import protocol as zp
from .client import Bridge, BridgeError


def default_port() -> str | None:
    env = os.environ.get("ZABKA_BRIDGE_PORT")
    if env:
        return env
    for pattern in ("/dev/ttyACM*", "/dev/cu.usbmodem*"):
        found = sorted(glob.glob(pattern))
        if found:
            return found[0]
    return None


def is_background(r: zp.Reply) -> bool:
    """The replies a STOPPED bridge triggers every 50 ms on every board: the ACK
    to its broadcast DISABLE and the INFO page 2 answer to its broadcast QUERY."""
    if r.fn == zp.FN_ACK and r.data[:1] == bytes([zp.FN_DISABLE]):
        return True
    return r.fn == zp.FN_INFO and r.data[:1] == bytes([zp.PAGE_TELEMETRY])


def format_imu(st: zp.BridgeState) -> str:
    """One monitor line for the IMU: gyro (rad/s), accel (m/s^2) and |accel|,
    which reads about 9.81 at rest whatever the mounting."""
    if not st.imu_ok:
        return "imu: no fresh sample (IMU missing, failed or late)"
    g = " ".join(f"{v:+7.3f}" for v in st.gyro)
    a = " ".join(f"{v:+7.2f}" for v in st.accel)
    norm = sum(v * v for v in st.accel) ** 0.5
    return f"imu: gyro {g} rad/s  accel {a} m/s^2  |a| {norm:5.2f}"


def _print_reply(r: zp.Reply) -> None:
    if not is_background(r):
        print(f"  < {r}")


def _ack_or_die(what: str, ack: zp.BridgeAck) -> None:
    if not ack.ok:
        raise BridgeError(f"{what} refused by the bridge: {ack.result_name}")


def _parse_nodes(text: str) -> list[int]:
    nodes = [int(x) for x in text.split(",") if x.strip()]
    for n in nodes:
        if not 0 <= n <= 15:
            raise argparse.ArgumentTypeError(f"node {n} is not 0..15")
    return nodes


# ---- commands ---------------------------------------------------------------


def cmd_ping(br: Bridge, args: argparse.Namespace) -> int:
    p = br.ping()
    print(f"bridge firmware {p.firmware_str}, protocol {p.protocol}, {p.joints} joints")
    for slot, node in enumerate(p.nodes):
        inv = " (inverted)" if p.inverted_mask & (1 << slot) else ""
        print(f"  slot {slot}: node {node}{inv}")
    if p.protocol != zp.PROTOCOL_VERSION:
        print(f"WARNING: this client speaks protocol {zp.PROTOCOL_VERSION}", file=sys.stderr)
        return 1
    st = br.wait_state()
    print(f"state {st.state_name}, stop reasons: {', '.join(st.reason_names) or 'none'}, "
          f"e-stop {'PRESSED' if st.estop else 'released'}")
    return 0


def cmd_monitor(br: Bridge, args: argparse.Namespace) -> int:
    br.on_reply = (lambda r: print(f"  < {r}")) if args.replies else _print_reply
    br.on_log = lambda t: print(f"  log: {t}")
    period = 1.0 / args.rate
    try:
        while True:
            st = br.wait_state(1.0)
            print(
                f"t={st.uptime_ms / 1000:9.3f}s {st.state_name:<8} "
                f"reasons={','.join(st.reason_names) or '-'} estop={'Y' if st.estop else 'n'} "
                f"can tec/rec={st.tec}/{st.rec} busoff={st.bus_off_count} lost={st.lost} "
                f"up-gaps={br.state_seq_gaps} bad={br.bad_frames}"
            )
            print(f"   {format_imu(st)}")
            for slot, (js, age) in enumerate(zip(st.joints, st.age)):
                if age == 255 and not args.all:
                    continue
                print(
                    f"   slot {slot}: age {age:3d}  p {js.position:+7.3f} rad  v {js.velocity:+7.2f} rad/s  "
                    f"i {js.current:+6.2f} A  {js.temperature_c:5.0f} C  {js.state_name:<11} "
                    f"fault {zp.FAULT_NAMES.get(js.fault, js.fault)}  {','.join(js.flag_names)}"
                )
            time.sleep(period)
    except KeyboardInterrupt:
        return 0


def cmd_scan(br: Bridge, args: argparse.Namespace) -> int:
    replies = br.query(0, zp.PAGE_IDENTITY, duration=0.3)
    if not replies:
        print("no boards answered (VM on? CAN wired and terminated?)")
        return 1
    for r in sorted(replies, key=lambda r: r.node):
        print(r)
    return 0


def cmd_query(br: Bridge, args: argparse.Namespace) -> int:
    replies = br.query(args.node, args.page, duration=0.3)
    for r in replies:
        print(r)
    return 0 if replies else 1


def cmd_config(br: Bridge, args: argparse.Namespace) -> int:
    variant = {"170": 0, "240": 1}[args.variant]
    data = zp.pack_config(args.node, variant, round(args.gear * 100), args.ntc)
    print(f"CONFIG to node {args.target}: new node {args.node}, {args.variant}KV, gear {args.gear}:1, "
          f"motor NTC {'yes' if args.ntc else 'no'}. Only ONE board may be on the bus.")
    br.clear_replies()
    _ack_or_die("CONFIG", br.admin(zp.FN_CONFIG, args.target, data))
    # The board writes flash, then ACKs (and sends INFO page 0) from its new ID.
    replies = br.collect_replies(lambda r: r.node == args.node, 2.0)
    for r in replies:
        print(r)
    ok = any(r.fn == zp.FN_ACK and r.data[:2] == bytes([zp.FN_CONFIG, 0]) for r in replies)
    print("configured" if ok else "no OK from the new node ID")
    return 0 if ok else 1


def _armed(br: Bridge, stream_cmds: list[zp.Command | None]):
    """Context helper: stream, ARM, and always STOP + stop streaming afterwards."""

    class _Ctx:
        def __enter__(self):
            self.s = br.stream(stream_cmds).__enter__()
            try:
                _ack_or_die("ARM", br.arm())
            except BaseException:
                self.s.__exit__(None, None, None)
                raise
            return self.s

        def __exit__(self, *exc):
            try:
                br.stop()
            finally:
                self.s.__exit__(*exc)
            return False

    return _Ctx()


def cmd_calibrate(br: Bridge, args: argparse.Namespace) -> int:
    print(f"calibrating node {args.node}: VM on, joint free to move ~10 deg at the output. Takes ~8 s.")
    br.on_reply = _print_reply
    # No slot masked: no COMMANDs reach any board while it calibrates.
    with _armed(br, [None] * zp.JOINTS):
        br.clear_replies()
        _ack_or_die("CALIBRATE", br.admin(zp.FN_CALIBRATE, args.node, bytes([zp.CALIBRATE_KEY])))
        res = br.collect_replies(
            lambda r: r.node == args.node and r.fn == zp.FN_INFO and r.data[:1] == bytes([zp.PAGE_CALIB]),
            args.timeout,
            1,
        )
    if not res:
        print("no calibration result (check the ACK above)")
        return 1
    return 0 if res[0].data[7] == 0 else 1


def cmd_zero(br: Bridge, args: argparse.Namespace) -> int:
    br.on_reply = _print_reply
    for node in args.nodes:
        data = b"" if args.angle is None else struct.pack("<f", args.angle)
        _ack_or_die("ZERO", br.admin(zp.FN_ZERO, node, data))
    time.sleep(0.2)
    return 0


def _simple(fn: int, name: str):
    def run(br: Bridge, args: argparse.Namespace) -> int:
        br.on_reply = _print_reply
        for node in args.nodes:
            _ack_or_die(name, br.admin(fn, node))
        time.sleep(0.2)
        return 0

    return run


def cmd_stop(br: Bridge, args: argparse.Namespace) -> int:
    a = br.stop()
    print(f"bridge {zp.BRIDGE_STATE_NAMES.get(a.state)}")
    return 0


def cmd_hold(br: Bridge, args: argparse.Namespace) -> int:
    """Hold the given slots at their current position with a gentle PD."""
    pong = br.ping()
    slots = args.slots
    br.on_reply = _print_reply
    blank: list[zp.Command | None] = [zp.Command() if i in slots else None for i in range(zp.JOINTS)]
    with _armed(br, blank) as stream:
        # Boards answer COMMANDs in any state, so positions come back before ENABLE.
        time.sleep(0.05)
        st = br.wait_state()
        missing = [s for s in slots if st.age[s] > 2]
        if missing:
            raise BridgeError(f"no STATE from slots {missing}: are those boards on the bus?")
        hold = [
            zp.Command(p_des=st.joints[i].position, kp=args.kp, kd=args.kd) if i in slots else None
            for i in range(zp.JOINTS)
        ]
        stream.set(hold)
        time.sleep(0.05)
        for s in slots:
            _ack_or_die("ENABLE", br.admin(zp.FN_ENABLE, pong.nodes[s]))
        print(f"holding slots {slots} with kp {args.kp}, kd {args.kd}. Ctrl-C to stop.")
        t_end = None if args.seconds is None else time.monotonic() + args.seconds
        try:
            while t_end is None or time.monotonic() < t_end:
                st = br.wait_state()
                line = "  ".join(
                    f"s{s}: {st.joints[s].position:+.3f} rad {st.joints[s].current:+5.1f} A {st.joints[s].state_name}"
                    for s in slots
                )
                print(line)
                time.sleep(0.2)
        except KeyboardInterrupt:
            pass
    print("stopped (boards in DAMPING)")
    return 0


# ---- argument parsing -------------------------------------------------------


def _parse_slots(text: str) -> list[int]:
    slots = [int(x) for x in text.split(",") if x.strip()]
    for s in slots:
        if not 0 <= s < zp.JOINTS:
            raise argparse.ArgumentTypeError(f"slot {s} is not 0..{zp.JOINTS - 1}")
    return slots


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(prog="python -m zabka_bridge", description=__doc__.splitlines()[0])
    ap.add_argument("--port", default=default_port(), help="serial port (default: $ZABKA_BRIDGE_PORT or the first ttyACM/usbmodem)")
    sub = ap.add_subparsers(dest="cmd", required=True)

    sub.add_parser("ping", help="bridge version, joint map and state").set_defaults(func=cmd_ping)

    p = sub.add_parser("monitor", help="print bridge state, IMU and joint data")
    p.add_argument("--rate", type=float, default=5.0, help="lines per second")
    p.add_argument("--all", action="store_true", help="also show slots that never answered")
    p.add_argument("--replies", action="store_true", help="also print the 20 Hz DISABLE ACKs and telemetry while STOPPED")
    p.set_defaults(func=cmd_monitor)

    sub.add_parser("scan", help="QUERY page 0 on every board").set_defaults(func=cmd_scan)

    p = sub.add_parser("query", help="read one INFO page")
    p.add_argument("node", type=int, help="node 1-15, or 0 for every board")
    p.add_argument("page", type=int, choices=range(4), help="0 identity, 1 calibration, 2 telemetry, 3 fault")
    p.set_defaults(func=cmd_query)

    p = sub.add_parser("config", help="give a board its node ID and motor variant (one board on the bus!)")
    p.add_argument("--node", type=int, required=True, help="new node ID, 1-14")
    p.add_argument("--variant", choices=["170", "240"], required=True, help="motor KV")
    p.add_argument("--gear", type=float, default=20.0, help="gear ratio (default 20)")
    p.add_argument("--ntc", action="store_true", help="a motor thermistor is fitted on J3")
    p.add_argument("--target", type=int, default=zp.NODE_SETUP, help="current node ID (default 15, unconfigured)")
    p.set_defaults(func=cmd_config)

    p = sub.add_parser("calibrate", help="run motor calibration on one board")
    p.add_argument("node", type=int)
    p.add_argument("--timeout", type=float, default=20.0)
    p.set_defaults(func=cmd_calibrate)

    p = sub.add_parser("zero", help="set the current joint position (every power-up, known pose)")
    p.add_argument("nodes", type=_parse_nodes, help="comma-separated nodes")
    p.add_argument("angle", type=float, nargs="?", help="joint angle in rad, model frame (default 0)")
    p.set_defaults(func=cmd_zero)

    for name, fn, helptext in (
        ("disable", zp.FN_DISABLE, "send DISABLE (node 0 = every board)"),
        ("clear", zp.FN_CLEAR, "clear a fault by rebooting the board (node 0 = every board)"),
    ):
        p = sub.add_parser(name, help=helptext)
        p.add_argument("nodes", type=_parse_nodes)
        p.set_defaults(func=_simple(fn, name.upper()))

    sub.add_parser("stop", help="latch the bridge STOPPED").set_defaults(func=cmd_stop)

    p = sub.add_parser("hold", help="ARM and hold slots at their current position (bench test)")
    p.add_argument("slots", type=_parse_slots, help="comma-separated slots 0-9")
    p.add_argument("--kp", type=float, default=5.0, help="N*m/rad (default 5)")
    p.add_argument("--kd", type=float, default=0.2, help="N*m*s/rad (default 0.2)")
    p.add_argument("--seconds", type=float, help="stop after this long (default: until Ctrl-C)")
    p.set_defaults(func=cmd_hold)
    return ap


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    if args.port is None:
        print("no bridge port found: pass --port or set ZABKA_BRIDGE_PORT", file=sys.stderr)
        return 2
    try:
        with Bridge.open(args.port) as br:
            return args.func(br, args)
    except BridgeError as e:
        print(f"error: {e}", file=sys.stderr)
        return 1
