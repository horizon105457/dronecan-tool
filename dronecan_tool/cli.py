"""One command per process, usable from a terminal or a JSON client."""
import argparse
import json
import math
from pathlib import Path
import re
import sys

import dronecan as dc

from . import __version__, transport

PASSIVE = ("scan", "monitor", "echo", "hz", "stats")
STREAMS = ("monitor", "echo")


class UsageError(Exception):
    pass


class Parser(argparse.ArgumentParser):
    def error(self, message):
        raise UsageError(f"{self.prog}: {message}")


def positive(text):
    value = float(text)
    if not math.isfinite(value) or value <= 0:
        raise argparse.ArgumentTypeError("expected a finite positive number of seconds")
    return value


def hex_value(length):
    def parse(text):
        if not re.fullmatch(f"[0-9a-fA-F]{{{length}}}", text):
            raise argparse.ArgumentTypeError(f"expected {length} hexadecimal digits")
        return text.lower()
    return parse


def node_id(text):
    value = int(text)
    if not 1 <= value <= 127:
        raise argparse.ArgumentTypeError("node ID must be in 1..127")
    return value


def parser():
    common = argparse.ArgumentParser(add_help=False, argument_default=argparse.SUPPRESS)
    common.add_argument("--iface", help="existing SocketCAN interface (default can0)")
    common.add_argument("--local-id", type=node_id, help="unused local ID for active requests")
    common.add_argument("--json", action="store_true", help="single machine-readable result")
    common.add_argument("--jsonl", action="store_true", help="one JSON event per line")
    root = Parser(prog="dronecan-tool", parents=[common],
                  description="Inspect and maintain DroneCAN nodes over Linux SocketCAN.")
    root.add_argument("--version", action="version", version=__version__)
    cmds = root.add_subparsers(dest="command", required=True)

    def sub(group, name, help_text):
        return group.add_parser(name, parents=[common], help=help_text, description=help_text)

    def target(cmd, mutable=False):
        cmd.add_argument("node", type=node_id)
        cmd.add_argument("--uid", type=hex_value(32), help="expected 16-byte target UID in hex")
        if mutable:
            cmd.add_argument("--apply", action="store_true", help="explicitly perform the operation")

    for name, desc in zip(PASSIVE, ("list observed nodes", "stream bus traffic",
                                     "stream one message type", "measure transfer intervals",
                                     "summarize traffic, rates and errors")):
        cmd = sub(cmds, name, "Passive: " + desc)
        cmd.add_argument("--duration", type=positive, default=5.0, help="seconds (default 5)")
        cmd.add_argument("--node", type=node_id, help="source ID filter")
        if name in ("echo", "hz"):
            cmd.add_argument("type", help="DSDL name or numeric type ID")
        else:
            cmd.add_argument("--type", help="DSDL name or numeric type ID")
        cmd.add_argument("--dsdl", action="append", default=[], help="additional DSDL namespace directory")
        if name == "stats":
            cmd.add_argument("--bitrate", type=int, help="nominal classical CAN bit rate for load estimate")
        if name in STREAMS:
            cmd.add_argument("--raw", action="store_true", help="stream CAN frames instead of transfers")
        else:
            cmd.set_defaults(raw=False)
    target(sub(cmds, "info", "Query node identity"))
    target(sub(cmds, "restart", "Request a node restart"), True)

    param = sub(cmds, "param", "Inspect, compare or configure node parameters")
    ops = param.add_subparsers(dest="param_command", required=True)
    for name in ("list", "get", "set", "save", "export", "diff", "import"):
        cmd = sub(ops, name, f"{name.capitalize()} parameters" +
                  (" (preview unless --apply)" if name == "import" else ""))
        target(cmd, True)
        if name in ("get", "set"):
            cmd.add_argument("name")
        if name == "set":
            cmd.add_argument("value", help='JSON scalar or {"hex":"ff00"}')
        if name in ("import", "diff"):
            cmd.add_argument("file")
        if name == "export":
            cmd.add_argument("-o", "--output", required=True, help="new .json, .yaml or .yml file")
        if name != "import":
            cmd.add_argument("--am32-keepalive", type=int, metavar="ESC_INDEX",
                             help="isolated ESC only: broadcast zero RPM; requires --uid --apply")
    fw = sub(cmds, "firmware", "Inspect offline or update and verify a node")
    ops = fw.add_subparsers(dest="firmware_command", required=True)
    for name in ("info", "update", "verify"):
        cmd = sub(ops, name, {"info": "Inspect a local image offline",
                              "update": "Serve firmware to one node",
                              "verify": "Check reported application image CRC"}[name])
        if name != "info":
            target(cmd, name == "update")
            cmd.add_argument("--expect-crc", type=hex_value(16), required=name == "verify")
        if name != "verify":
            cmd.add_argument("file")
            cmd.add_argument("--sha256", type=hex_value(64), help="decoded payload SHA-256")
        if name == "update":
            cmd.add_argument("--timeout", type=positive, default=90.0)
    return root


def parse(argv):
    args = parser().parse_args(argv, namespace=argparse.Namespace(
        iface="can0", local_id=None, json=False, jsonl=False, uid=None, apply=False,
        am32_keepalive=None, firmware_command=None, param_command=None,
        sha256=None, expect_crc=None, timeout=90.0))
    if args.json and args.jsonl:
        raise UsageError("choose either --json or --jsonl")
    if args.command in STREAMS and args.json:
        raise UsageError("streaming commands use --jsonl")
    if getattr(args, "bitrate", None) is not None and args.bitrate <= 0:
        raise UsageError("--bitrate must be positive")
    if args.command in PASSIVE or args.firmware_command == "info":
        return args
    if args.local_id is None or args.local_id == args.node:
        raise UsageError("choose an unused --local-id distinct from the target")
    write = (args.command == "restart" or args.param_command in ("set", "save")
             or args.firmware_command == "update" or args.am32_keepalive is not None
             or (args.param_command == "import" and args.apply))
    if write and (not args.apply or not args.uid or args.uid == "0" * 32):
        raise UsageError("this operation requires --apply and a nonzero --uid")
    if args.apply and not write:
        raise UsageError("--apply is not applicable to a read-only operation")
    if args.am32_keepalive is not None and not 0 <= args.am32_keepalive < 20:
        raise UsageError("AM32 ESC_INDEX must be in 0..19")
    return args


def execute(args, emit):
    if args.firmware_command == "info":
        from . import firmware
        return firmware.run(None, args, None)
    if not re.fullmatch(r"[A-Za-z0-9_.-]{1,15}", args.iface):
        raise UsageError("expected a SocketCAN interface name")
    if args.command in PASSIVE:
        from . import monitor
        if args.dsdl:
            for path in args.dsdl:
                if not Path(path).is_dir():
                    raise ValueError(f"missing DSDL directory: {path}")
            dc.load_dsdl(*args.dsdl)
        return monitor.run(args, emit)
    with transport.connect(args.iface, args.local_id) as node:
        before = transport.get_info(node, args.node)
        if args.uid:
            transport.require_uid(before, args.uid)
        if args.command == "info":
            return dict(node=args.node, **before)
        if args.command == "restart":
            return transport.restart(node, args.node)
        if args.command == "firmware":
            from . import firmware
            return firmware.run(node, args, before)
        from . import params
        if args.am32_keepalive is not None:
            from .devices.am32 import keepalive
            with keepalive(node, args.node, before, args.uid, args.am32_keepalive):
                return params.run(node, args)
        return params.run(node, args)


def _text(value):
    if isinstance(value, (dict, list)):
        return json.dumps(value, ensure_ascii=True, allow_nan=False, separators=(",", ":"))
    if isinstance(value, str):
        return value if value.isprintable() else json.dumps(value)
    if isinstance(value, float):
        return f"{value:.4f}"
    return "-" if value is None else str(value)


def display(value):
    if isinstance(value, list):
        if not value:
            print("(none)")
            return
        columns = list(dict.fromkeys(key for row in value for key in row))
        rows = [[col.upper() for col in columns]] + [
            [_text(row.get(col)) for col in columns] for row in value]
        widths = [max(map(len, col)) for col in zip(*rows)]
        for row in rows:
            print("  ".join(v.ljust(w) for v, w in zip(row, widths)).rstrip())
    elif "event" in value:
        print(" ".join(f"{k}={_text(v)}" for k, v in value.items()), flush=True)
    else:
        for key, item in value.items():
            if key in ("nodes", "streams", "changes"):
                display(item)
            else:
                print(f"{key:24} {_text(item)}")


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    machine = bool({"--json", "--jsonl"}.intersection(argv))

    def emit(value):
        if machine:
            print(json.dumps(value, allow_nan=False, separators=(",", ":")), flush=True)
        else:
            display(value)

    try:
        args = parse(argv)
        result = execute(args, emit)
        if result is not None:
            if args.command in STREAMS:
                result = {"event": "summary", **result}
            emit(result)
        return 0
    except BrokenPipeError:
        return 0
    except KeyboardInterrupt:
        return 130
    except Exception as exc:
        code = 2 if isinstance(exc, UsageError) else 3 if isinstance(exc, TimeoutError) else (
            4 if isinstance(exc, OSError) else 5 if isinstance(exc, ValueError) else 1)
        error = {"error": str(exc), "type": type(exc).__name__, "exit_code": code}
        print(json.dumps(error) if machine else f"dronecan-tool: {exc}", file=sys.stderr)
        return code
