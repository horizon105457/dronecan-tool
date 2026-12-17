"""Receive-only Linux SocketCAN observer. Never creates a DroneCAN node."""

import math
import socket
import struct
import time
from collections import Counter, OrderedDict
from dataclasses import dataclass
from functools import lru_cache

import dronecan
from dronecan import transport

# Linux asm-generic socket ABI (not exposed by all Python versions).
_TIMESTAMPNS = getattr(socket, "SO_TIMESTAMPNS", 35)
_RXQ_OVFL = getattr(socket, "SO_RXQ_OVFL", 40)
# Linux UAPI linux/can/raw.h. Some Python builds omit this socket option.
_RAW_ERR_FILTER = getattr(socket, "CAN_RAW_ERR_FILTER", 2)
_ERROR_CLASSES = ("tx_timeout", "lost_arbitration", "controller", "protocol", "transceiver",
                  "ack", "bus_off", "bus_error", "restarted", "counters")
_CONTROLLER_FLAGS = ("rx_overflow", "tx_overflow", "rx_warning", "tx_warning",
                     "rx_passive", "tx_passive", "active")
_TIMEOUT = 2.0


def json_value(value):
    """Keep byte arrays lossless, including non-UTF8 data and fixed-size IDs."""
    if isinstance(value, transport.CompoundValue):
        active = dronecan.get_active_union_field(value) if dronecan.is_union(value) else None
        return {k: json_value(v) for k, v in dronecan.get_fields(value).items()
                if not isinstance(v, transport.VoidValue) and (active is None or active == k)}
    if isinstance(value, transport.ArrayValue):
        return [json_value(x) for x in value]
    if isinstance(value, transport.PrimitiveValue):
        value = value.value
    return None if isinstance(value, float) and not math.isfinite(value) else value


@dataclass
class _Rate:
    count: int = 0
    last: float = 0
    tid: int | None = None
    tid_gaps: int = 0
    tid_repeats: int = 0
    intervals: int = 0
    mean: float = 0
    m2: float = 0
    minimum: float = math.inf
    maximum: float = 0

    def add(self, ts, tid):
        dt = ts - self.last
        if self.count and dt > 0:
            self.intervals += 1
            delta = dt - self.mean
            self.mean += delta / self.intervals
            self.m2 += delta * (dt - self.mean)
            self.minimum = min(self.minimum, dt)
            self.maximum = max(self.maximum, dt)
        # Modulo-32 discontinuities are indications, not proof of packet loss.
        if self.tid is not None and tid is not None and 0 <= dt < _TIMEOUT:
            step = (tid - self.tid) % 32
            self.tid_repeats += step == 0
            self.tid_gaps += step > 1
        self.last, self.tid = ts, tid
        self.count += 1

    def report(self):
        return dict(hz=1 / self.mean if self.intervals else None,
                    min_ms=self.minimum * 1000 if self.intervals else None,
                    max_ms=self.maximum * 1000 if self.intervals else None,
                    jitter_ms=1000 * math.sqrt(self.m2 / self.intervals) if self.intervals else None,
                    tid_gaps=self.tid_gaps, tid_repeats=self.tid_repeats)


def _header(can_id):
    transfer = transport.Transfer()
    transfer.message_id = can_id
    kind = "message"
    if transfer.service_not_message:
        kind = "request" if transfer.request_not_response else "response"
    dsdl = dronecan.dsdl.CompoundType
    code = dsdl.KIND_MESSAGE if kind == "message" else dsdl.KIND_SERVICE
    dtype = dronecan.DATATYPES.get((transfer.data_type_id, code))
    return dict(node=transfer.source_node_id, type_id=transfer.data_type_id,
                type=dtype.full_name if dtype else None, kind=kind, destination=transfer.dest_node_id)


class _Observer:
    def __init__(self, args, emit):
        self.args = args
        self.emit = emit if args.command in ("monitor", "echo") else None
        self.filter = args.type
        if self.filter is not None:
            if self.filter.isdecimal() and int(self.filter) <= 65535:
                self.filter = int(self.filter)
            elif (self.filter not in dronecan.TYPENAMES or
                  dronecan.TYPENAMES[self.filter].default_dtid is None):
                raise ValueError("unknown DroneCAN type: " + self.filter)
        self.header = lru_cache(maxsize=1024)(_header)
        self.pending = OrderedDict()
        self.nodes = {}
        self.rates = {}
        self.errors = Counter()
        self.bitrate = getattr(args, "bitrate", None)
        if self.bitrate is not None and self.bitrate <= 0:
            raise ValueError("bitrate must be positive")
        self.classic_bits = 0
        self.has_fd = False
        self.total = dict(iface=args.iface, frames=0, matched_frames=0, error_frames=0,
                          rx_dropped=0, transfers=0, unknown_transfers=0, decode_errors=0,
                          incomplete=0, orphan_frames=0)

    def frame(self, identifier, data, ts, fd=False):
        self.total["frames"] += 1
        can_id = identifier & socket.CAN_EFF_MASK
        extended = bool(identifier & socket.CAN_EFF_FLAG)
        rtr = bool(identifier & socket.CAN_RTR_FLAG)
        error = bool(identifier & socket.CAN_ERR_FLAG)
        raw = dict(event="frame", ts=ts, can_id=can_id, extended=extended, rtr=rtr,
                   fd=fd, data=data.hex())
        if error:
            self.total["error_frames"] += 1
            raw["errors"] = [name for bit, name in enumerate(_ERROR_CLASSES) if can_id & (1 << bit)]
            if can_id & 4 and len(data) >= 2:
                raw["errors"].extend(name for bit, name in enumerate(_CONTROLLER_FLAGS)
                                     if data[1] & (1 << bit))
            self.errors.update(raw["errors"])
        elif fd:
            self.has_fd = True
        else:
            # Whole interface before filtering. Include intermission, exclude stuffing.
            self.classic_bits += (67 if extended else 47) + (0 if rtr else 8 * len(data))
        header = self.header(can_id) if extended and not error and not rtr else {}
        if self.args.node is not None and self.args.node != header.get("node"):
            return
        if self.filter is not None and self.filter not in (header.get("type_id"), header.get("type")):
            return
        self.total["matched_frames"] += 1
        if self.args.raw or not header or not data:
            if self.emit:
                self.emit({**raw, **header})
            if self.args.raw:
                self.rate(dict(can_id=can_id, extended=extended, rtr=rtr, error=error, fd=fd), ts, None)
            return

        node = None
        if self.args.command == "scan" and header["node"]:
            node = self.nodes.setdefault(header["node"], dict(node=header["node"], frames=0, transfers=0))
            node["frames"] += 1
            node["last_seen_s"] = ts
        frame = transport.Frame(can_id, data, ts_real=ts, canfd=fd)
        frames = self.assemble(frame)
        if not frames:
            if frames is None and self.emit:
                self.emit({**raw, **header, "orphan": True})
            return

        tid = frame.transfer_key[1]
        event = dict(event="transfer", **header, ts=frames[0].ts_real, tid=tid,
                     can_id=can_id, fd=fd, frames=len(frames))
        if header["type"] is None:
            self.total["unknown_transfers"] += 1
            event["data"] = b"".join(f.bytes[:-1] for f in frames).hex()
        else:
            transfer = transport.Transfer()
            try:
                transfer.from_frames(frames)
                if self.emit or (node and header["type"] == "uavcan.protocol.NodeStatus"):
                    event["fields"] = json_value(transfer.payload)
            except (dronecan.UAVCANException, ValueError, IndexError, AssertionError,
                    TypeError, struct.error, OverflowError) as exc:
                self.total["decode_errors"] += 1
                if self.emit:
                    self.emit({**event, "error": str(exc)[:256],
                               "data": b"".join(f.bytes[:-1] for f in frames).hex()})
                return
            if node and header["type"] == "uavcan.protocol.NodeStatus":
                node["status"] = event["fields"]
        self.total["transfers"] += 1
        if node:
            node["transfers"] += 1
        self.rate(header, event["ts"], tid if header["node"] else None)
        if self.emit:
            self.emit(event)

    def assemble(self, frame):
        # Bound incomplete transfers even if a peer never sets the end bit.
        while self.pending and frame.ts_real - next(iter(self.pending.values()))[-1].ts_real >= _TIMEOUT:
            self.pending.popitem(last=False)
            self.total["incomplete"] += 1
        key = frame.message_id
        frames = self.pending.pop(key, [])
        if frame.start_of_transfer and frames:
            self.total["incomplete"] += 1
            frames = []
        if (not frames and not frame.start_of_transfer or frame.toggle != bool(len(frames) % 2)
                or frames and (frames[0].transfer_key != frame.transfer_key or frames[0].canfd != frame.canfd)
                or len(frames) >= 1024):
            self.total["orphan_frames"] += 1
            self.total["incomplete"] += bool(frames)
            return None
        frames.append(frame)
        if frame.end_of_transfer:
            return frames
        if len(self.pending) >= 512:
            self.pending.popitem(last=False)
            self.total["incomplete"] += 1
        self.pending[key] = frames
        return []

    def rate(self, header, ts, tid):
        if self.args.command in ("stats", "hz"):
            key = tuple(header.items())
            if key not in self.rates:
                self.rates[key] = _Rate()
            self.rates[key].add(ts, tid)

    def report(self, duration):
        result = dict(self.total, duration_s=duration, errors=dict(self.errors))
        result["incomplete"] += len(self.pending)
        if self.args.command == "scan":
            result["nodes"] = [self.nodes[k] for k in sorted(self.nodes) if self.nodes[k]["transfers"]]
        if self.args.command == "stats" and self.bitrate is not None:
            load = None
            if duration > 0 and not self.has_fd and not result["error_frames"]:
                load = 100 * self.classic_bits / (self.bitrate * duration)
            result.update(bitrate=self.bitrate, classic_bits=self.classic_bits,
                          bus_load_lower_bound_pct=load)
        if self.args.command in ("stats", "hz"):
            unit = "frames" if self.args.raw else "transfers"
            result["streams"] = [dict(key, **{unit: rate.count}, **rate.report())
                                 for key, rate in self.rates.items()]
        return result


def run(args, emit):
    """Read through a monotonic deadline. Kernel timestamps are Unix seconds."""
    if not math.isfinite(args.duration) or args.duration <= 0:
        raise ValueError("duration must be positive and finite")
    if not args.iface:
        raise ValueError("specify a SocketCAN interface")
    if args.raw and args.command == "scan":
        raise ValueError("scan requires DroneCAN transfers")
    observer = _Observer(args, emit)
    with socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as sock:
        sock.setsockopt(socket.SOL_CAN_RAW, _RAW_ERR_FILTER, socket.CAN_ERR_MASK)
        sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FD_FRAMES, 1)
        sock.setsockopt(socket.SOL_SOCKET, _TIMESTAMPNS, 1)
        sock.setsockopt(socket.SOL_SOCKET, _RXQ_OVFL, 1)
        sock.bind((args.iface,))
        start = time.monotonic()
        while (remaining := start + args.duration - time.monotonic()) > 0:
            sock.settimeout(remaining)
            try:
                packet, control, _, _ = sock.recvmsg(72, 128)
            except TimeoutError:
                break
            ts = time.time()
            for level, kind, data in control:
                if level == socket.SOL_SOCKET and kind == _TIMESTAMPNS:
                    sec, nsec = struct.unpack("@ll", data)
                    ts = sec + nsec / 1e9
                if level == socket.SOL_SOCKET and kind == _RXQ_OVFL:
                    observer.total["rx_dropped"] = struct.unpack("=I", data)[0]
            if len(packet) not in (16, 72):
                raise ValueError("unexpected SocketCAN packet length")
            identifier, length = struct.unpack_from("=IB", packet)
            observer.frame(identifier, packet[8:8 + length], ts, len(packet) == 72)
    return observer.report(time.monotonic() - start)
