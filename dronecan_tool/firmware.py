"""Offline image decoding and single-node DroneCAN firmware maintenance."""

import base64
from contextlib import ExitStack
import hashlib
import io
import json
from pathlib import Path
import time
import zlib

import dronecan

from .transport import identity, require_uid, rpc

P = dronecan.uavcan.protocol
F = P.file
STATUS = P.NodeStatus()
BLOCK = 256
MAX_IMAGE = 16 * 1024 * 1024


def _load(path, sha256):
    ext = path.suffix.lower()
    if ext not in (".bin", ".hex", ".amj", ".apj", ".px4"):
        raise ValueError("unsupported firmware format")
    data = path.read_bytes()
    address = None
    if ext in (".amj", ".apj", ".px4"):
        doc = json.loads(data)
        field = "hex" if ext == ".amj" else "image"
        if not isinstance(doc, dict) or not isinstance(doc.get(field), str):
            raise ValueError(f"missing firmware field {field}")
        data = base64.b64decode(doc[field], validate=True)
        if field == "image":
            stream = zlib.decompressobj()
            try:
                data = stream.decompress(data, MAX_IMAGE + 1)
            except zlib.error as exc:
                raise ValueError("invalid compressed firmware") from exc
            if not stream.eof or stream.unused_data or doc.get("image_size", len(data)) != len(data):
                raise ValueError("truncated, oversized or inconsistent firmware image")
    if ext in (".hex", ".amj"):
        from intelhex import IntelHex, IntelHexError

        text = data.decode("ascii").rstrip()
        eof = ":00000001FF"
        records = text.upper()
        if not records.endswith(eof) or records.count(eof) != 1:
            raise ValueError("expected one final Intel HEX EOF")
        try:
            image = IntelHex(io.StringIO(text))
        except IntelHexError as exc:
            raise ValueError(f"invalid Intel HEX: {exc}") from exc
        address = image.minaddr()
        if address is None or image.maxaddr() - address >= MAX_IMAGE:
            raise ValueError("empty or oversized Intel HEX image")
        data = image.tobinarray().tobytes()
    if not 0 < len(data) <= MAX_IMAGE:
        raise ValueError("firmware payload must be 1 byte to 16 MiB")
    digest = hashlib.sha256(data).hexdigest()
    if sha256 is not None and digest != sha256:
        raise ValueError("firmware payload SHA-256 mismatch")
    return data, dict(file=str(path), format=ext[1:], size=len(data), sha256=digest,
                      load_address=address)


class _Transfer:
    """Serve only one immutable payload. Retries never advance the high-water mark."""

    def __init__(self, target, data, key):
        self.target = target
        self.data = data
        self.key = key
        self.served = 0
        self.eof = False
        self.started = False

    def allowed(self, event):
        return (event.transfer.source_node_id == self.target
                and bytes(event.request.path.path) == self.key)

    def info(self, event):
        reply = F.GetInfo.Response()
        if self.allowed(event):
            self.started = True
            reply.size = len(self.data)
            reply.entry_type.flags = reply.entry_type.FLAG_FILE | reply.entry_type.FLAG_READABLE
        else:
            reply.error.value = reply.error.NOT_FOUND
        return reply

    def read(self, event):
        reply = F.Read.Response()
        offset = event.request.offset
        if not self.allowed(event):
            reply.error.value = reply.error.NOT_FOUND
        elif offset > self.served:
            reply.error.value = reply.error.INVALID_VALUE
        else:
            self.started = True
            chunk = self.data[offset:offset + BLOCK]
            reply.data = chunk
            self.served = max(self.served, offset + len(chunk))
            # Exact multiples need a final zero-length response.
            self.eof |= len(chunk) < BLOCK
        return reply

    def status(self, event):
        if (event.transfer.source_node_id == self.target
                and event.message.mode == STATUS.MODE_SOFTWARE_UPDATE
                and event.message.health < STATUS.HEALTH_ERROR):
            self.started = True


def _serve(node, transfer, deadline):
    request = F.BeginFirmwareUpdate.Request(
        source_node_id=node.node_id, image_file_remote_path=F.Path(path=transfer.key))
    attempts = 0
    while attempts < 4 and not transfer.started:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            break
        attempts += 1
        reply = rpc(node, transfer.target, request, timeout=min(remaining, 1.0), optional=True)
        if reply is not None:
            if reply.error not in (reply.ERROR_OK, reply.ERROR_IN_PROGRESS):
                raise ValueError(f"node rejected firmware update (status {reply.error})")
            if reply.error == reply.ERROR_IN_PROGRESS:
                break
        # Allow the application to hand off to its bootloader before retrying.
        until = min(deadline, time.monotonic() + 2)
        while not transfer.started and (left := until - time.monotonic()) > 0:
            node.spin(min(0.05, left))
    while not transfer.eof and (left := deadline - time.monotonic()) > 0:
        node.spin(min(0.05, left))
    if not transfer.eof:
        raise TimeoutError(f"transfer unconfirmed, served {transfer.served}/{len(transfer.data)} "
                           "bytes without EOF. Inspect the node before retrying")
    return attempts


def _confirm(node, args, deadline):
    detail = "no operational response"
    while (left := deadline - time.monotonic()) > 0:
        reply = rpc(node, args.node, P.GetNodeInfo.Request(), timeout=min(left, 1.0), optional=True)
        if reply is None:
            continue
        after = identity(reply)
        if after["mode"] == STATUS.MODE_OPERATIONAL:
            require_uid(after, args.uid)
            if args.expect_crc is None or after["image_crc"] == args.expect_crc:
                return after
            detail = f"expected CRC {args.expect_crc}, reported {after['image_crc']}"
        node.spin(min(0.2, max(0, deadline - time.monotonic())))
    raise TimeoutError(f"served EOF but application identity unconfirmed ({detail})")


def run(node, args, before):
    command = args.firmware_command
    if command == "verify":
        if args.uid is not None:
            require_uid(before, args.uid)
        if before["mode"] != STATUS.MODE_OPERATIONAL:
            raise ValueError("node is not operational")
        if not args.expect_crc or before["image_crc"] != args.expect_crc:
            raise ValueError(f"expected CRC {args.expect_crc}, reported {before['image_crc']}")
        return dict(node=args.node, identity=before, image_identity_verified=True)

    data, info = _load(Path(args.file), args.sha256)
    if command == "info":
        return info
    if command != "update" or not args.apply or not args.uid or args.uid == "0" * 32:
        raise ValueError("firmware update requires --apply and a matching nonzero --uid")
    require_uid(before, args.uid)
    # A short opaque name also works on bootloaders with small path buffers.
    transfer = _Transfer(args.node, data, info["sha256"][:7].encode("ascii"))
    deadline = time.monotonic() + args.timeout
    with ExitStack() as cleanup:
        for dtype, callback in ((F.GetInfo, transfer.info), (F.Read, transfer.read),
                                (P.NodeStatus, transfer.status)):
            cleanup.callback(node.add_handler(dtype, callback).remove)
        attempts = _serve(node, transfer, deadline)
        # Keep serving duplicate last reads until the application answers.
        after = _confirm(node, args, deadline)
    return dict(**info, node=args.node, begin_attempts=attempts, bytes_served=transfer.served,
                transfer_complete=True, before=before, after=after,
                reboot_observed=after["uptime_s"] < before["uptime_s"],
                image_identity_verified=args.expect_crc is not None)
