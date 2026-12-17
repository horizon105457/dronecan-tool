import base64
from collections import deque
import hashlib
import json
from pathlib import Path
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import zlib

from dronecan.driver.common import AbstractDriver
from dronecan.node import Node

from dronecan_tool import firmware as fw

P, F = fw.P, fw.F
UID = "ab" * 16
CRC = "0000000000001234"
BEFORE = dict(mode=0, uid=UID, uptime_s=50, image_crc=CRC)


def arguments(command, **options):
    defaults = dict(file="firmware.bin", sha256=None, uid=UID, node=42, timeout=1.0,
                    expect_crc=CRC, apply=True)
    return SimpleNamespace(firmware_command=command, **(defaults | options))


class Images(unittest.TestCase):
    def test_payload_digest(self):
        payload = bytes([1, 2, 3])
        intel = b":03000000010203F7\n:00000001FF\n"
        compressed = json.dumps({"image": base64.b64encode(zlib.compress(payload)).decode(),
                                 "image_size": 3}).encode()
        amj = json.dumps({"hex": base64.b64encode(intel).decode()}).encode()
        for ext, raw in (("bin", payload), ("hex", intel), ("amj", amj),
                         ("apj", compressed), ("px4", compressed)):
            with self.subTest(ext=ext), patch.object(Path, "read_bytes", return_value=raw):
                args = arguments("info", file="test." + ext, sha256=hashlib.sha256(payload).hexdigest())
                result = fw.run(None, args, None)
                self.assertEqual(result["size"], 3)
                self.assertEqual(result["sha256"], args.sha256)
                self.assertEqual(result["load_address"], 0 if ext in ("amj", "hex") else None)

    def test_reject_invalid_images(self):
        for ext, raw in (("bin", b""), ("txt", b"abc"), ("hex", b":03000000010203F7"),
                         ("hex", b":00000001FF"), ("apj", b'{"image":"AAAA"}'),
                         ("amj", b'{"hex":"!!"}'), ("px4", b"{}")):
            with self.subTest(ext=ext), patch.object(Path, "read_bytes", return_value=raw):
                with self.assertRaises(ValueError):
                    fw.run(None, arguments("info", file="f." + ext), None)

    @patch.object(Path, "read_bytes", return_value=b"data")
    def test_checks_before_begin(self, _):
        for options in (dict(uid=None), dict(uid="00" * 16), dict(uid="01" * 16),
                        dict(apply=False), dict(sha256="00" * 32)):
            with self.subTest(options=options), self.assertRaises(ValueError):
                fw.run(None, arguments("update", **options), BEFORE)

    def test_verify(self):
        args = arguments("verify")
        self.assertTrue(fw.run(None, args, BEFORE)["image_identity_verified"])
        for change in (dict(image_crc=None), dict(image_crc="00" * 8), dict(mode=3), dict(uid="cd" * 16)):
            with self.subTest(change=change), self.assertRaises(ValueError):
                fw.run(None, args, BEFORE | change)


class Wire(AbstractDriver):
    """Deliver actual CAN frames between two nodes in a single event loop."""

    def __init__(self, outgoing, incoming, peer=None):
        super().__init__()
        self.outgoing, self.incoming, self.peer = outgoing, incoming, peer

    def send_frame(self, frame):
        self.outgoing.append(frame)

    def receive(self, timeout):
        if self.peer:
            self.peer.spin(0)
        if self.incoming:
            return self.incoming.popleft()
        if timeout:
            time.sleep(timeout)

    def close(self):
        pass


class Update(unittest.TestCase):
    def setUp(self):
        a, b = deque(), deque()
        self.info = P.GetNodeInfo.Response(name="org.test.node")
        self.info.hardware_version.unique_id = bytes.fromhex(UID)
        self.peer = Node(Wire(a, b), node_id=42, mode=0, node_info=self.info,
                         catch_handler_exceptions=False)
        self.client = Node(Wire(b, a, self.peer), node_id=120, catch_handler_exceptions=False)
        self.addCleanup(self.client.close)
        self.addCleanup(self.peer.close)

    def test_duplicate_blocks_and_exact_eof(self):
        image = bytes(range(256)) + bytes(reversed(range(256)))
        offsets = deque([0, 0, 256, 0, 512, 512])
        received = []

        def begin(event):
            path = event.request.image_file_remote_path
            self.assertEqual(len(path.path), 7)
            self.assertEqual(event.request.source_node_id, 120)
            self.peer.mode = 3

            def next_read(reply):
                self.assertEqual(reply.response.error.value, 0)
                received.append(bytes(reply.response.data))
                if offsets:
                    self.peer.request(F.Read.Request(offset=offsets.popleft(), path=path), 120, next_read)
                else:
                    self.peer.mode = 0
                    self.info.software_version.optional_field_flags = 2
                    self.info.software_version.image_crc = int(CRC, 16)

            self.peer.request(F.Read.Request(offset=offsets.popleft(), path=path), 120, next_read)
            return F.BeginFirmwareUpdate.Response(error=0)

        self.peer.add_handler(F.BeginFirmwareUpdate, begin)
        with patch.object(Path, "read_bytes", return_value=image):
            result = fw.run(self.client, arguments("update"), BEFORE)
        self.assertEqual(received, [image[:256], image[:256], image[256:], image[:256], b"", b""])
        self.assertEqual(result["bytes_served"], len(image))
        self.assertEqual(result["begin_attempts"], 1)
        self.assertTrue(result["reboot_observed"])
        self.assertTrue(result["image_identity_verified"])
        json.dumps(result)

    @patch.object(Path, "read_bytes", return_value=b"abc")
    def test_eof_alone_does_not_prove_reboot_or_image_identity(self, _):
        def begin(event):
            request = F.Read.Request(path=event.request.image_file_remote_path)
            self.peer.request(request, 120, lambda e: None)
            return F.BeginFirmwareUpdate.Response(error=0)

        self.peer.add_handler(F.BeginFirmwareUpdate, begin)
        result = fw.run(self.client, arguments("update", expect_crc=None), BEFORE | dict(uptime_s=0))
        self.assertTrue(result["transfer_complete"])
        self.assertFalse(result["reboot_observed"])
        self.assertFalse(result["image_identity_verified"])

    def test_restricted_reads_and_no_skips(self):
        transfer = fw._Transfer(42, b"abc", b"test")
        event = SimpleNamespace(transfer=SimpleNamespace(source_node_id=43),
                                request=F.Read.Request(path=F.Path(path="test")))
        self.assertEqual(transfer.read(event).error.value, F.Error().NOT_FOUND)
        event.transfer.source_node_id = 42
        self.assertEqual(transfer.info(event).size, 3)
        event.request.path.path = b"\xff"
        self.assertEqual(transfer.read(event).error.value, F.Error().NOT_FOUND)
        event.request.path.path = b"test"
        event.request.offset = 3
        self.assertEqual(transfer.read(event).error.value, F.Error().INVALID_VALUE)
        self.assertFalse(transfer.eof)
        event.request.offset = 0
        self.assertEqual(bytes(transfer.read(event).data), b"abc")
        self.assertTrue(transfer.eof)

    @patch.object(Path, "read_bytes", return_value=b"abc")
    def test_begin_without_transfer(self, _):
        self.peer.add_handler(F.BeginFirmwareUpdate, lambda e: F.BeginFirmwareUpdate.Response(error=0))
        with self.assertRaisesRegex(TimeoutError, "without EOF"):
            fw.run(self.client, arguments("update", timeout=0.05), BEFORE)

    @patch.object(Path, "read_bytes", return_value=b"abc")
    def test_explicit_rejection_stops_immediately(self, _):
        calls = []

        def reject(event):
            calls.append(event.transfer.source_node_id)
            return F.BeginFirmwareUpdate.Response(error=1)

        self.peer.add_handler(F.BeginFirmwareUpdate, reject)
        with self.assertRaisesRegex(ValueError, "rejected"):
            fw.run(self.client, arguments("update"), BEFORE)
        self.assertEqual(calls, [120])

    def test_lost_begin_reply_retries_until_first_read(self):
        transfer = fw._Transfer(42, b"abc", b"test")
        calls = []
        now = 0

        def spin(duration):
            nonlocal now
            now += duration

        def no_reply(node, target, request, **options):
            calls.append(target)
            if len(calls) == 2:
                transfer.read(SimpleNamespace(transfer=SimpleNamespace(source_node_id=42),
                                              request=F.Read.Request(path=request.image_file_remote_path)))

        node = SimpleNamespace(node_id=120, spin=spin)
        with patch.object(fw, "time", SimpleNamespace(monotonic=lambda: now)), \
                patch.object(fw, "rpc", no_reply):
            self.assertEqual(fw._serve(node, transfer, 10), 2)
        self.assertEqual(calls, [42, 42])

    def test_confirmation_requires_uid_and_expected_crc(self):
        args = arguments("update")
        with self.assertRaisesRegex(TimeoutError, "expected CRC"):
            fw._confirm(self.client, args, time.monotonic() + 0.05)
        args.expect_crc = None
        self.assertEqual(fw._confirm(self.client, args, time.monotonic() + 0.1)["uid"], UID)
        self.info.hardware_version.unique_id = bytes(16)
        with self.assertRaisesRegex(ValueError, "UID"):
            fw._confirm(self.client, args, time.monotonic() + 0.1)
