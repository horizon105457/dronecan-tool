import json
import socket
import struct
import unittest
from argparse import Namespace
from copy import copy
from unittest.mock import patch

import dronecan as dc
from dronecan_tool import monitor


def packet(identifier, data, ts=1, fd=False, dropped=0):
    wire = struct.pack("=IB3x64s" if fd else "=IB3x8s", identifier, len(data), bytes(data))
    ancillary = [(socket.SOL_SOCKET, monitor._TIMESTAMPNS,
                  struct.pack("@ll", int(ts), round((ts % 1) * 1e9))),
                 (socket.SOL_SOCKET, monitor._RXQ_OVFL, struct.pack("=I", dropped))]
    return wire, ancillary, 0, ()


def transfer(payload, ts=1, tid=0, node=7, **kwargs):
    tx = dc.transport.Transfer(source_node_id=node, payload=payload, transfer_id=tid, **kwargs)
    return [packet(socket.CAN_EFF_FLAG | f.message_id, f.bytes, ts, f.canfd) for f in tx.to_frames()]


class Receiver:
    """Deliberately has no transmit methods."""
    def __init__(self, packets):
        self.packets = iter(packets)
        self.options = []

    def __enter__(self):
        return self

    def __exit__(self, *args):
        pass

    def bind(self, address):
        self.address = address

    def setsockopt(self, *args):
        self.options.append(args)

    def settimeout(self, duration):
        self.timeout = duration

    def recvmsg(self, size, space):
        try:
            return next(self.packets)
        except StopIteration:
            raise TimeoutError from None


class MonitorTest(unittest.TestCase):
    def observe(self, command, packets, **kwargs):
        args = Namespace(**dict(dict(command=command, iface="vcan42", duration=3, node=None,
                                     type=None, raw=False), **kwargs))
        self.events = []
        receiver = Receiver(packets)
        with patch.object(socket, "socket", return_value=receiver), patch.object(dc.node, "Node") as node:
            result = monitor.run(args, self.events.append)
            node.assert_not_called()
        self.assertEqual(receiver.address, ("vcan42",))
        self.assertIn((socket.SOL_CAN_RAW, 2, socket.CAN_ERR_MASK), receiver.options)
        self.assertTrue(0 < receiver.timeout <= 3)
        json.dumps([self.events, result], allow_nan=False)
        return result

    def test_quiet(self):
        self.assertEqual(self.observe("scan", [])["nodes"], [])
        self.assertEqual(self.observe("stats", [])["streams"], [])
        for invalid in (0, -2, float("nan"), float("inf")):
            with self.assertRaises(ValueError):
                self.observe("hz", [], duration=invalid)

    def test_scan_filters(self):
        status = dc.uavcan.protocol.NodeStatus(health=2, uptime_sec=543)
        packets = transfer(status) + transfer(status, node=11) + transfer(dc.uavcan.equipment.esc.Status())
        for name in ("341", "uavcan.protocol.NodeStatus"):
            result = self.observe("scan", packets, node=7, type=name)
            self.assertEqual(result["matched_frames"], 1)
            self.assertEqual(result["nodes"][0]["status"]["health"], 2)
            self.assertEqual(result["nodes"][0]["node"], 7)

    def test_registry_extension_and_invalid_frame(self):
        alias = copy(dc.uavcan.protocol.NodeStatus)
        alias.full_name, alias.default_dtid = "fixture.Status", 60000
        key = (alias.default_dtid, alias.kind)
        identifier = socket.CAN_EFF_FLAG | (alias.default_dtid << 8) | 7
        packets = [packet(identifier, b"\x40"), packet(identifier, bytes(7) + b"\xc1")]
        self.assertEqual(self.observe("scan", packets[:1])["nodes"], [])
        with patch.dict(dc.DATATYPES, {key: alias}), patch.dict(dc.TYPENAMES, {alias.full_name: alias}):
            result = self.observe("echo", packets, type=alias.full_name)
            self.assertEqual(result["orphan_frames"], 1)
            self.assertEqual(self.events[-1]["type"], alias.full_name)
            self.assertEqual(self.events[-1]["fields"]["health"], 0)

    def test_rate_and_sequence(self):
        packets = []
        for tid, ts in ((31, 1), (0, 1.01), (2, 1.03), (2, 1.06)):
            packets += transfer(dc.uavcan.protocol.NodeStatus(), ts, tid)
        stream, = self.observe("hz", packets)["streams"]
        self.assertEqual(stream["transfers"], 4)
        self.assertEqual(stream["tid_gaps"], 1)
        self.assertEqual(stream["tid_repeats"], 1)
        self.assertAlmostEqual(stream["hz"], 50)
        self.assertAlmostEqual(stream["jitter_ms"], (200 / 3) ** 0.5)

    def test_service_multiframe_and_corrupt_crc(self):
        payload = dc.uavcan.protocol.GetNodeInfo.Response(name=b"test")
        packets = transfer(payload, service_not_message=True, dest_node_id=8)
        result = self.observe("monitor", packets)
        self.assertEqual(result["transfers"], 1)
        self.assertGreater(result["frames"], 1)
        self.assertEqual(self.events[0]["kind"], "response")
        self.assertEqual(self.events[0]["fields"]["name"], list(b"test"))
        stream, = self.observe("hz", packets, raw=True)["streams"]
        self.assertEqual(stream["frames"], len(packets))
        wire, *rest = packets[0]
        packets[0] = (wire[:8] + bytes([wire[8] ^ 1]) + wire[9:], *rest)
        result = self.observe("stats", packets)
        self.assertEqual(result["decode_errors"], 1)
        self.assertEqual(result["transfers"], 0)
        self.assertEqual(self.observe("stats", packets[:-1])["incomplete"], 1)
        self.assertEqual(self.observe("stats", packets[1:])["orphan_frames"], len(packets) - 1)

    def test_unknown_standard_error_and_drops(self):
        packets = [packet(socket.CAN_EFF_FLAG | (60000 << 8) | 9, b"abc\xc3"),
                   packet(0x321, b"abc"), packet(socket.CAN_ERR_FLAG | 64, bytes(8), dropped=4)]
        result = self.observe("echo", packets)
        self.assertEqual(result["unknown_transfers"], 1)
        self.assertEqual(self.events[0]["data"], "616263")
        self.assertEqual(self.events[1]["can_id"], 0x321)
        self.assertEqual(result["errors"], {"bus_off": 1})
        self.assertEqual(result["rx_dropped"], 4)
        self.observe("monitor", packets, raw=True)
        self.assertEqual(self.events[0]["data"], "616263c3")

    def test_fd_nan(self):
        payload = dc.uavcan.equipment.esc.Status(voltage=float("nan"))
        self.observe("echo", transfer(payload, canfd=True))
        self.assertTrue(self.events[0]["fd"])
        self.assertIsNone(self.events[0]["fields"]["voltage"])

    def test_classic_load_includes_unmatched_frames(self):
        packets = [packet(17, b"a"), packet(socket.CAN_RTR_FLAG | 12, bytes(4))]
        packets += transfer(dc.uavcan.protocol.NodeStatus())
        result = self.observe("stats", packets, node=7, bitrate=1_000_000)
        self.assertEqual(result["matched_frames"], 1)
        self.assertEqual(result["classic_bits"], 55 + 47 + 131)
        self.assertAlmostEqual(result["bus_load_lower_bound_pct"] * result["duration_s"],
                               233 / 10000)
        packets.append(packet(17, bytes(16), fd=True))
        self.assertIsNone(self.observe("stats", packets, bitrate=500000)["bus_load_lower_bound_pct"])

    def test_controller_flags(self):
        packets = [packet(socket.CAN_ERR_FLAG | 4, bytes([0, 0x30]) + bytes(6))]
        result = self.observe("stats", packets, bitrate=1_000_000)
        self.assertEqual(result["errors"], {"controller": 1, "rx_passive": 1, "tx_passive": 1})
        self.assertIsNone(result["bus_load_lower_bound_pct"])
