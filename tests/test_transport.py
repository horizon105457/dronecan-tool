"""Active requests on a mixed bus, using only synthetic CAN frames."""
from collections import deque
from contextlib import ExitStack
from unittest import TestCase
from unittest.mock import patch

import dronecan as dc
from dronecan.driver.common import CANFrame

from dronecan_tool import transport
from .test_firmware import Wire


P = dc.uavcan.protocol


def frame(can_id, data):
    return CANFrame(can_id, bytearray(data), extended=True)


class MixedBus(TestCase):
    def setUp(self):
        self.incoming = deque()
        driver = Wire(deque(), self.incoming)
        stack = ExitStack()
        self.addCleanup(stack.close)
        with patch.object(dc.driver, "SocketCAN", return_value=driver):
            self.node = stack.enter_context(transport.connect("vcan0", 120))

    def response(self):
        reply = P.GetNodeInfo.Response(name="org.example.sensor")
        transfer = dc.transport.Transfer(source_node_id=42, dest_node_id=120,
                                         service_not_message=True, payload=reply)
        return [frame(f.message_id, f.bytes) for f in transfer.to_frames()]

    def test_unknown_broadcast_during_multiframe_response(self):
        frames = self.response()
        self.assertGreater(len(frames), 1)
        self.incoming.append(frames[0])
        self.incoming.append(frame((60000 << 8) | 42, b"abc\xc0"))
        self.incoming.extend(frames[1:])
        self.assertEqual(transport.get_info(self.node, 42)["name"], "org.example.sensor")

    def test_unknown_service_and_fragmented_message(self):
        for request in (0, 1):
            identifier = (250 << 16) | (request << 15) | (120 << 8) | 0x80 | 42
            self.incoming.append(frame(identifier, b"\xc1"))
        for data in (b"1234567\x80", b"89\x60"):
            self.incoming.append(frame((60000 << 8) | 7, data))
        self.incoming.extend(self.response())
        self.assertEqual(transport.get_info(self.node, 42)["name"], "org.example.sensor")

    def test_unknown_traffic_does_not_replace_a_missing_reply(self):
        self.incoming.extend(frame((60000 << 8) | 42, b"\xc0") for _ in range(20))
        with self.assertRaises(TimeoutError):
            transport.rpc(self.node, 42, P.GetNodeInfo.Request(), timeout=0.02)

    def test_known_status_and_reply_survive_unknown_broadcast(self):
        seen = []
        self.node.add_handler(P.NodeStatus, lambda event: seen.append(event.message.uptime_sec))
        status = dc.transport.Transfer(source_node_id=42, payload=P.NodeStatus(uptime_sec=17))
        # Message 11 is unknown even though service 11 (GetSet) is registered.
        self.incoming.append(frame((11 << 8) | 42, b"abc\xc0"))
        self.incoming.extend(frame(f.message_id, f.bytes) for f in status.to_frames())
        self.incoming.extend(self.response())
        transport.get_info(self.node, 42)
        self.assertEqual(seen, [17])

    def test_corrupted_known_reply_remains_an_error(self):
        frames = self.response()
        frames[0].data[0] ^= 1
        self.incoming.extend(frames)
        with self.assertRaisesRegex(dc.transport.TransferError, "CRC mismatch"):
            transport.get_info(self.node, 42)
