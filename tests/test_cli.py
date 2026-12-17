from collections import deque
from contextlib import redirect_stderr, redirect_stdout
from io import StringIO
import json
from pathlib import Path
import socket
import tempfile
import unittest
from unittest.mock import patch

import dronecan as dc

from dronecan_tool import cli, transport
from .test_firmware import Wire
from .test_monitor import Receiver, transfer

P = dc.uavcan.protocol
UID = bytes(range(16)).hex()


def invoke(*args):
    with redirect_stdout(StringIO()) as out, redirect_stderr(StringIO()) as err:
        rc = cli.main(list(args))
    return rc, out.getvalue(), err.getvalue()


class CLI(unittest.TestCase):
    def test_no_bus_for_invalid_input(self):
        cases = [
            ["info", "3"], ["info", "120", "--local-id", "120"],
            ["param", "set", "3", "gain", "1", "--apply", "--local-id", "120"],
            ["param", "save", "3", "--uid", UID, "--local-id", "120"],
            ["firmware", "update", "3", "absent.bin", "--local-id", "120", "--apply"],
            ["restart", "3", "--local-id", "120", "--apply", "--uid", "0"*32],
            ["stats", "--duration", "nan"], ["monitor", "--json"],
            ["param", "list", "3", "--local-id", "120", "--am32-keepalive", "1"],
        ]
        with patch.object(transport, "connect") as client, patch.object(socket, "socket") as sock:
            for argv in cases:
                rc, out, err = invoke("--json", *argv)
                self.assertEqual((rc, out, json.loads(err)["exit_code"]), (2, "", 2), argv)
            client.assert_not_called()
            sock.assert_not_called()

    def test_local_image(self):
        with tempfile.TemporaryDirectory() as tmp, patch.object(transport, "connect") as client:
            data = Path(tmp) / "fixture.bin"
            data.write_bytes(b"sample")
            rc, out, err = invoke("firmware", "info", str(data), "--json")
            self.assertEqual((rc, json.loads(out)["size"], err), (0, 6, ""))
            client.assert_not_called()

    def test_stream_and_summary(self):
        packet = transfer(P.NodeStatus(uptime_sec=14))
        with patch.object(socket, "socket", return_value=Receiver(packet)):
            rc, out, err = invoke("--iface", "vcan1", "echo", "341", "--jsonl")
        event, summary = map(json.loads, out.splitlines())
        self.assertEqual((rc, err, event["fields"]["uptime_sec"]), (0, "", 14))
        self.assertEqual((summary["event"], summary["iface"]), ("summary", "vcan1"))

    def test_scan_table(self):
        with patch.object(socket, "socket", return_value=Receiver(transfer(P.NodeStatus()))):
            rc, out, err = invoke("scan")
        self.assertEqual((rc, err), (0, ""))
        self.assertIn("NODE", out)

    def test_node_restart_identity_and_isolation(self):
        a, b = deque(), deque()
        info = P.GetNodeInfo.Response(name="org.example.sensor")
        info.hardware_version.unique_id = bytes.fromhex(UID)
        peer = dc.node.Node(Wire(a, b), node_id=42, mode=0, node_info=info,
                            catch_handler_exceptions=False)
        self.addCleanup(peer.close)
        restarts = []
        def on_restart(e):
            restarts.append(e.request.magic_number)
            return P.RestartNode.Response(ok=True)
        peer.add_handler(P.RestartNode, on_restart)
        # Each invocation uses a fresh local ID for the independent RPC streams.
        with patch.object(dc.driver, "SocketCAN", side_effect=lambda _: Wire(b, a, peer)):
            rc, out, err = invoke("--local-id", "124", "info", "42", "--json")
            self.assertEqual((rc, err, json.loads(out)["uid"]), (0, "", UID))
            rc, out, err = invoke("--local-id", "122", "restart", "42", "--uid",
                                  "f"*32, "--apply", "--json")
            self.assertEqual((rc, out, restarts), (5, "", []))
            rc, out, err = invoke("--local-id", "123", "restart", "42", "--uid", UID,
                                  "--apply", "--json")
            self.assertEqual((rc, err, restarts), (0, "", [P.RestartNode.Request().MAGIC_NUMBER]))
            self.assertTrue(json.loads(out)["restart_acknowledged"])

    def test_am32_keepalive_opt_in_only(self):
        from dronecan_tool.devices import am32
        from unittest.mock import Mock

        node = Mock()
        info = {"name": "com.vimdrones.esc_nano#M1", "uid": UID}
        with self.assertRaises(ValueError):
            with am32.keepalive(node, 42, dict(info, name="org.example.sensor"), UID, 0):
                self.fail("non-AM32 target accepted")
        node.broadcast.assert_not_called()
        reply = P.GetNodeInfo.Response(name=info["name"])
        reply.hardware_version.unique_id = bytes.fromhex(UID)
        with patch.object(am32, "rpc", return_value=reply):
            with am32.keepalive(node, 42, info, UID, 1):
                zero = node.broadcast.call_args.args[0]
                self.assertEqual(list(zero.rpm), [0, 0])
        node.periodic.return_value.remove.assert_called_once()

    def test_no_keepalive_and_binary_parameter_over_memory_bus(self):
        a, b = deque(), deque()
        info = P.GetNodeInfo.Response(name="org.example.sensor")
        info.hardware_version.unique_id = bytes.fromhex(UID)
        peer = dc.node.Node(Wire(a, b), node_id=42, mode=0, node_info=info,
                            catch_handler_exceptions=False)
        self.addCleanup(peer.close)
        rpm = []
        peer.add_handler(dc.uavcan.equipment.esc.RPMCommand, rpm.append)
        def get_param(event):
            reply = P.param.GetSet.Response(name=bytes(event.request.name))
            reply.value.string_value = bytes([255]) * 128
            return reply
        peer.add_handler(P.param.GetSet, get_param)
        with patch.object(dc.driver, "SocketCAN", return_value=Wire(b, a, peer)):
            rc, out, err = invoke("param", "get", "42", "BINARY", "--local-id", "120", "--json")
        self.assertEqual((rc, err, rpm), (0, "", []))
        self.assertEqual(json.loads(out)["value"], {"hex": "ff"*128})
