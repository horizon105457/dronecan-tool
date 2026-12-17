"""Offline parameter tests with real DroneCAN transfer encoding."""

import json
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import mock_open, patch

import dronecan

from dronecan_tool import params

P = dronecan.uavcan.protocol.param


def wire(payload, request):
    transfer = dronecan.transport.Transfer(
        source_node_id=100 if request else 42, dest_node_id=42 if request else 100,
        payload=payload, service_not_message=True, request_not_response=request)
    decoded = dronecan.transport.Transfer()
    decoded.from_frames(transfer.to_frames())
    return decoded.payload


class Parameters(unittest.TestCase):
    def setUp(self):
        self.values = dict(count=P.Value(integer_value=3), enabled=P.Value(boolean_value=False),
                           gain=P.Value(real_value=1), label=P.Value(string_value=b"\xff\x00"))
        self.writes = []
        self.saves = []
        self.ignore = None
        self.timeout = None
        self.save_ok = True
        self.coupled = False

    def request(self, request, target, callback, timeout):
        self.assertEqual(target, 42)
        req = wire(request, True)
        if hasattr(req, "opcode"):
            self.saves.append(req.opcode)
            reply = P.ExecuteOpcode.Response(ok=self.save_ok)
        else:
            name = bytes(req.name).decode()
            if not name and req.index < len(self.values):
                name = list(self.values)[req.index]
            reply = P.GetSet.Response()
            if name in self.values:
                reply.name = name
                if name == "count":
                    reply.min_value.integer_value = 0
                    reply.max_value.integer_value = 5
                if dronecan.get_active_union_field(req.value) != "empty":
                    self.writes.append(name)
                    if name == self.timeout:
                        callback(None)
                        return
                    if name != self.ignore:
                        self.values[name] = req.value
                    if self.coupled and name == "count":
                        self.values["gain"] = P.Value(real_value=2.0)
                    reply.value = req.value
                else:
                    reply.value = self.values[name]
        callback(SimpleNamespace(response=wire(reply, False)))

    def cli(self, command, **args):
        result = params.run(self, SimpleNamespace(node=42, param_command=command, **args))
        json.dumps(result, allow_nan=False)
        return result

    def batch(self, *rows):
        data = json.dumps({"parameters": [dict(name=n, type=t, value=v) for n, t, v in rows]})
        with patch.object(Path, "read_text", return_value=data):
            return self.cli("import", file="input.json", apply=True)

    def test_list_get_and_missing(self):
        rows = self.cli("list")
        self.assertEqual([r["name"] for r in rows], list(self.values))
        self.assertEqual(rows[0]["min"], 0)
        self.assertIs(rows[1]["value"], False)
        self.assertEqual(self.cli("get", name="label")["value"], {"hex": "ff00"})
        for name in ("unknown", "", "a" * 93, None):
            with self.assertRaises(ValueError):
                self.cli("get", name=name)

    def test_wire_values_and_readback(self):
        for value in ("", "\u4e2d\0", {"hex": "ff0000"}, {"hex": "ff" * 128}):
            row = self.cli("set", name="label", value=json.dumps(value), apply=True)
            self.assertEqual(row["value"], value)
        self.assertAlmostEqual(self.cli("set", name="gain", value="0.1", apply=True)["value"], 0.1)
        self.ignore = "enabled"
        with self.assertRaisesRegex(RuntimeError, "readback"):
            self.cli("set", name="enabled", value="true", apply=True)
        self.assertEqual(self.saves, [])

    def test_reject_invalid_values_without_writes(self):
        for name, values in {
            "count": ["true", "3.0", "6", "-1", str(1 << 63)],
            "enabled": ["1", "null", '"true"'],
            "gain": ["false", "NaN", "Infinity", "1e100"],
            "label": ['{"hex":"f"}', "false", json.dumps("\u4e2d" * 43)],
        }.items():
            for value in values:
                with self.subTest(name=name, value=value), self.assertRaises(ValueError):
                    self.cli("set", name=name, value=value, apply=True)
        self.assertEqual(self.writes, [])

    def test_apply_and_explicit_save(self):
        for command in ("set", "save"):
            with self.assertRaisesRegex(ValueError, "--apply"):
                self.cli(command)
        self.assertEqual(self.saves, [])
        self.assertTrue(self.cli("save", apply=True)["save_acknowledged"])
        self.save_ok = False
        with self.assertRaisesRegex(ValueError, "rejected"):
            self.cli("save", apply=True)
        self.assertEqual(self.saves, [0, 0])

    def test_yaml_json_export_diff_and_restore(self):
        for path in ("params.yaml", "params.json"):
            with self.subTest(path=path), patch.object(Path, "open", mock_open()) as stream:
                self.assertEqual(self.cli("export", output=path)["count"], len(self.values))
                stream.assert_called_once_with("x", encoding="utf-8")
                text = stream().write.call_args.args[0]
                self.assertIn("ff00", text)
            self.values["label"] = P.Value(string_value="other")
            self.writes.clear()
            with patch.object(Path, "read_text", return_value=text):
                diff = self.cli("diff", file=path)
                self.assertEqual(diff, self.cli("import", file=path, apply=False))
                self.assertEqual(diff["changes"][0]["after"], {"hex": "ff00"})
                self.assertEqual(self.writes, [])
                self.assertEqual(self.cli("import", file=path, apply=True)["confirmed"], ["label"])
                self.assertEqual(self.writes, ["label"])
                self.assertEqual(bytes(self.values["label"].string_value), b"\xff\x00")
                self.assertEqual(self.cli("diff", file=path)["changes"], [])
                self.assertEqual(self.saves, [])

    def test_validate_whole_batch_first(self):
        for bad in (("count", "integer_value", 6), ("count", "real_value", 4.0),
                    ("missing", "integer_value", 1), ("enabled", "boolean_value", False)):
            with self.assertRaises(ValueError):
                self.batch(("enabled", "boolean_value", True), bad)
        for ext in ("yaml", "json"):
            with patch.object(Path, "read_text", return_value='{"parameters":[],"parameters":[]}'):
                with self.assertRaisesRegex(ValueError, "duplicate"):
                    self.cli("import", file="input." + ext, apply=True)
        self.assertEqual(self.writes, [])

    def test_partial_timeout_stops_without_retry_or_save(self):
        self.timeout = "enabled"
        with self.assertRaisesRegex(TimeoutError, r"confirmed=\['count'\], unconfirmed='enabled'"):
            self.batch(("count", "integer_value", 4), ("enabled", "boolean_value", True),
                       ("gain", "real_value", 1.5))
        self.assertEqual(self.writes, ["count", "enabled"])
        self.assertEqual(self.saves, [])

    def test_import_rechecks_after_earlier_writes(self):
        self.coupled = True
        with self.assertRaisesRegex(RuntimeError, r"confirmed=\['count'\], not attempted='gain'"):
            self.batch(("count", "integer_value", 4), ("gain", "real_value", 1.5))
        self.assertEqual(self.writes, ["count"])
        self.assertEqual(self.values["gain"].real_value, 2.0)
