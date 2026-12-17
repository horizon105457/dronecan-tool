"""Named DroneCAN parameter access and typed batch updates with explicit SAVE."""

import json
import math
import struct
from pathlib import Path

import dronecan
import yaml

from .transport import rpc

PARAM = dronecan.uavcan.protocol.param


def _decode(union):
    kind = dronecan.get_active_union_field(union)
    if kind in (None, "empty"):
        return None
    value = getattr(union, kind)
    if kind == "string_value":
        raw = bytes(value)
        try:
            return raw.decode("utf-8")
        except UnicodeDecodeError:
            return {"hex": raw.hex()}
    if kind == "boolean_value":
        return bool(value)
    if kind == "real_value" and not math.isfinite(value):
        raise ValueError("node returned a non-finite real parameter")
    return value


def _encode(row, value):
    """Validate against the actual node and convert to its wire type."""
    name, kind = row["name"], row["type"]
    if kind == "string_value":
        if isinstance(value, dict) and set(value) == {"hex"} and isinstance(value["hex"], str):
            value = bytes.fromhex(value["hex"])
        elif isinstance(value, str):
            value = value.encode("utf-8")
        else:
            raise ValueError(f"{name}: expected a string or a hex object")
        if len(value) > 128:
            raise ValueError(f"{name}: exceeds 128 bytes")
    elif kind == "integer_value" and type(value) is int:
        if not -(1 << 63) <= value < (1 << 63):
            raise ValueError(f"{name}: exceeds int64")
    elif kind == "real_value" and type(value) in (float, int):
        try:
            value = struct.unpack("<f", struct.pack("<f", value))[0]
        except (OverflowError, struct.error) as exc:
            raise ValueError(f"{name}: exceeds float32") from exc
        if not math.isfinite(value):
            raise ValueError(f"{name}: expected a finite float32")
    elif not (kind == "boolean_value" and type(value) is bool):
        raise ValueError(f"{name}: expected {kind}")
    if kind in ("integer_value", "real_value"):
        if row["min"] is not None and value < row["min"]:
            raise ValueError(f"{name}: below minimum {row['min']}")
        if row["max"] is not None and value > row["max"]:
            raise ValueError(f"{name}: above maximum {row['max']}")
    return PARAM.Value(**{kind: value})


def _get(node, target, name=None, *, index=None, update=None):
    if index is None and (not isinstance(name, str) or not 1 <= len(name.encode()) <= 92):
        raise ValueError("parameter name must fit 1..92 UTF-8 bytes")
    request = PARAM.GetSet.Request(index=index or 0, name=name or "")
    if update is not None:
        request.value = update
    result = rpc(node, target, request)
    actual = bytes(result.name).decode("utf-8")
    value = _decode(result.value)
    if name is None and (not actual or value is None):
        return None
    if name is not None and (actual != name or value is None):
        raise ValueError(f"parameter not found or mismatched response: {name!r}")
    return dict(name=actual, type=dronecan.get_active_union_field(result.value),
                value=value, default=_decode(result.default_value),
                min=_decode(result.min_value), max=_decode(result.max_value))


def _list(node, target):
    rows = {}
    for index in range(1 << 13):
        row = _get(node, target, index=index)
        if row is None:
            return list(rows.values())
        if row["name"] in rows:
            raise ValueError(f"duplicate parameter from node: {row['name']!r}")
        rows[row["name"]] = row
    raise ValueError("parameter enumeration did not terminate")


def _failure(exc, confirmed, status, name):
    error = TimeoutError if isinstance(exc, TimeoutError) else RuntimeError
    return error(f"confirmed={confirmed!r}, {status}={name!r}: {exc}")


def _write(node, target, row, update, confirmed):
    name = row["name"]
    try:
        reply = _get(node, target, name, update=update)
        after = _get(node, target, name)
        for result in (reply, after):
            if result["type"] != row["type"] or result["value"] != _decode(update):
                raise ValueError("write response or readback mismatch")
        return after
    except Exception as exc:
        raise _failure(exc, confirmed, "unconfirmed", name) from exc


def _unique(pairs):
    result = {}
    for key, value in pairs:
        if not isinstance(key, str) or key in result:
            raise ValueError(f"invalid or duplicate key: {key!r}")
        result[key] = value
    return result


class _Loader(yaml.SafeLoader):
    def construct_mapping(self, node, deep=False):
        return _unique(self.construct_pairs(node, deep=deep))


def _is_json(path):
    ext = path.suffix.lower()
    if ext not in (".json", ".yaml", ".yml"):
        raise ValueError("parameter file needs .json, .yaml or .yml")
    return ext == ".json"


def _load(path):
    if _is_json(path):
        doc = json.loads(path.read_text(encoding="utf-8"), object_pairs_hook=_unique)
    else:
        try:
            doc = yaml.load(path.read_text(encoding="utf-8"), Loader=_Loader)
        except yaml.YAMLError as exc:
            raise ValueError(f"invalid parameter YAML: {exc}") from exc
    if (not isinstance(doc, dict) or set(doc) != {"parameters"}
            or not isinstance(doc["parameters"], list)):
        raise ValueError("expected a parameters list")
    seen = set()
    for item in doc["parameters"]:
        if not isinstance(item, dict) or set(item) != {"name", "type", "value"}:
            raise ValueError("each parameter requires exactly name, type and value")
        name = item["name"]
        if not isinstance(name, str) or name in seen:
            raise ValueError(f"invalid or duplicate parameter: {name!r}")
        seen.add(name)
    return doc["parameters"]


def run(node, args):
    command, target = args.param_command, args.node
    apply = getattr(args, "apply", False) is True
    if command in ("set", "save") and not apply:
        raise ValueError(f"param {command} requires --apply")
    if command == "save":
        request = PARAM.ExecuteOpcode.Request()
        request.opcode = request.OPCODE_SAVE
        reply = rpc(node, target, request)
        if not reply.ok:
            raise ValueError(f"node rejected parameter save: {reply.argument}")
        return {"save_acknowledged": True}
    if command == "list":
        return _list(node, target)
    if command in ("get", "set"):
        row = _get(node, target, args.name)
        if command == "get":
            return row
        update = _encode(row, json.loads(args.value, object_pairs_hook=_unique))
        return _write(node, target, row, update, [])
    if command == "export":
        path = Path(args.output)
        as_json = _is_json(path)
        rows = _list(node, target)
        doc = {"parameters": [{k: row[k] for k in ("name", "type", "value")} for row in rows]}
        text = json.dumps(doc, indent=2) + "\n" if as_json else yaml.safe_dump(doc, sort_keys=False)
        with path.open("x", encoding="utf-8") as stream:
            stream.write(text)
        return {"output": str(path), "count": len(rows)}
    if command not in ("diff", "import"):
        raise ValueError(f"unknown parameter command: {command}")

    # Validate the entire file against the node before the first write.
    changes, confirmed = [], []
    for item in _load(Path(args.file)):
        row = _get(node, target, item["name"])
        if item["type"] != row["type"]:
            raise ValueError(f"{row['name']}: expected {row['type']}")
        desired = _decode(_encode(row, item["value"]))
        if desired != row["value"]:
            changes.append(dict(name=row["name"], type=row["type"],
                                before=row["value"], after=desired))
    if command == "import" and apply:
        for change in changes:
            name = change["name"]
            try:
                row = _get(node, target, name)
                if row["type"] != change["type"] or row["value"] != change["before"]:
                    raise ValueError("parameter changed during import")
                update = _encode(row, change["after"])
            except Exception as exc:
                raise _failure(exc, confirmed, "not attempted", name) from exc
            _write(node, target, row, update, confirmed)
            confirmed.append(name)
    return {"changes": changes, "confirmed": confirmed}
