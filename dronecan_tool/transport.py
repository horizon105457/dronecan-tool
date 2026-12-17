"""Active DroneCAN requests. Passive observations never construct a node."""
from contextlib import contextmanager
import time

import dronecan as dc


@contextmanager
def connect(iface, local_id):
    driver = dc.driver.SocketCAN(iface)
    try:
        node = dc.node.Node(driver, node_id=local_id, catch_handler_exceptions=False,
                            node_info=dc.uavcan.protocol.GetNodeInfo.Response(
                                name="org.dronecan_tool.cli"))
    except BaseException:
        driver.close()
        raise
    try:
        yield node
    finally:
        node.close()


def rpc(node, target, request, *, timeout=1.0, optional=False):
    """Run a single request. Never implicitly retry a potentially effective write."""
    replies = []
    node.request(request, target, replies.append, timeout=timeout)
    end = time.monotonic() + timeout
    while not replies:
        left = end - time.monotonic()
        if left <= 0:
            break
        node.spin(min(0.01, left))
    if replies and replies[0] is not None:
        return replies[0].response
    if not optional:
        raise TimeoutError(f"no response from node {target}; any requested write is unconfirmed")
    return None


def identity(reply):
    sw, hw, status = reply.software_version, reply.hardware_version, reply.status
    return dict(uid=bytes(hw.unique_id).hex(), name=bytes(reply.name).decode(errors="replace"),
                version=f"{sw.major}.{sw.minor}", hardware_version=f"{hw.major}.{hw.minor}",
                mode=int(status.mode), health=int(status.health), uptime_s=int(status.uptime_sec),
                commit=f"{sw.vcs_commit:08x}" if sw.optional_field_flags & 1 else None,
                image_crc=f"{sw.image_crc:016x}" if sw.optional_field_flags & 2 else None)


def require_uid(info, expected):
    if not expected or expected == "0" * 32 or info["uid"] != expected:
        raise ValueError("target UID does not match a nonzero expected UID")


def get_info(node, target):
    return identity(rpc(node, target, dc.uavcan.protocol.GetNodeInfo.Request()))


def restart(node, target):
    req = dc.uavcan.protocol.RestartNode.Request()
    req.magic_number = req.MAGIC_NUMBER
    if not rpc(node, target, req).ok:
        raise RuntimeError("node rejected restart")
    return {"node": target, "restart_acknowledged": True}
