"""Explicit AM32 compatibility for a single isolated ESC."""
from contextlib import contextmanager
import time

import dronecan as dc

from ..transport import identity, require_uid, rpc


@contextmanager
def keepalive(node, target, before, uid, slot):
    require_uid(before, uid)
    if not before["name"].lower().startswith(("am32_bootloader", "com.vimdrones.esc_nano")):
        raise ValueError("AM32 keepalive requires a recognized AM32 bootloader or Nano application")
    zero = dc.uavcan.equipment.esc.RPMCommand(rpm=[0] * (slot + 1))
    node.broadcast(zero)
    timer = node.periodic(0.05, lambda: node.broadcast(zero))
    try:
        end = time.monotonic() + 4
        while time.monotonic() < end:
            reply = rpc(node, target, dc.uavcan.protocol.GetNodeInfo.Request(),
                        timeout=0.4, optional=True)
            if reply is not None:
                current = identity(reply)
                require_uid(current, uid)
                if current["mode"] == 0 and not current["name"].upper().startswith("AM32_BOOTLOADER"):
                    break
            node.spin(0.05)
        else:
            raise TimeoutError("AM32 application did not become operational")
        yield
    finally:
        timer.remove()
