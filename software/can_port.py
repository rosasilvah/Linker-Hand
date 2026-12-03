# -*- coding: utf-8 -*-
"""
CAN bus opening for platforms without SocketCAN (macOS, and Windows with an slcan adapter).

Linux keeps the original path (SocketCAN `can0`, created by tools/can0_restart.sh).
On macOS there is no SocketCAN, so we talk to the USB-CAN adapter directly through
python-can's `slcan` interface over its USB serial port (CANable2 / RH02 PRO with
slcan firmware appear as /dev/cu.usbmodem*; no driver and no sudo needed).

`can:` in hand_config.yaml, interpreted on macOS:
    can0 / auto / ""          -> auto-detect the adapter's serial port
    /dev/cu.usbmodemXXXX      -> use that serial port (slcan)
    slcan:/dev/cu.usbmodemXXX -> same, explicit
"""
import glob
import sys
from typing import List, Tuple

# CANable / CANable2 (slcan firmware), also used by Jhoinrch RH02 PRO
KNOWN_SLCAN_IDS = {(0x16D0, 0x117E), (0xAD50, 0x60C4)}


def list_slcan_ports() -> List[str]:
    """Serial ports that look like an slcan USB-CAN adapter, best match first."""
    ports: List[str] = []
    try:
        from serial.tools import list_ports
        infos = list(list_ports.comports())
        known = [p for p in infos if (p.vid, p.pid) in KNOWN_SLCAN_IDS
                 or "canable" in f"{p.description} {p.product} {p.manufacturer}".lower()]
        ports += [p.device for p in known]
    except Exception:
        pass
    if sys.platform == "darwin":
        for p in sorted(glob.glob("/dev/cu.usbmodem*")):
            if p not in ports:
                ports.append(p)
    # macOS lists both /dev/tty.* and /dev/cu.*; prefer cu.* (does not block on DCD)
    out = []
    for p in ports:
        if sys.platform == "darwin" and p.startswith("/dev/tty."):
            p = "/dev/cu." + p[len("/dev/tty."):]
        if p not in out:
            out.append(p)
    return out


def resolve_channel(channel: str) -> Tuple[str, str]:
    """hand_config `can:` value -> (python-can interface, channel). Non-Linux only."""
    ch = (channel or "").strip()
    if ch.lower().startswith("slcan:"):
        return "slcan", ch.split(":", 1)[1]
    if ch.startswith("/dev/") or ch.upper().startswith("COM"):
        return "slcan", ch
    ports = list_slcan_ports()
    if not ports:
        raise IOError("No USB-CAN adapter found (expected a CANable2 / slcan device at /dev/cu.usbmodem*). "
                      "Plug it in, or set `can:` in hand_config.yaml to the serial port.")
    return "slcan", ports[0]


def open_bus(channel: str, bitrate: int = 1000000):
    """Open the CAN bus on a non-Linux host. Returns (bus, description)."""
    import can
    iface, port = resolve_channel(channel)
    try:
        bus = can.Bus(interface=iface, channel=port, bitrate=bitrate)
    except Exception as e:
        msg = str(e)
        if "busy" in msg.lower():
            msg += " (the port is already open: is another copy of the GUI or a test script running?)"
        raise IOError(f"Could not open {iface} on {port}: {msg}") from e
    return bus, f"{iface}:{port}"
