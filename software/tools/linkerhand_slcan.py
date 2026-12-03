#!/usr/bin/env python3
"""
Minimal LinkerHand driver (talks directly to the CANable2/RH02 slcan serial port; no sudo, no SocketCAN).

Measured protocol (2026-08-28, left hand ID 0x28, 1 Mbps classic CAN):
  - Position command: frame data [0x01, j1..j6], each 0..255, 255 = open, 0 = fully flexed
                order [thumb flex, thumb abduction, index, middle, ring, little]
  - Read all status: frame data [0x09] -> replies [0x01, 6×position], [0x02, 5×?], [0x03, 2×?]
  - Speed/torque writes (0x05/0x02) have no effect on this firmware, readback is always 0, the hand moves at default speed

Usage:
    from linkerhand_slcan import LinkerHandSlcan
    with LinkerHandSlcan() as hand:              # default /dev/ttyACM0, left hand 0x28
        print(hand.read_positions())
        hand.move([255, 199, 200, 255, 255, 255])  # index finger slightly flexed
    or from the command line:  python3 linkerhand_slcan.py            # print status
                               python3 linkerhand_slcan.py 255 199 200 255 255 255
"""
import sys
import time

import serial

OPEN = [255, 199, 255, 255, 255, 255]


class LinkerHandSlcan:
    def __init__(self, port="/dev/ttyACM0", hand_id=0x28, bitrate_code="S8"):
        self.hand_id = hand_id
        self.s = serial.Serial(port, 115200, timeout=0.01)
        self._cmd("C"); self._cmd(bitrate_code); self._cmd("O")
        self._drain(0.2)

    # ---- low level ----
    def _cmd(self, c, wait=0.05):
        self.s.write((c + "\r").encode()); time.sleep(wait)

    def _drain(self, sec):
        end = time.time() + sec; buf = b""
        while time.time() < end:
            buf += self.s.read(4096)
        return buf.decode(errors="replace")

    def _frames(self, txt):
        out = []
        for f in txt.split("\r"):
            if f[:1] == "t" and len(f) >= 5:
                cid = int(f[1:4], 16); dlc = int(f[4], 16); d = f[5:5 + 2 * dlc]
                if cid == self.hand_id and len(d) == 2 * dlc:
                    out.append([int(d[i:i + 2], 16) for i in range(0, len(d), 2)])
        return out

    def send(self, frame_type, data=()):
        payload = bytes([frame_type, *data])
        self.s.write(f"t{self.hand_id:03X}{len(payload):X}{payload.hex().upper()}\r".encode())

    def query(self, frame_type, data=(), wait=0.4):
        self.s.reset_input_buffer()
        self.send(frame_type, data)
        return self._frames(self._drain(wait))

    # ---- high level ----
    def read_all(self):
        """Return {frame_type: values}; 0x01 = 6 joint positions"""
        res = {}
        for fr in self.query(0x09, wait=0.5):
            res[fr[0]] = fr[1:]
        return res

    def read_positions(self):
        return self.read_all().get(0x01)

    def move(self, positions):
        """positions: 6 integers in 0..255"""
        if len(positions) != 6:
            raise ValueError("6 joint values required")
        positions = [max(0, min(255, int(v))) for v in positions]
        self.send(0x01, positions)

    def move_wait(self, positions, timeout=2.0, tol=6):
        self.move(positions)
        end = time.time() + timeout
        while time.time() < end:
            time.sleep(0.1)
            cur = self.read_positions()
            if cur and all(abs(a - b) <= tol for a, b in zip(cur, positions)):
                return cur
        return self.read_positions()

    def open_hand(self):
        return self.move_wait(OPEN)

    def close(self):
        try:
            self._cmd("C")
        finally:
            self.s.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


if __name__ == "__main__":
    with LinkerHandSlcan() as hand:
        if len(sys.argv) == 7:
            target = [int(v) for v in sys.argv[1:7]]
            print("target:", target, "-> reached:", hand.move_wait(target))
        else:
            st = hand.read_all()
            print("positions (0x01):", st.get(0x01))
            print("other frames:", {hex(k): v for k, v in st.items() if k != 0x01})
