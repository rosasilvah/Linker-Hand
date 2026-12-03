#!/usr/bin/env python3
"""Baud-rate scan: send a serial-number request at each baud rate and check whether the hand replies (CANable2 slcan firmware, no sudo needed)."""
import serial, sys, time

port = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0"
s = serial.Serial(port, 115200, timeout=0.02)


def w(c, wait=0.05):
    s.write((c + "\r").encode()); time.sleep(wait)


def listen(sec):
    end = time.time() + sec; buf = b""
    while time.time() < end:
        buf += s.read(1000)
    return buf


rates = [("S8", "1M"), ("S6", "500k"), ("S5", "250k"), ("S4", "125k"),
         ("S7", "800k"), ("S3", "100k"), ("S2", "50k")]
for code, name in rates:
    w("C"); w(code); w("O"); listen(0.2)
    rx = b""
    for req in ("t0FF1C0", "t0FF101", "t0271C0", "t0281C0", "t027101", "t028101"):
        s.write((req + "\r").encode()); rx += listen(0.3)
    print(f"{name:>5}: rx={rx[:300]!r}")

# CAN-FD attempt: nominal 1M, data 5M / 2M
for y, dn in (("Y5", "5M"), ("Y2", "2M")):
    w("C"); w("S8"); w(y); w("O"); listen(0.2)
    rx = b""
    for req in ("d0FF1C0", "b0FF1C0", "d0271C0", "d0281C0", "b0271C0", "b0281C0"):
        s.write((req + "\r").encode()); rx += listen(0.3)
    print(f"FD 1M/{dn}: rx={rx[:300]!r}")
w("C"); s.close()
