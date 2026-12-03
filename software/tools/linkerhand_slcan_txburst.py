#!/usr/bin/env python3
"""Make the CANable2 transmit continuously for N seconds (re-opening each time to escape bus-off), to check with a multimeter whether the adapter transmitter works.
Usage: python3 linkerhand_slcan_txburst.py [seconds] [/dev/ttyACM0]
"""
import serial, sys, time
sec = float(sys.argv[1]) if len(sys.argv) > 1 else 60
port = sys.argv[2] if len(sys.argv) > 2 else "/dev/ttyACM0"
s = serial.Serial(port, 115200, timeout=0.01)
s.write(b"C\rS8\r"); time.sleep(0.1)
end = time.time() + sec; n = 0; rx = b""
while time.time() < end:
    s.write(b"C\rO\r" + b"t0FF1C0\r" * 3)   # re-init + 3 frames
    n += 3
    rx += s.read(200)
    time.sleep(0.005)
s.write(b"C\r"); s.close()
print(f"sent {n} frames in {sec:.0f}s, rx={rx[:200]!r}")
