#!/usr/bin/env python3
"""Check whether any node on the CAN bus ACKs (CANable2 slcan firmware).
Replug the USB-CAN adapter once (clears the error register) before running.
Principle: the firmware TX queue holds 64 frames; send 100 frames at a steady rate, and if nobody ACKs the queue jams -> bit4 (16) is set in the error register.
"""
import serial, sys, time
port = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0"
s = serial.Serial(port, 115200, timeout=0.05)
def cmd(c, wait=0.15):
    s.reset_input_buffer(); s.write((c+"\r").encode()); time.sleep(wait); return s.read(300).decode(errors="replace").strip()
cmd("C"); cmd("S8"); cmd("O")
e0 = cmd("E"); print("E before:", e0)
if e0.endswith(": 0") is False:
    print("!! Error register is not 0; replug the USB-CAN adapter and run again"); 
rx = b""
for i in range(100):
    s.write(b"t0FF1C0\r"); time.sleep(0.02); rx += s.read(500)
e1 = cmd("E"); print("E after 100 spaced frames:", e1)
print("rx frames:", rx[:200])
val = int(e1.split(":")[-1].strip() or "0", 16) if ":" in e1 else -1
if val & 0x10:
    print("\n❌ No ACK: no live node on the bus -> check hand power / CAN-H,L / contacts / termination resistor")
elif val == 0:
    print("\n✅ ACK received: the hand is on the bus and the baud rate is correct; if there are still no reply frames, it is a model/protocol issue")
cmd("C"); s.close()
