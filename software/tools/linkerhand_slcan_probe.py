#!/usr/bin/env python3
"""LinkerHand presence probe (CANable2 slcan firmware, no sudo / can-utils needed).

Usage: python3 linkerhand_slcan_probe.py [/dev/ttyACM0]
  - Opens at 1 Mbps, sends 0x0FF#C0 (request serial number) and 0x0FF#01 (request left/right hand ID)
  - Reply frames -> print serial number / hand side; no reply -> print the CANable error register to help diagnose
Error register bits: 0=PERIPHINIT 1=USBTX_BUSY 2=CAN_TXFAIL(no ACK on bus/bus-off) 3=RXFIFO_OVF 4/5/6=FULLBUF
"""
import serial, sys, time

port = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0"
s = serial.Serial(port, 115200, timeout=0.05)

def cmd(c, wait=0.1):
    s.reset_input_buffer(); s.write((c + "\r").encode()); time.sleep(wait)
    return s.read(300).decode(errors="replace").strip()

def listen(sec):
    end = time.time() + sec; buf = b""
    while time.time() < end:
        buf += s.read(500)
    return buf.decode(errors="replace")

def frames(txt):
    out = []
    for f in txt.split("\r"):
        if f[:1] in ("t", "T") and len(f) >= 5:
            n = 3 if f[0] == "t" else 8
            cid, dlc = f[1:1+n], int(f[1+n], 16)
            data = f[2+n:2+n+2*dlc]
            out.append((cid, data))
    return out

cmd("C")
print("firmware:", cmd("V"))
cmd("S8"); cmd("O")           # 1 Mbps, open
print("error register (before send):", cmd("E"))

ok = False
for req, name in (("t0FF1C0", "serial request 0FF#C0"), ("t0FF101", "ID request 0FF#01")):
    s.write((req + "\r").encode())
    rx = frames(listen(1.0))
    print(f"{name} -> {len(rx)} frames")
    for cid, data in rx:
        asc = bytes.fromhex(data).decode("ascii", errors="replace") if data else ""
        print(f"   id=0x{cid} data={data} ascii={asc!r}")
    if rx:
        ok = True
        ids = {c for c, _ in rx}
        if "028" in ids: print("   => left hand online")
        if "027" in ids: print("   => right hand online")

print("error register (after send):", cmd("E"))
cmd("C"); s.close()

if ok:
    print("\n✅ Hand is online; wiring, power and baud rate are all correct.")
else:
    print("\n❌ No reply frames. If the error register has bit2 set (value 4/6/...) = no ACK on send, check in order:\n"
          "   1) Is the hand powered (24V, indicator LED)  2) Are CAN-H/CAN-L swapped (swap and retry)\n"
          "   3) Is the CAN cable on the small XT30 pins, not the large power pins  4) 120Ω termination resistor")
