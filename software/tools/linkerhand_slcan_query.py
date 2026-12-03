#!/usr/bin/env python3
"""Send the SDK read-only query frames to 0x28 (left) / 0x27 (right) and print all reply frames."""
import serial, sys, time
port = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0"
s = serial.Serial(port, 115200, timeout=0.02)
def w(c, wait=0.05): s.write((c+"\r").encode()); time.sleep(wait)
def listen(sec):
    end=time.time()+sec; buf=b""
    while time.time()<end: buf+=s.read(2000)
    return buf.decode(errors="replace")
def frames(txt):
    out=[]
    for f in txt.split("\r"):
        if f[:1]=="t" and len(f)>=5:
            cid=f[1:4]; dlc=int(f[4],16); out.append((cid, f[5:5+2*dlc]))
    return out
w("C"); w("S8"); w("O"); listen(0.3)
print("idle 2s:", frames(listen(2.0)))
QUERIES = ["C0","64","C2","01","33","35","36","B1","05","02","20"]
for cid in ("027","028","0FF"):
    for q in QUERIES:
        s.write(f"t{cid}1{q}\r".encode())
        rx=frames(listen(0.25))
        if rx: print(f"{cid}#{q} -> {rx}")
print("E:", end=""); w("E"); print(listen(0.3).strip())
w("C"); s.close()
