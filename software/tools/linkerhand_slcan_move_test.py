#!/usr/bin/env python3
"""Conservative motion test (left hand 0x28): set speed/torque -> index finger 255->200->255, read back 0x09 after each step."""
import serial, time, sys
HAND = "028"
s = serial.Serial(sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0", 115200, timeout=0.02)
def w(c, wait=0.05): s.write((c+"\r").encode()); time.sleep(wait)
def listen(sec):
    end=time.time()+sec; buf=b""
    while time.time()<end: buf+=s.read(4000)
    return buf.decode(errors="replace")
def frames(txt):
    out=[]
    for f in txt.split("\r"):
        if f[:1]=="t" and len(f)>=5:
            dlc=int(f[4],16); d=f[5:5+2*dlc]; out.append([int(d[i:i+2],16) for i in range(0,len(d),2)])
    return out
def send(ft, data=()):
    payload=bytes([ft,*data]).hex().upper()
    s.write(f"t{HAND}{len(data)+1:X}{payload}\r".encode())
def req_all():
    send(0x09); return frames(listen(0.5))
w("C"); w("S8"); w("O"); listen(0.3)
print("initial 0x09:", req_all())
send(0x02,[120]*5); time.sleep(0.02); send(0x03,[120]*2); time.sleep(0.02)   # torque limit
send(0x05,[100]*5); time.sleep(0.02); send(0x06,[100]*2); time.sleep(0.05)   # speed
send(0x05); print("speed readback:", frames(listen(0.4)))
print("0x09 after setting:", req_all())
base=[255,199,255,253,255,253]
for target in ([255,199,200,253,255,253], base):
    send(0x01, target); time.sleep(1.2)
    print(f"sent 0x01 {target} -> 0x09:", req_all())
w("C"); s.close()
