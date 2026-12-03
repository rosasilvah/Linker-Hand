#!/usr/bin/env python3
"""Step response test: measure the latency from sending a position command until the hand starts moving / reaches the target (SocketCAN can0, left hand 0x28)."""
import can, time, sys, statistics
bus = can.Bus("can0", interface="socketcan")
HID = 0x28
def send(ft, data=()):
    bus.send(can.Message(arbitration_id=HID, data=bytes([ft, *data]), is_extended_id=False))
def read_pos(timeout=0.05):
    send(0x09); t_end = time.time() + timeout
    while time.time() < t_end:
        m = bus.recv(timeout=0.01)
        if m and m.arbitration_id == HID and m.data[0] == 0x01 and len(m.data) >= 7:
            return list(m.data[1:7])
    return None
def set_speed(v):
    s7 = [v]*7
    for _ in range(2):
        send(0x05, s7[:5]); time.sleep(0.003); send(0x06, s7[5:]); time.sleep(0.003)
def set_torque(v):
    send(0x02, [v]*5); time.sleep(0.003); send(0x03, [v]*2); time.sleep(0.003)
def step(joint, a, b, speed):
    """From a to b; returns (first-motion latency ms, settle latency ms, samples)"""
    pose = [255, 220, 255, 255, 255, 255]; pose[joint] = a
    send(0x01, pose); time.sleep(1.0)
    p0 = read_pos() or pose
    pose[joint] = b
    t0 = time.time(); send(0x01, pose)
    t_move = None; t_settle = None; samples = []; base = None
    while time.time() - t0 < 2.5:
        time.sleep(0.02)                      # 50 Hz sampling to avoid a query storm slowing the hand
        p = read_pos()
        if p is None: continue
        t = (time.time() - t0) * 1000
        if base is None: base = p[joint]
        samples.append((round(t), p[joint]))
        if t_move is None and abs(p[joint] - base) >= 4: t_move = t
        if t_settle is None and abs(p[joint] - b) <= 5: t_settle = t; break
    return t_move, t_settle, samples
set_torque(200)
print(f"{'speed':>5} {'dir':>8} {'move ms':>8} {'settle ms':>8}  samples(ms:pos)")
for spd in (100, 175, 230, 255):
    set_speed(spd); time.sleep(0.2)
    for (a, b, name) in ((255, 120, "flex 255→120"), (120, 255, "ext 120→255")):
        tm, ts, s = step(2, a, b, spd)   # index finger
        print(f"{spd:>5} {name:>8} {str(round(tm)) if tm else '--':>8} {str(round(ts)) if ts else '>2500':>8}  {s[:10]}")
send(0x01, [255, 220, 255, 255, 255, 255]); set_speed(230)
bus.shutdown()
