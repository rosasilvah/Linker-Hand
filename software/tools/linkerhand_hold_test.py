#!/usr/bin/env python3
"""Static hold jitter test: σ / peak-to-peak of read-back positions, comparing a single command vs 20 Hz repeated commands, different speed limits and different torque limits."""
import can, time, statistics
bus = can.Bus("can0", interface="socketcan"); HID = 0x28
def send(ft, data=()): bus.send(can.Message(arbitration_id=HID, data=bytes([ft, *data]), is_extended_id=False))
def read_pos(timeout=0.05):
    send(0x09); t_end = time.time() + timeout
    while time.time() < t_end:
        m = bus.recv(timeout=0.01)
        if m and m.arbitration_id == HID and m.data[0] == 0x01 and len(m.data) >= 7: return list(m.data[1:7])
def set_speed(v):
    for _ in range(2): send(0x05, [v]*5); time.sleep(0.003); send(0x06, [v]*2); time.sleep(0.003)
def set_torque(v): send(0x02, [v]*5); time.sleep(0.003); send(0x03, [v]*2); time.sleep(0.003)
POSE = [200, 220, 160, 160, 160, 160]   # half-open pose (away from mechanical limits)
def hold(repeat_hz, secs=3.0):
    send(0x01, POSE); time.sleep(1.0)
    hist = []; t0 = time.time(); nxt = t0
    while time.time() - t0 < secs:
        if repeat_hz and time.time() >= nxt:
            send(0x01, POSE); nxt += 1.0 / repeat_hz
        p = read_pos()
        if p: hist.append(p)
        time.sleep(0.02)
    cols = list(zip(*hist))
    sig = [statistics.pstdev(c) for c in cols]; pp = [max(c) - min(c) for c in cols]
    return sig, pp, len(hist)
print(f"{'condition':<28} {'σ(per joint)':<40} {'peak-to-peak':<28} samples")
for spd in (100, 175, 230):
    for tq in (120, 200):
        set_speed(spd); set_torque(tq); time.sleep(0.1)
        for hz, name in ((0, "single cmd"), (20, "20Hz repeat")):
            sig, pp, n = hold(hz)
            print(f"spd{spd:>3} tq{tq:>3} {name:<10} {' '.join(f'{s:4.1f}' for s in sig):<40} {' '.join(f'{v:3d}' for v in pp):<28} {n}")
send(0x01, [255, 220, 255, 255, 255, 255]); set_speed(230); set_torque(200); bus.shutdown()
