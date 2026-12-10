# -*- coding: utf-8 -*-
"""
Hardware-free demo stub: `python3 gui_control.py --demo`

Lets the console run fully on a computer with no hand and no USB-CAN adapter (teaching / screenshots / UI development).
The simulator models measured behavior of the real hand (see tools/linkerhand_step_test.py and the README "Hardware and protocol notes" section):

  - command -> motion start ~70 ms; motion rate increases with the speed limit and saturates at >=175 (~900 counts/s, full stroke ~0.28 s)
  - after power-up, speed / torque limits are unset (real hand resets them to 0) -> no position command moves anything until speed and torque are sent
    (the GUI sends them automatically on startup, so the UI can move right away; a custom script that forgets to send them will "not move", just like the real hand)
  - zero jitter while holding still; the real hand does not answer version / serial number / temperature / current / fault code queries -> here they are likewise None / -1 / 0
  - no tactile sensors -> pressure values are all 0

Public interface is the subset of LinkerHandApi / LinkerHandL6Can (after l6_patch) used by gui_control.HandApiManager:
  api.hand.get_all_status() / request_extras(), api.finger_move() / set_speed() / set_torque() / get_state() / close_can(), api.hand_id
"""
import threading
import time
from typing import Dict, List, Optional

JOINTS = 6
CMD_LATENCY_S = 0.07        # measured on the real hand: command -> motion start ~70 ms
SAT_SPEED = 175             # motion rate saturates once the speed limit is >=175
SAT_RATE = 900.0            # saturated rate ~900 counts/s
REPLY_LATENCY_MS = 1.2      # 0x09 request -> first reply frame


def _clamp(v) -> int:
    return max(0, min(255, int(round(float(v)))))


class DemoL6Hand:
    """Simulates LinkerHandL6Can after l6_patch (status snapshot format matches its get_all_status)."""

    def __init__(self, hand_type: str = "left"):
        self.hand_type = hand_type
        self.hand_id = 0x28 if hand_type == "left" else 0x27
        self._lock = threading.Lock()
        self.pos: List[float] = [255.0, 230.0, 255.0, 255.0, 255.0, 255.0]   # power-up pose: open
        self.target: List[float] = list(self.pos)
        self._pending: List[tuple] = []          # (t_cmd, target): simulates the 70 ms command latency
        self.speed_set: Optional[List[int]] = None     # unset after power-up -> no motion (as on the real hand)
        self.torque_set: Optional[List[int]] = None
        self.rx_count = 0                        # number of "reply frames" received
        self.tx_count = 0                        # number of "frames" sent
        self.last_rx_time = 0.0
        self.last_latency_ms = REPLY_LATENCY_MS
        self.last_frames: Dict[int, tuple] = {}
        self._t_last = time.time()
        self.obstacle: Dict[int, float] = {}     # demo only: joint -> position where a simulated object stops it closing

    # ---------------- Simulation ----------------
    def _step(self):
        now = time.time()
        # A command takes effect CMD_LATENCY_S after it was sent, which is usually between two calls:
        # integrate up to that instant with the old target, then switch, so motion starts exactly on time.
        while self._pending and now - self._pending[0][0] >= CMD_LATENCY_S:
            t_act = self._pending[0][0] + CMD_LATENCY_S
            self._advance(max(0.0, t_act - self._t_last))
            self._t_last = max(self._t_last, t_act)
            self.target = list(self._pending.pop(0)[1])
        self._advance(max(0.0, now - self._t_last))
        self._t_last = now

    def _advance(self, dt: float):
        for i in range(JOINTS):
            sp = self.speed_set[i] if self.speed_set and i < len(self.speed_set) else 0
            tq = self.torque_set[i] if self.torque_set and i < len(self.torque_set) else 0
            if sp <= 0 or tq <= 0:
                continue                         # speed or torque limit is 0 -> this joint does not move
            rate = SAT_RATE * min(1.0, sp / SAT_SPEED)
            goal = self.target[i]
            if i in self.obstacle and goal < self.pos[i]:
                goal = max(goal, min(self.pos[i], self.obstacle[i]))   # closing against the simulated object
            d = goal - self.pos[i]
            step = rate * dt
            self.pos[i] = goal if abs(d) <= step else self.pos[i] + (step if d > 0 else -step)

    def positions(self) -> List[int]:
        with self._lock:
            self._step()
            return [_clamp(p) for p in self.pos]

    def _echo7(self, vals: Optional[List[int]]) -> List[int]:
        """5+2 split-frame values echoed by the firmware (0 when unset)."""
        if not vals:
            return [0] * 7
        v = [int(x) for x in vals[:JOINTS]] + [0] * max(0, JOINTS - len(vals))
        return v + [v[-1]]

    # ---------------- Same interface as l6_patch ----------------
    def get_current_status(self):
        """0x09 request-all: the real hand replies with 0x01 (6 positions) + 0x02 (5) + 0x03 (2)."""
        with self._lock:
            self._step()
            now = time.time()
            pos = [_clamp(p) for p in self.pos]
            tq = self._echo7(self.torque_set)
            self.tx_count += 1
            self.rx_count += 3
            self.last_rx_time = now
            self.last_frames = {1: (now, pos), 2: (now, tq[:5]), 3: (now, tq[5:])}

    def get_all_status(self) -> Dict:
        self.get_current_status()
        with self._lock:
            return {
                "position": [_clamp(p) for p in self.pos],
                "torque": self._echo7(self.torque_set),
                "speed": self._echo7(self.speed_set),
                "speed_set": list(self.speed_set) if self.speed_set else None,
                "torque_set": list(self.torque_set) if self.torque_set else None,
                "normal_force": [0.0] * JOINTS,
                "tangential_force": [0.0] * JOINTS,
                "tangential_force_dir": [0.0] * JOINTS,
                "approach_inc": [0.0] * JOINTS,
                "temperature": [-1] * JOINTS,
                "fault": [0] * JOINTS,
                "current": [-1] * JOINTS,
                "version": None,
                "serial_number": [],
                "latency_ms": self.last_latency_ms,
                "rx_count": self.rx_count,
                "last_rx_time": self.last_rx_time,
                "last_frames": dict(self.last_frames),
            }

    def request_extras(self):
        """Version / serial number / temperature / current queries: the real hand does not answer; only count sent frames."""
        with self._lock:
            self.tx_count += 4

    def finger_move(self, pose: List[int]):
        if len(pose) != JOINTS:
            raise ValueError(f"pose must have {JOINTS} elements")
        with self._lock:
            self._step()
            self._pending.append((time.time(), [float(_clamp(v)) for v in pose]))
            self.tx_count += 1

    def set_speed(self, speed: List[int]):
        if len(speed) != JOINTS:
            raise ValueError("Speed list must have 6 elements.")
        with self._lock:
            self.speed_set = [_clamp(v) for v in speed]
            self.tx_count += 3                   # 6-value single frame + 5+2 split frames (same as l6_patch)

    def set_torque(self, torque: List[int]):
        if len(torque) != JOINTS:
            raise ValueError("Torque list must have 6 elements.")
        with self._lock:
            self.torque_set = [_clamp(v) for v in torque]
            self.tx_count += 3

    def bus_stats(self) -> Dict:
        """Replacement for /sys/class/net/can0/statistics."""
        with self._lock:
            return {"operstate": "demo", "rx_packets": self.rx_count, "tx_packets": self.tx_count,
                    "rx_errors": 0, "tx_errors": 0, "rx_dropped": 0, "tx_dropped": 0}

    def close(self):
        pass


class DemoApi:
    """Replacement for a subset of LinkerHand.linker_hand_api.LinkerHandApi."""

    def __init__(self, hand_joint: str = "L6", hand_type: str = "left", modbus: str = "None", can: str = "demo"):
        self.hand_joint = hand_joint
        self.hand_type = hand_type
        self.hand = DemoL6Hand(hand_type)
        self.hand_id = self.hand.hand_id

    def finger_move(self, pose):
        self.hand.finger_move(list(pose))

    def set_speed(self, speed):
        self.hand.set_speed(list(speed))

    def set_torque(self, torque):
        self.hand.set_torque(list(torque))

    def get_state(self):
        return self.hand.positions()

    def get_speed(self):
        return list(self.hand.speed_set) if self.hand.speed_set else [0] * JOINTS

    def get_torque(self):
        return list(self.hand.torque_set) if self.hand.torque_set else [0] * JOINTS

    def bus_stats(self):
        return self.hand.bus_stats()

    def close_can(self):
        self.hand.close()

    # no tactile sensors
    def get_thumb_matrix_touch(self): return []
    def get_index_matrix_touch(self): return []
    def get_middle_matrix_touch(self): return []
    def get_ring_matrix_touch(self): return []
    def get_little_matrix_touch(self): return []


if __name__ == "__main__":       # self-test: no motion without speed/torque; once set, one step, print motion-start / settle times
    api = DemoApi()
    api.finger_move([0] * 6)      # speed/torque unset -> no motion (target is remembered and executed once speed is set)
    time.sleep(0.2)
    assert api.get_state() == [255, 230, 255, 255, 255, 255], api.get_state()
    api = DemoApi()
    api.set_speed([230] * 6); api.set_torque([200] * 6)
    t0 = time.time(); api.finger_move([120] * 6)
    moved = settled = None
    while time.time() - t0 < 1.0:
        p = api.get_state()
        if moved is None and p[2] != 255:
            moved = time.time() - t0
        if settled is None and p[2] == 120:
            settled = time.time() - t0
            break
        time.sleep(0.005)
    print(f"first motion after {moved*1000:.0f} ms, settled after {settled*1000:.0f} ms (real hand: ≈70 ms / ≈225 ms)")
