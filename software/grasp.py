# -*- coding: utf-8 -*-
"""Grasp and hold (clinical feature: prosthetic grasp) — the control logic, without Qt so it can be unit-tested.

The L6 has no touch sensor, so contact is read from the position error (project slides): the selected fingers are
commanded fully closed; a finger that stops moving while still well short of its target has hit the object. That finger
is then re-targeted just a little past where it stopped (SQUEEZE counts), so it holds the object gently instead of
pressing with the full torque limit. A finger that reaches its closed end found nothing to hold.

Positions are L6 counts: 255 = open, 0 = fully bent. Joint order: thumb flex, thumb abduction, index, middle, ring, pinky.
"""
from typing import Dict, List, Optional

THUMB_ABD = 1
ERR_MIN = 20           # a stopped finger at least this far short of its target is "in contact"
STILL_COUNTS = 2       # ... "stopped" = moved at most this much over the last STILL_S (±2 is the rest jitter)
STILL_S = 0.15         # longer than the real L6's reporting freezes (it repeats a stale position for up to ~75 ms while moving)
MIN_MOVE_S = 0.15      # ignore the first 150 ms after the close command (the hand needs ~70 ms to start moving)
CLOSED_END = 12        # a finger at or below this has closed fully: no object in its way (thumb abduction stops at 9)
SQUEEZE = 4            # hold target = contact position − SQUEEZE: a light grip (kept below the GUI's stall threshold of 5)
LOST = 2               # a held finger within this many counts of its hold target meets no resistance: the object is gone
CONFIRM_S = 0.25       # a contact must survive this long (finger stays put after re-targeting) before the grasp counts as held
PRESHAPE_S = 0.8       # time allowed for the thumb to swing to its preshape before the fingers close
TIMEOUT_S = 4.0        # give up waiting for the fingers after this long
MAX_HOLD_S = 10.0      # never hold longer than this: then every finger is re-targeted to where it is (no more pushing)


class GraspController:
    def __init__(self, n_joints: int, fingers: List[int], thumb_abd_pos: int = 100, names: Optional[List[str]] = None):
        self.n = n_joints
        self.fingers = [j for j in fingers if j != THUMB_ABD]       # thumb abduction is preshaped, not closed
        self.thumb_abd_pos = int(thumb_abd_pos)
        self.names = names or [str(i) for i in range(n_joints)]
        self.state = "idle"
        self.reset_trial()

    def reset_trial(self):
        self.pose: List[int] = [255] * self.n
        self.hist: Dict[int, List] = {j: [] for j in self.fingers}     # (t, position) while closing
        self.false_contacts = 0
        self.t_last_contact = None
        self.contact: Dict[int, Dict] = {}
        self.reached: List[int] = []
        self.slipped: List[int] = []
        self.t_start = self.t_close = self.t_hold = None

    # ---------------- trial steps; each returns the new pose to send, or None ----------------
    def start(self, t: float) -> List[int]:
        self.reset_trial()
        self.state = "preshape"
        self.t_start = t
        self.pose = [255] * self.n
        self.pose[THUMB_ABD] = self.thumb_abd_pos
        return list(self.pose)

    def update(self, t: float, actual: List[int]) -> Optional[List[int]]:
        if self.state == "preshape":
            if t - self.t_start >= PRESHAPE_S:
                self.state = "closing"; self.t_close = t
                for j in self.fingers:
                    self.pose[j] = 0
                return list(self.pose)
            return None
        if self.state == "closing":
            changed = False
            for j in list(self.contact):
                # a "contact" that then moves on past its hold point was not touching anything (e.g. a reporting
                # freeze): cancel it and keep closing
                if int(actual[j]) <= self.pose[j] + LOST:
                    del self.contact[j]; self.hist[j] = []
                    self.pose[j] = 0; self.false_contacts += 1; changed = True
            for j in self.fingers:
                if j in self.contact or j in self.reached:
                    continue
                a = int(actual[j]); h = self.hist[j]; h.append((t, a))
                if a <= CLOSED_END:
                    self.reached.append(j)                    # closed fully: nothing to hold for this finger
                    continue
                if t - self.t_close < MIN_MOVE_S or t - h[0][0] < STILL_S:
                    continue
                recent = [p for (tt, p) in h if tt >= t - STILL_S]
                if a - self.pose[j] >= ERR_MIN and max(recent) - min(recent) <= STILL_COUNTS and h[0][1] - a > STILL_COUNTS:
                    # stopped well short of the target after having moved: the finger is against the object
                    self.contact[j] = {"pos": a, "t_ms": round(1000 * (t - self.t_close))}
                    self.pose[j] = max(0, a - SQUEEZE)
                    self.t_last_contact = t
                    changed = True
            confirmed = self.t_last_contact is None or t - self.t_last_contact >= CONFIRM_S
            if (len(self.contact) + len(self.reached) == len(self.fingers) and confirmed) or t - self.t_close >= TIMEOUT_S:
                self.state = "holding"; self.t_hold = t
                for j in self.fingers:                # a finger still unresolved (blocked before it moved, or timed out)
                    if j not in self.contact and j not in self.reached and int(actual[j]) > self.pose[j]:
                        self.pose[j] = int(actual[j]); changed = True     # stop pushing it: hold where it is
            return list(self.pose) if changed else None
        if self.state == "holding" and t - self.t_hold >= MAX_HOLD_S:
            relax = [int(a) for a in actual]
            relax[THUMB_ABD] = self.pose[THUMB_ABD]
            if relax != self.pose:
                self.pose = relax
                self.state = "relaxed"                # still "holding" for the operator, but nothing pushes any more
                return list(self.pose)
        if self.state == "holding":
            # while the object is there, a held finger stays blocked short of its hold target (error ≈ SQUEEZE);
            # if it reaches the hold target nothing is resisting any more: the object slipped out (or was squashed)
            for j in self.contact:
                if j not in self.slipped and int(actual[j]) <= self.pose[j] + LOST:
                    self.slipped.append(j)
            return None
        return None

    def release(self, t: float) -> Dict:
        """Open the hand and return the trial record."""
        was = self.state
        self.state = "idle"
        self.pose = [255] * self.n
        n_c = len(self.contact)
        if was in ("preshape", "closing"):
            result = "aborted"
        elif n_c == len(self.fingers):
            result = "held"
        elif n_c > 0:
            result = "partial"
        else:
            result = "no object"
        times = [c["t_ms"] for c in self.contact.values()]
        return {
            "result": result,
            "fingers": [self.names[j] for j in self.fingers],
            "contacts": {self.names[j]: c for j, c in self.contact.items()},
            "closed_fully": [self.names[j] for j in self.reached],
            "slipped": [self.names[j] for j in self.slipped],
            "detect_ms_max": max(times) if times else None,     # until the last finger found the object
            "detect_ms_mean": round(sum(times) / len(times)) if times else None,
            "hold_s": None if self.t_hold is None else round(t - self.t_hold, 2),
            "false_contacts_cancelled": self.false_contacts,
        }
