# -*- coding: utf-8 -*-
"""Grasp-and-hold controller against a simple simulated hand (70 ms delay, rate-limited fingers, optional object)."""
import os, sys, unittest
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import grasp as G

NAMES = ["Thumb flex", "Thumb abduction", "Index", "Middle", "Ring", "Pinky"]


def run(obstacle=None, rate=600.0, slip_at=None, fingers=(0, 2, 3, 4, 5), dt=0.025, jitter=False, freeze=None):
    """Simulate a trial; obstacle = {joint: position the object stops that finger at}."""
    obstacle = obstacle or {}
    c = G.GraspController(6, list(fingers), thumb_abd_pos=100, names=NAMES)
    pos = [255.0] * 6
    cmds = []                                     # (time the command takes effect, pose)
    t = 0.0
    cmds.append((t + 0.07, c.start(t)))
    target = [255] * 6
    sent = []
    while t < 6.0:
        t += dt
        while cmds and cmds[0][0] <= t:
            target = cmds.pop(0)[1]
        for j in range(6):
            stop = obstacle.get(j, -1)
            if slip_at is not None and t > slip_at:
                stop = -1                         # the object slips out
            goal = max(target[j], stop) if target[j] < pos[j] else target[j]
            step = rate * dt
            pos[j] = goal if abs(goal - pos[j]) <= step else pos[j] + (step if goal > pos[j] else -step)
        actual = [int(round(p)) + (((int(t / dt)) % 3 - 1) if jitter else 0) for p in pos]
        if freeze and freeze[0] <= t < freeze[1]:
            actual = list(frozen)                 # the real L6 sometimes repeats a stale position while moving
        else:
            frozen = list(actual)
        new = c.update(t, actual)
        if new is not None:
            sent.append(new); cmds.append((t + 0.07, new))
        if c.state == "holding" and c.t_hold is not None and t - c.t_hold > 1.5:
            break
    return c, c.release(t), sent


class TestGrasp(unittest.TestCase):
    def test_holds_object_gently(self):
        obj = {0: 140, 2: 120, 3: 115, 4: 120, 5: 130}
        c, r, sent = run(obj)
        self.assertEqual(r["result"], "held")
        for j, p in obj.items():
            self.assertLessEqual(abs(r["contacts"][NAMES[j]]["pos"] - p), 2)
        last = sent[-1]
        self.assertEqual(last[2], 120 - G.SQUEEZE)        # held just past the contact point, not squeezed to 0
        self.assertEqual(last[1], 100)                     # thumb abduction stays at its preshape
        self.assertLess(r["detect_ms_max"], 600)
        self.assertEqual(r["slipped"], [])

    def test_empty_hand_is_no_object(self):
        _, r, _ = run({})
        self.assertEqual(r["result"], "no object")
        self.assertEqual(len(r["closed_fully"]), 5)

    def test_rest_jitter_is_not_contact(self):
        _, r, _ = run({}, jitter=True)
        self.assertEqual(r["result"], "no object")
        _, r2, _ = run({2: 120, 3: 120}, fingers=(2, 3), jitter=True)
        self.assertEqual(r2["result"], "held")

    def test_partial_and_slip(self):
        _, r, _ = run({2: 120, 3: 120})                 # only index and middle meet the object
        self.assertEqual(r["result"], "partial")
        _, r2, _ = run({2: 120, 3: 120}, fingers=(2, 3), slip_at=2.0)
        self.assertEqual(r2["result"], "held"); self.assertEqual(sorted(r2["slipped"]), ["Index", "Middle"])

    def test_reporting_freeze_is_not_contact(self):
        # seen on the real hand: positions repeat for ~75 ms mid-close; an empty hand must still be "no object"
        c, r, _ = run({}, freeze=(1.05, 1.125))
        self.assertEqual(r["result"], "no object")
        c2, r2, _ = run({}, freeze=(1.05, 1.25))   # a freeze longer than STILL_S triggers a contact that is then cancelled
        self.assertEqual(r2["result"], "no object"); self.assertGreaterEqual(r2["false_contacts_cancelled"], 1)

    def test_release_while_closing_is_aborted(self):
        c = G.GraspController(6, [2], names=NAMES); c.start(0.0)
        self.assertEqual(c.release(0.3)["result"], "aborted")


if __name__ == "__main__":
    unittest.main()
