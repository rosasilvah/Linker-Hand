# -*- coding: utf-8 -*-
"""Synthetic checks for eval_recorder: a hand with a known delay must be measured back.  Run: python3 -m unittest discover tests"""
import os, sys, tempfile, unittest
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import eval_recorder as er

NAMES = ["thumb_flex", "thumb_abd", "index", "middle", "ring", "pinky"]


def simulate(delay=0.07, rate=900.0, poll=0.02, steps=((0.3, 128), (1.3, 255), (2.3, 60), (3.3, 255)), T=4.2, moving=(2, 3), seed=0,
             log_cmd_time=True):
    """Pure-delay + rate-limited joints (like demo_api), sampled at `poll` with a random phase."""
    rng = np.random.default_rng(seed)
    dt = 0.001
    tt = np.arange(0, T, dt)
    cmd = np.full(len(tt), 255.0)
    for ts, v in steps:
        cmd[tt >= ts] = v
    pos = np.empty_like(cmd); p = 255.0
    for i, t in enumerate(tt):
        goal = cmd[max(0, i - int(round(delay / dt)))]
        step = rate * dt
        p = goal if abs(goal - p) <= step else p + np.sign(goal - p) * step
        pos[i] = p
    ts = np.arange(rng.uniform(0, poll), T, poll)
    samples = []
    for t in ts:
        i = int(t / dt)
        tg = [255] * 6; ac = [255] * 6
        for j in moving:
            tg[j] = int(cmd[i]); ac[j] = int(round(pos[i]))
        last_cmd = max([ts_ for ts_, _ in steps if ts_ <= t], default=None)
        samples.append({"t": float(t), "cmd_t": last_cmd if log_cmd_time else None, "source": "manual", "online": 1,
                        "target": tg, "actual": ac, "track": None, "sigma": None})
    return samples


class TestMetrics(unittest.TestCase):
    def test_onset_recovers_delay(self):
        for seed in range(5):
            m = er.compute_metrics(NAMES, simulate(seed=seed))
            sm = m["summary"]
            self.assertEqual(sm["exercised_joints"], 2)
            self.assertEqual(sm["onset_n"], 8)                       # 4 steps x 2 moving joints
            self.assertLessEqual(abs(sm["onset_ms_mean"] - 70), 2)   # the simulated hand starts moving 70 ms after each command
            self.assertFalse(m["joints"]["pinky"]["exercised"])

    def test_onset_without_command_times(self):
        for seed in range(5):
            m = er.compute_metrics(NAMES, simulate(seed=seed, log_cmd_time=False))
            self.assertLessEqual(abs(m["summary"]["onset_ms_mean"] - 70), 11)   # midpoint fallback: ±poll/2

    def test_lag_pure_delay(self):
        # with a very fast actuator the lag estimate equals the pure delay
        m = er.compute_metrics(NAMES, simulate(delay=0.12, rate=1e6))
        self.assertLess(abs(m["summary"]["lag_ms_median"] - 120), 6)

    def test_onset_skips_continuous_motion(self):
        # a staircase of 25-count steps every 50 ms: the joint never rests, so there is no step from rest to time
        steps = tuple((0.3 + 0.05 * i, 255 - 25 * (i + 1)) for i in range(9))
        m = er.compute_metrics(NAMES, simulate(steps=steps, T=1.5))
        # every step is either taken while moving or superseded before the joint reacts (70 ms > 50 ms)
        self.assertEqual(m["summary"]["onset_n"], 0)
        self.assertIsNotNone(m["summary"]["lag_ms_median"])          # the lag estimate still covers this case

    def test_onset_slow_joint(self):
        # at 150 counts/s the poll before the 3-count mark already shows motion; onset must still be the start of motion
        for seed in range(5):
            m = er.compute_metrics(NAMES, simulate(rate=150.0, seed=seed, T=6.0,
                                                   steps=((0.3, 128), (1.8, 255), (3.3, 60), (4.8, 255))))
            self.assertEqual(m["summary"]["onset_n"], 8)
            # a joint this slow spends ~13 ms inside the noise band before it counts as moving: within one sample
            self.assertLessEqual(abs(m["summary"]["onset_ms_mean"] - 70), 20)

    def test_gap_is_not_bridged(self):
        # the hand stops replying for 0.5 s right after a command: that step must be dropped, not timed across the gap
        s = [x for x in simulate(seed=1) if not (1.31 < x["t"] < 1.8)]
        m = er.compute_metrics(NAMES, s)
        ons = [o for j in m["joints"].values() for o in j["onset_ms"]]
        self.assertEqual(len(ons), 6)
        self.assertTrue(all(60 <= o <= 80 for o in ons), ons)

    def test_joint_that_never_moves_has_no_lag(self):
        s = simulate()
        for x in s:
            x["actual"][2] = 255                      # index commanded but stuck (e.g. speed reset to 0)
        m = er.compute_metrics(NAMES, s)
        self.assertIsNone(m["joints"]["index"]["lag_ms"])
        self.assertEqual(m["joints"]["index"]["onset_ms"], [])

    def test_motion_before_command_is_dropped(self):
        s = simulate(seed=2)
        k = next(i for i in range(1, len(s)) if s[i]["target"][2] != s[i - 1]["target"][2])
        for x in s[k:]:
            x["cmd_t"] = s[k]["t"] + 0.5              # bogus send time after the motion: would give a negative onset
        m = er.compute_metrics(NAMES, s)
        self.assertTrue(all(o >= 0 for j in m["joints"].values() for o in j["onset_ms"]))

    def test_recorder_skips_stale_positions_and_pads_tracking(self):
        rec = er.SessionRecorder(NAMES); rec.start()
        rec.set_tracking([10, 20, 30], 1.0)
        rec.add_state([255] * 6, [255] * 6, True, pos_time=rec.t0 + 0.02)
        rec.add_state([255] * 6, [255] * 6, True, pos_time=rec.t0 + 0.02)   # same position frame again: skipped
        rec.add_state([255] * 6, [254] * 6, True, pos_time=rec.t0 + 0.04)
        self.assertEqual(len(rec.samples), 2)
        self.assertAlmostEqual(rec.samples[0]["t"], 0.02, places=6)
        self.assertEqual(rec.samples[0]["track"], [10, 20, 30, 30, 30, 30])

    def test_rest_jitter_is_not_motion(self):
        # the real L6 reads ±2 counts off at rest; a 2-count wobble just after the command must not count as the start
        for seed in range(5):
            s = simulate(seed=seed)
            for x in s:
                if x["t"] > 0.30 and x["t"] < 0.37:
                    x["actual"][2] = 253                    # noise blip on index before the real motion at 0.37 s
            m = er.compute_metrics(NAMES, s)
            self.assertGreaterEqual(m["joints"]["index"]["onset_ms"][0], 60)

    def test_single_corrupt_frame_is_ignored(self):
        s = simulate()
        s[3]["actual"][3] = 0                         # seen on the real L6: one frame reports 0 for a resting finger
        m = er.compute_metrics(NAMES, s)
        self.assertEqual(m["corrupt_readings_removed"], 1)
        self.assertLess(m["joints"]["middle"]["max_abs_err"], 200)
        self.assertEqual(m["joints"]["middle"]["onset_ms"], m["joints"]["index"]["onset_ms"])

    def test_no_motion(self):
        s = simulate(moving=())
        m = er.compute_metrics(NAMES, s)
        self.assertEqual(m["summary"]["exercised_joints"], 0)
        self.assertIsNone(m["summary"]["onset_ms_mean"])
        self.assertIsNone(m["summary"]["lag_ms_median"])

    def test_too_few_samples(self):
        m = er.compute_metrics(NAMES, simulate()[:3])
        self.assertIn("note", m["summary"])

    def test_csv_roundtrip(self):
        rec = er.SessionRecorder(NAMES); rec.start()
        rec.samples = simulate()
        rec.samples[5]["track"] = [1, 2, 3, 4, 5, 6]; rec.samples[5]["sigma"] = 1.5
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "x.csv"); rec.save_csv(path)
            names, back = er.load_csv(path)
        self.assertEqual(names, NAMES)
        self.assertEqual(len(back), len(rec.samples))
        self.assertEqual(back[5]["track"], [1, 2, 3, 4, 5, 6]); self.assertEqual(back[5]["sigma"], 1.5)
        self.assertEqual(back[7]["target"], rec.samples[7]["target"])
        a = er.compute_metrics(NAMES, rec.samples); b = er.compute_metrics(names, back)
        self.assertEqual(a["summary"]["onset_ms_mean"], b["summary"]["onset_ms_mean"])

    def test_offline_samples_ignored(self):
        s = simulate()
        for x in s[:len(s) // 2]:
            x["online"] = 0
        m = er.compute_metrics(NAMES, s)
        self.assertEqual(m["samples"], len(s) - len(s) // 2)


if __name__ == "__main__":
    unittest.main()
