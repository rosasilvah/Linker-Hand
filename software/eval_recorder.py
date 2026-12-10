# -*- coding: utf-8 -*-
"""
Session recorder + quantitative evaluation for the LinkerHand console (no Qt, so it can be tested and run offline).

What it measures, from samples of (time, commanded target, measured position, [tracked value, jitter σ]):

  - Following error  per joint: RMS and max |actual − target|, in counts (0–255) and as % of full stroke
                     (includes the transient after every step, so it grows with step size)
  - Response lag     per joint: the delay d (0–400 ms) that minimizes RMS(actual(t) − target(t − d));
                     works for continuous teleoperation, where there are no clean steps
  - Motion onset     per step from rest: time from a target change (≥ STEP_MIN counts) until the joint starts
                     moving toward it; the same quantity as the README's "command → motion start ≈ 70 ms".
                     Steps taken while the joint is still moving (continuous tracking) are skipped
  - Tracker σ        mean spread of the raw tracked values over the last ~30 frames, while tracking drives the hand;
                     it includes real hand motion, so it is a noise figure only if the hand is held still

Resolution: positions are only known at the polling instants (the console polls at 50 Hz while recording), so
the motion start is interpolated between the two polls around it; the command time is the exact send time logged
by the console (older recordings without it fall back to the poll-interval midpoint, ±10 ms).

Offline use:   python3 eval_recorder.py recordings/eval_20261210_153000.csv
"""
import csv
import json
import os
import sys
import time
from typing import Dict, List, Optional

import numpy as np

JOINTS_DEFAULT = 6
STEP_MIN = 20            # a target jump of at least this many counts counts as a "step"
ONSET_COUNTS = 4         # the joint has "started moving" once it is this many counts closer to the new target
NOISE_COUNTS = 2         # the real L6 reads up to ±2 counts off while holding still; smaller changes are not motion
MOVE_MIN_RANGE = 20      # joints whose target spans less than this are "not exercised" and skipped in lag/RMS
REST_S = 0.30            # onset is only measured for steps from rest: no earlier command within REST_S ...
REST_STILL = 1           # ... and the joint moved at most this many counts during the last REST_WIN_S
REST_WIN_S = 0.10
LATE_S = 0.20            # onsets above this are reported separately (the hand acted on the command late, e.g. after a resend)
SPIKE_COUNTS = 100       # a single reading this far from both neighbours (which agree) is a corrupt frame, not motion
GAP_S = 0.15             # samples further apart than this (hand stopped replying) split the data; nothing is interpolated across
STILL_RANGE = 5          # a joint whose measured position spans less than this never moved: no lag is reported
LAG_MAX_S = 0.40
LAG_GRID_S = 0.005
FULL_STROKE = 255.0


class SessionRecorder:
    """Accumulates samples; the GUI calls add_state() on every status poll and set_tracking() on every tracker result."""

    def __init__(self, joint_names: List[str]):
        self.joint_names = list(joint_names)
        self.n = len(joint_names)
        self.samples: List[Dict] = []
        self.t0: Optional[float] = None
        self.active = False
        self._track: Optional[List[int]] = None
        self._sigma: Optional[float] = None
        self._track_t = 0.0
        self._last_pos_time: Optional[float] = None

    def start(self):
        self.samples = []
        self.t0 = time.time()
        self._last_pos_time = None
        self.active = True

    def stop(self):
        self.active = False

    def set_tracking(self, values: List[int], sigma: Optional[float]):
        v = [int(x) for x in values[:self.n]]
        self._track = v + [v[-1] if v else 0] * (self.n - len(v))      # pad, so CSV columns never shift
        self._sigma = sigma
        self._track_t = time.time()

    def add_state(self, target: Optional[List[int]], actual: Optional[List[int]], online: bool, source: str = "manual",
                  cmd_time: Optional[float] = None, pos_time: Optional[float] = None, speed: Optional[int] = None):
        """cmd_time: wall-clock time the current target was sent (HandApiManager.last_publish_time); makes onset exact.
        pos_time: wall-clock time the position frame was received; used as the sample time (the status call returns
        ~15 ms after the reply on the real hand). A repeated pos_time means no new position arrived: the sample is skipped."""
        if not self.active or not target or not actual:
            return
        now = time.time()
        if pos_time:
            if self._last_pos_time is not None and pos_time <= self._last_pos_time:
                return                                   # stale: the hand did not send a new position since the last poll
            self._last_pos_time = pos_time
            now = pos_time
        fresh = self._track is not None and now - self._track_t < 0.5   # tracker result is recent enough to log
        self.samples.append({
            "t": now - self.t0,
            "cmd_t": None if not cmd_time else cmd_time - self.t0,
            "source": source,
            "online": int(bool(online)),
            "target": list(target[:self.n]),
            "actual": list(actual[:self.n]),
            "track": list(self._track) if fresh else None,
            "sigma": self._sigma if fresh else None,
            "speed": speed,
        })

    # ---------------- Export ----------------
    def save_csv(self, path: str):
        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        with open(path, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["t_s", "cmd_t_s", "source", "online", "speed"]
                       + [f"target_{j}" for j in self.joint_names]
                       + [f"actual_{j}" for j in self.joint_names]
                       + [f"tracked_{j}" for j in self.joint_names] + ["jitter_sigma"])
            for s in self.samples:
                tr = s["track"] if s["track"] is not None else [""] * self.n
                sg = "" if s["sigma"] is None else f"{s['sigma']:.2f}"
                ct = "" if s.get("cmd_t") is None else f"{s['cmd_t']:.4f}"
                sp = "" if s.get("speed") is None else s["speed"]
                w.writerow([f"{s['t']:.4f}", ct, s["source"], s["online"], sp] + s["target"] + s["actual"] + tr + [sg])


def load_csv(path: str):
    """Returns (joint_names, samples) in the same form SessionRecorder keeps them. Columns are found by name,
    so recordings from older versions (without cmd_t_s / speed) still load."""
    with open(path, newline="", encoding="utf-8") as f:
        rows = list(csv.reader(f))
    head, body = rows[0], rows[1:]
    col = {h: i for i, h in enumerate(head)}
    names = [h[len("target_"):] for h in head if h.startswith("target_")]
    num = lambda r, h, cast=float: None if h not in col or r[col[h]] == "" else cast(r[col[h]])
    samples = []
    for r in body:
        tr = [r[col["tracked_" + n]] for n in names] if "tracked_" + names[0] in col else [""]
        samples.append({
            "t": float(r[col["t_s"]]), "cmd_t": num(r, "cmd_t_s"), "source": r[col["source"]], "online": int(r[col["online"]]),
            "speed": num(r, "speed", lambda x: int(float(x))),
            "target": [int(float(r[col["target_" + n]])) for n in names],
            "actual": [int(float(r[col["actual_" + n]])) for n in names],
            "track": None if tr[0] == "" else [int(float(x)) for x in tr],
            "sigma": num(r, "jitter_sigma"),
        })
    return names, samples


# ---------------- Metrics ----------------
def _arrays(samples):
    t = np.array([s["t"] for s in samples], dtype=float)
    tg = np.array([s["target"] for s in samples], dtype=float)
    ac = np.array([s["actual"] for s in samples], dtype=float)
    return t, tg, ac


def command_times(t: np.ndarray, target: np.ndarray, cmd_t: Optional[np.ndarray]) -> np.ndarray:
    """When each sample's target value was actually sent. A target first seen at sample k was sent in (t[k-1], t[k]]:
    use the recorded send time if it falls in that interval, otherwise the interval midpoint (unbiased, ±poll/2)."""
    ct = t.copy()
    for k in range(1, len(t)):
        if target[k] == target[k - 1]:
            ct[k] = ct[k - 1]
        elif cmd_t is not None and not np.isnan(cmd_t[k]) and t[k - 1] < cmd_t[k] <= t[k] + 1e-6:
            ct[k] = cmd_t[k]
        else:
            ct[k] = 0.5 * (t[k - 1] + t[k])
    return ct


def estimate_lag(t: np.ndarray, target: np.ndarray, actual: np.ndarray, cmd_t: Optional[np.ndarray] = None) -> Optional[float]:
    """Delay (s) that best aligns actual with the delayed target, or None if the joint barely moved.
    The target is a step-wise command held between its send times; the actual is interpolated between polls."""
    if len(t) < 10 or np.ptp(target) < MOVE_MIN_RANGE or np.ptp(actual) < STILL_RANGE:
        return None                                   # command did not change, or the joint never moved
    grid = np.arange(t[0] + LAG_MAX_S, t[-1], LAG_GRID_S)
    # drop grid points inside a reply gap, or whose look-back window reaches into one
    for i in np.nonzero(np.diff(t) > GAP_S)[0]:
        grid = grid[(grid <= t[i]) | (grid >= t[i + 1] + LAG_MAX_S)]
    if len(grid) < 20:
        return None
    a = np.interp(grid, t, actual)
    ct = command_times(t, target, cmd_t)
    best, best_d = None, None
    for d in np.arange(0.0, LAG_MAX_S + 1e-9, LAG_GRID_S):
        idx = np.searchsorted(ct, grid - d, side="right") - 1         # which command was in force at grid - d
        e = float(np.sqrt(np.mean((a - target[np.clip(idx, 0, len(t) - 1)]) ** 2)))
        if best is None or e < best - 1e-9:
            best, best_d = e, float(d)
    return best_d


def _onset_after(t: np.ndarray, target: np.ndarray, actual: np.ndarray, ct: np.ndarray, k: int) -> Optional[float]:
    """Motion start (s after the command) for the target step that first shows at sample k, or None.

    Samples are ~25 ms apart, so the start of motion usually falls between two of them. It is found by extending the
    joint's motion back to zero progress, using the slope between the first two samples that show movement
    (the joints move at a nearly constant rate, see demo_api.py), kept inside the interval where motion
    began; without a usable slope the middle of that interval is used."""
    jump = target[k] - target[k - 1]
    start = actual[k - 1]
    sgn = 1.0 if jump > 0 else -1.0
    prog = sgn * (actual - start)
    m_det = None
    for m in range(k, len(t)):
        if target[m] != target[k] or t[m] - t[m - 1] > GAP_S:
            break                                     # superseded by a newer command, or the hand stopped replying
        if prog[m] >= ONSET_COUNTS:
            m_det = m
            break
    if m_det is None:
        return None
    m0 = m_det                                        # first sample of the motion: walk back while there is any progress
    while m0 > k and prog[m0 - 1] > NOISE_COUNTS:
        m0 -= 1
    # the joint started moving between these two samples (changes within the ±NOISE_COUNTS band before them are
    # read as noise: the real L6 jitters at rest, which matters more than very slow joints, see tests)
    lo, hi = t[m0 - 1], t[m0]
    t_on = None
    if (m0 + 1 < len(t) and target[m0 + 1] == target[k] and prog[m0 + 1] > prog[m0]
            and prog[m0 + 1] < abs(jump) - 1 and t[m0 + 1] - t[m0] <= GAP_S):
        rate = (prog[m0 + 1] - prog[m0]) / (t[m0 + 1] - t[m0])     # still mid-stroke: extend the motion back
        t_on = min(hi, max(lo, t[m0] - prog[m0] / rate))
    if t_on is None:
        t_on = 0.5 * (lo + hi)
    if t_on < ct[k]:
        return None                                   # moved before the command: not caused by it
    return t_on - ct[k]


def onset_latencies(t: np.ndarray, target: np.ndarray, actual: np.ndarray, cmd_t: Optional[np.ndarray] = None) -> List[float]:
    """Command → motion-start delay (s) for every target step of at least STEP_MIN counts, from rest."""
    out = []
    ct = command_times(t, target, cmd_t)
    last_change = -np.inf
    for k in range(1, len(t)):
        if target[k] == target[k - 1]:
            continue
        prev_change, last_change = last_change, ct[k]
        if abs(target[k] - target[k - 1]) < STEP_MIN:
            continue
        # only steps from rest: during continuous motion (e.g. hand tracking) the joint is already moving,
        # so "time until it moves" would measure nothing; the lag estimate covers that case
        if ct[k] - prev_change < REST_S:
            continue
        win = actual[(t >= t[k - 1] - REST_WIN_S) & (t <= t[k - 1])]
        if len(win) and np.ptp(win) > REST_STILL:
            continue
        o = _onset_after(t, target, actual, ct, k)
        if o is not None:
            out.append(o)
    return out


def remove_spikes(ac: np.ndarray) -> int:
    """Replace isolated corrupt readings in place (the real L6 occasionally reports e.g. 0 for one frame);
    returns how many were replaced. A joint cannot travel SPIKE_COUNTS and back within two samples."""
    n = 0
    for j in range(ac.shape[1]):
        a = ac[:, j]
        for i in range(1, len(a) - 1):
            if (abs(a[i] - a[i - 1]) > SPIKE_COUNTS and abs(a[i] - a[i + 1]) > SPIKE_COUNTS
                    and abs(a[i - 1] - a[i + 1]) < SPIKE_COUNTS / 4):
                a[i] = 0.5 * (a[i - 1] + a[i + 1]); n += 1
    return n


def compute_metrics(joint_names: List[str], samples: List[Dict]) -> Dict:
    samples = [s for s in samples if s["online"]]
    res = {"samples": len(samples), "joints": {}, "summary": {}}
    if len(samples) < 5:
        res["summary"]["note"] = "not enough samples (record for a few seconds while the hand moves)"
        return res
    t, tg, ac = _arrays(samples)
    res["corrupt_readings_removed"] = remove_spikes(ac)
    cmd_t = np.array([np.nan if s.get("cmd_t") is None else s["cmd_t"] for s in samples], dtype=float)
    dur = float(t[-1] - t[0])
    res["duration_s"] = round(dur, 2)
    res["sample_rate_hz"] = round((len(t) - 1) / dur, 1) if dur > 0 else None
    lags, rmss, onsets_all = [], [], []
    for j, name in enumerate(joint_names):
        err = ac[:, j] - tg[:, j]
        exercised = bool(np.ptp(tg[:, j]) >= MOVE_MIN_RANGE)
        lag = estimate_lag(t, tg[:, j], ac[:, j], cmd_t)
        ons = onset_latencies(t, tg[:, j], ac[:, j], cmd_t)
        rms = float(np.sqrt(np.mean(err ** 2)))
        res["joints"][name] = {
            "exercised": exercised,
            "rms_err": round(rms, 1),
            "rms_err_pct": round(100.0 * rms / FULL_STROKE, 1),
            "max_abs_err": int(np.max(np.abs(err))),
            "lag_ms": None if lag is None else round(1000 * lag),
            "onset_ms": [round(1000 * x) for x in ons],
        }
        if exercised:
            rmss.append(rms)
            if lag is not None:
                lags.append(lag)
            onsets_all += ons
    tracked = [s["sigma"] for s in samples if s.get("sigma") is not None and s["source"] == "tracking"]
    sm = res["summary"]
    sm["exercised_joints"] = len(rmss)
    sm["rms_err_mean"] = round(float(np.mean(rmss)), 1) if rmss else None
    sm["lag_ms_median"] = round(1000 * float(np.median(lags))) if lags else None
    sm["onset_ms_mean"] = round(1000 * float(np.mean(onsets_all))) if onsets_all else None
    sm["onset_ms_sd"] = round(1000 * float(np.std(onsets_all))) if len(onsets_all) > 1 else None
    sm["onset_n"] = len(onsets_all)
    sm["onset_ms_median"] = round(1000 * float(np.median(onsets_all))) if onsets_all else None
    sm["onset_late_n"] = sum(1 for x in onsets_all if x > LATE_S)
    sm["jitter_sigma_mean"] = round(float(np.mean(tracked)), 2) if tracked else None
    sm["poll_period_ms"] = round(1000 * float(np.median(np.diff(t)))) if len(t) > 1 else None
    sm["exact_command_times"] = bool(np.any(~np.isnan(cmd_t)))
    return res


SETTLE_COUNTS = 5        # a move is complete once the joint is within this many counts of its target (as tools/linkerhand_step_test.py)


def _mean_sd(xs: List[float]):
    if not xs:
        return None, None
    return round(float(np.mean(xs))), (round(float(np.std(xs, ddof=1))) if len(xs) > 1 else None)


def compute_finger_test(joint_names: List[str], samples: List[Dict]) -> Dict:
    """Single-finger moves: every target change that moves exactly one joint by ≥ STEP_MIN counts.

    For each move: motion onset, move time (command → within SETTLE_COUNTS of the target, interpolated between
    samples) and the largest movement of the other joints until the next command. Grouped by joint, direction
    (close = towards 0, open = towards 255) and speed setting, as mean ± SD (sample SD)."""
    samples = [s for s in samples if s["online"]]
    out = {"moves": [], "groups": {}}
    if len(samples) < 5:
        return out
    t, tg, ac = _arrays(samples)
    remove_spikes(ac)
    cmd_t = np.array([np.nan if s.get("cmd_t") is None else s["cmd_t"] for s in samples], dtype=float)
    cts = [command_times(t, tg[:, j], cmd_t) for j in range(tg.shape[1])]
    change = [k for k in range(1, len(t)) if np.any(tg[k] != tg[k - 1])]
    for n_c, k in enumerate(change):
        moved = [j for j in range(tg.shape[1]) if tg[k, j] != tg[k - 1, j]]
        if len(moved) != 1 or abs(tg[k, moved[0]] - tg[k - 1, moved[0]]) < STEP_MIN:
            continue
        j = moved[0]
        end = change[n_c + 1] if n_c + 1 < len(change) else len(t)
        ct = cts[j][k]
        onset = _onset_after(t, tg[:, j], ac[:, j], cts[j], k)
        move_t = None
        for m in range(k, end):
            if t[m] - t[m - 1] > GAP_S:
                break
            d1 = abs(ac[m, j] - tg[k, j])
            if d1 <= SETTLE_COUNTS:
                d0 = abs(ac[m - 1, j] - tg[k, j])
                frac = (d0 - SETTLE_COUNTS) / (d0 - d1) if d0 > d1 else 1.0
                move_t = max(0.0, t[m - 1] + min(1.0, max(0.0, frac)) * (t[m] - t[m - 1]) - ct)
                break
        others = [i for i in range(tg.shape[1]) if i != j]
        seg = ac[k - 1:end][:, others]
        others_max = int(np.max(np.abs(seg - seg[0]))) if len(seg) else 0
        speed = samples[k].get("speed")
        out["moves"].append({
            "joint": joint_names[j], "direction": "close" if tg[k, j] < tg[k - 1, j] else "open", "speed": speed,
            "from": int(tg[k - 1, j]), "to": int(tg[k, j]),
            "onset_ms": None if onset is None else round(1000 * onset),
            "move_ms": None if move_t is None else round(1000 * move_t),
            "others_max_counts": others_max,
            "trace": [[round(t[m] - ct, 4), int(ac[m, j])] for m in range(k - 1, end)],
        })
    out["groups"] = group_moves(out["moves"])
    return out


def group_moves(moves: List[Dict]) -> Dict:
    """Group single-finger moves by joint, direction and speed: mean ± SD of move time and onset."""
    groups: Dict[str, Dict] = {}
    for mv in moves:
        key = f"{mv['joint']}|{mv['direction']}|{mv['speed']}"
        g = groups.setdefault(key, {"joint": mv["joint"], "direction": mv["direction"], "speed": mv["speed"],
                                           "move_ms": [], "onset_ms": [], "others_max_counts": [], "not_reached": 0})
        if mv["move_ms"] is None:
            g["not_reached"] += 1
        else:
            g["move_ms"].append(mv["move_ms"])
        if mv["onset_ms"] is not None:
            g["onset_ms"].append(mv["onset_ms"])
        g["others_max_counts"].append(mv["others_max_counts"])
    for g in groups.values():
        g["n"] = len(g["move_ms"]) + g["not_reached"]
        g["move_ms_mean"], g["move_ms_sd"] = _mean_sd(g["move_ms"])
        g["onset_ms_mean"], g["onset_ms_sd"] = _mean_sd(g["onset_ms"])
        g["others_max"] = max(g["others_max_counts"]) if g["others_max_counts"] else None
    return groups


def summary_lines(m: Dict) -> List[str]:
    sm = m.get("summary", {})
    if "note" in sm:
        return [sm["note"]]
    f = lambda v, u="": "--" if v is None else f"{v}{u}"
    lines = [
        f"{m['samples']} samples over {m.get('duration_s')} s ({f(m.get('sample_rate_hz'), ' Hz')})"
        + (f", {m['corrupt_readings_removed']} corrupt reading(s) ignored" if m.get("corrupt_readings_removed") else ""),
        f"Motion onset (command → start): median {f(sm['onset_ms_median'], ' ms')}, mean {f(sm['onset_ms_mean'], ' ms')}"
        + (f" ± {sm['onset_ms_sd']} ms" if sm.get("onset_ms_sd") is not None else "")
        + f", n = {sm['onset_n']} steps, {sm['onset_late_n']} later than {round(1000 * LATE_S)} ms"
        + f" (sampled every {f(sm['poll_period_ms'], ' ms')})",
        f"Response lag (median over joints): {f(sm['lag_ms_median'], ' ms')}",
        f"Following error RMS, incl. transients (mean over {sm['exercised_joints']} moved joints): {f(sm['rms_err_mean'], ' counts')}",
    ]
    if sm.get("jitter_sigma_mean") is not None:
        lines.append(f"Tracker σ (spread of raw tracked values; hold the hand still for a pure noise figure): {sm['jitter_sigma_mean']} counts")
    return lines


def main(argv=None):
    argv = argv if argv is not None else sys.argv[1:]
    if not argv:
        print(__doc__); return 2
    names, samples = load_csv(argv[0])
    m = compute_metrics(names, samples)
    print("\n".join(summary_lines(m)))
    print(json.dumps(m["joints"], indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
