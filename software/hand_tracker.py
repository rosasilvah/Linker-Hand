# -*- coding: utf-8 -*-
"""
Human hand pose tracking -> LinkerHand L6 joint targets (0-255).

Pipeline: MJPEG/camera frame -> MediaPipe HandLandmarker (21 3D landmarks) -> finger flexion / thumb abduction features
      -> linear mapping to 0-255 using the calibrated range (255 = straight/open, 0 = fully flexed) -> exponential smoothing.

Joint order matches the SDK: [thumb flex, thumb abduction, index, middle, ring, pinky]
"""
import json
import math
import os
import time
from typing import Dict, List, Optional, Tuple

import numpy as np

try:
    import cv2
    HAS_CV = True
except Exception as _e:  # pragma: no cover
    HAS_CV = False
    _IMPORT_ERR = _e
try:
    import mediapipe  # noqa: F401
    HAS_MP = True
except Exception:
    HAS_MP = False
from backends import make_backend, HandDet

# MediaPipe 21-landmark indices
WRIST = 0
THUMB = (1, 2, 3, 4)          # CMC, MCP, IP, TIP
INDEX = (5, 6, 7, 8)          # MCP, PIP, DIP, TIP
MIDDLE = (9, 10, 11, 12)
RING = (13, 14, 15, 16)
PINKY = (17, 18, 19, 20)
CONNECTIONS = [(0, 1), (1, 2), (2, 3), (3, 4), (0, 5), (5, 6), (6, 7), (7, 8), (5, 9), (9, 10), (10, 11), (11, 12),
               (9, 13), (13, 14), (14, 15), (15, 16), (13, 17), (17, 18), (18, 19), (19, 20), (0, 17)]

JOINT_NAMES = ["thumb_flex", "thumb_abd", "index", "middle", "ring", "pinky"]
# All features are oriented so that larger = more open. Default calibration [lo=fist value -> 0, hi=open value -> 255]; override with the "Calibrate" buttons.
#   Four fingers: d(tip, wrist) / d(MCP, wrist)                  open~1.9  fist~0.9
#   Thumb flex: d(thumb tip, pinky MCP) / d(wrist, middle MCP)    open~1.1  fist~0.45
#   Thumb abduction: angle(wrist->thumb MCP, wrist->index MCP) deg  abducted~45  against palm~15
#   Thumb flex: d(thumb tip, CMC) / d(MCP, CMC)                   straight~2.3  flexed~1.3 (invariant to global rotation)
#   Thumb abduction (opposition): 1 - <thumb proximal direction, palm normal (toward palm)>  in palm plane (thumbs-up)~1.0  across palm (fist/OK)~0.2
DEFAULT_CALIB = {
    "thumb_flex": [1.30, 2.30],
    "thumb_abd": [0.25, 1.00],      # 3D backend; 2D backends default to [0.5, 1.6] (see DEFAULT_CALIB_2D)
    "index": [0.95, 1.90],
    "middle": [0.95, 1.95],
    "ring": [0.95, 1.90],
    "pinky": [0.95, 1.80],
}


DEFAULT_CALIB_2D_ABD = [0.5, 1.6]


def _angle(a: np.ndarray, b: np.ndarray, c: np.ndarray) -> float:
    """Angle ABC (degrees)."""
    v1, v2 = a - b, c - b
    n = np.linalg.norm(v1) * np.linalg.norm(v2)
    if n < 1e-9:
        return 0.0
    return math.degrees(math.acos(float(np.clip(np.dot(v1, v2) / n, -1.0, 1.0))))


def _d(a, b) -> float:
    return float(np.linalg.norm(a - b))


def finger_angles(pts: np.ndarray, handedness: str = "Right", pts2d: Optional[np.ndarray] = None) -> Dict[str, float]:
    """pts: (21,3) world coordinates; pts2d: (21,2) image coordinates (pixels). Returns per-channel feature values (larger = more open).
    Flexion uses 2D projected distance ratios (much more stable than 3D z); thumb opposition uses 3D."""
    q = pts2d if pts2d is not None else pts[:, :2]
    w = pts[WRIST] if pts is not None else None
    w2 = q[WRIST]
    out = {}
    for name, (mcp, pip, dip, tip) in (("index", INDEX), ("middle", MIDDLE), ("ring", RING), ("pinky", PINKY)):
        out[name] = _d(q[tip], w2) / max(_d(q[mcp], w2), 1e-6)
    cmc, mcp, ip, tip = THUMB
    # Thumb flex: distance from tip to CMC / metacarpal length (2D)
    out["thumb_flex"] = _d(q[tip], q[cmc]) / max(_d(q[mcp], q[cmc]), 1e-6)
    if pts is not None and pts.shape[1] >= 3 and handedness:
        # 3D: component of the thumb proximal direction along the palm normal (right hand: (index MCP - wrist) x (pinky MCP - wrist) points to the back of the hand, negate to point to the palm; reversed for left hand)
        n = np.cross(pts[INDEX[0]] - w, pts[PINKY[0]] - w)
        n = n / max(np.linalg.norm(n), 1e-9)
        if str(handedness).lower().startswith("r"):
            n = -n
        d = pts[tip] - pts[mcp]
        d = d / max(np.linalg.norm(d), 1e-9)
        out["thumb_abd"] = 1.0 - float(np.dot(d, n))
    else:
        # 2D proxy: distance from thumb tip to palm center (mean of the four finger MCPs) / palm width; raised (thumbs-up)~1.6, across palm~0.5
        palm_c = np.mean([q[INDEX[0]], q[MIDDLE[0]], q[RING[0]], q[PINKY[0]]], axis=0)
        out["thumb_abd"] = _d(q[tip], palm_c) / max(_d(q[INDEX[0]], q[PINKY[0]]), 1e-6)
    return out


class OneEuro:
    """One-Euro filter: strong smoothing when still, low latency during fast motion. Smaller min_cutoff = smoother; larger beta = more responsive."""

    def __init__(self, min_cutoff=1.0, beta=0.02, d_cutoff=1.0):
        self.min_cutoff, self.beta, self.d_cutoff = min_cutoff, beta, d_cutoff
        self.x_prev = None; self.dx_prev = 0.0; self.t_prev = None

    @staticmethod
    def _alpha(cutoff, dt):
        tau = 1.0 / (2 * math.pi * cutoff)
        return 1.0 / (1.0 + tau / max(dt, 1e-6))

    def reset(self):
        self.x_prev = None; self.dx_prev = 0.0; self.t_prev = None

    def __call__(self, x, t):
        if self.x_prev is None:
            self.x_prev, self.t_prev = x, t
            return x
        dt = max(t - self.t_prev, 1e-3)
        dx = (x - self.x_prev) / dt
        a_d = self._alpha(self.d_cutoff, dt)
        dx_hat = a_d * dx + (1 - a_d) * self.dx_prev
        cutoff = self.min_cutoff + self.beta * abs(dx_hat)
        a = self._alpha(cutoff, dt)
        x_hat = a * x + (1 - a) * self.x_prev
        self.x_prev, self.dx_prev, self.t_prev = x_hat, dx_hat, t
        return x_hat


class Calibration:
    def __init__(self, path: Optional[str] = None):
        self.path = path
        self.ranges: Dict[str, List[float]] = {k: list(v) for k, v in DEFAULT_CALIB.items()}
        if path and os.path.exists(path):
            try:
                with open(path, encoding="utf-8") as f:
                    d = json.load(f)
                for k in JOINT_NAMES:
                    if k in d and len(d[k]) == 2:
                        self.ranges[k] = [float(d[k][0]), float(d[k][1])]
            except Exception:
                pass

    def save(self):
        if self.path:
            with open(self.path, "w", encoding="utf-8") as f:
                json.dump(self.ranges, f, indent=2, ensure_ascii=False)

    def reset(self):
        self.ranges = {k: list(v) for k, v in DEFAULT_CALIB.items()}

    def set_open(self, feats: Dict[str, float]):
        """Record "open palm, thumb fully abducted": set hi = current value (->255) for all channels."""
        for k in JOINT_NAMES:
            if k in feats:
                self.ranges[k][1] = float(feats[k])

    def set_fist(self, feats: Dict[str, float]):
        """Record "fist, thumb against palm": set lo = current value (->0) for all channels."""
        for k in JOINT_NAMES:
            if k in feats:
                self.ranges[k][0] = float(feats[k])

    def to_values(self, feats: Dict[str, float]) -> List[float]:
        vals = []
        for k in JOINT_NAMES:
            lo, hi = self.ranges[k]
            f = feats.get(k, lo)
            r = 0.0 if abs(hi - lo) < 1e-9 else (f - lo) / (hi - lo)
            vals.append(255.0 * max(0.0, min(1.0, r)))
        return vals


class HandTracker:
    """Unified wrapper: backend.detect() -> features -> calibration mapping -> median + One-Euro filtering. process(frame_bgr) -> (annotated_bgr, result|None)"""

    def __init__(self, model_path: str, num_hands: int = 1, calib_path: Optional[str] = None, ema: float = 0.5,
                 backend: str = "mediapipe", cfg: Optional[dict] = None):
        if not HAS_CV:
            raise RuntimeError(f"opencv is missing: {_IMPORT_ERR}")
        cfg = dict(cfg or {}); cfg.setdefault("num_hands", num_hands)
        self.backend_name = backend
        self.backend = make_backend(backend, os.path.dirname(model_path), cfg)
        self.calib = Calibration(calib_path)
        if not self.backend.has_3d and calib_path and not os.path.exists(calib_path):
            self.calib.ranges["thumb_abd"] = list(DEFAULT_CALIB_2D_ABD)
        self.ema = ema                      # mapped to One-Euro min_cutoff
        self.filters = [OneEuro() for _ in JOINT_NAMES]
        self._hist: List[np.ndarray] = []   # median pre-filter window
        self._raw_hist: List[np.ndarray] = []   # jitter statistics
        self.median_n = 3
        self.last_angles: Dict[str, float] = {}
        self.fps = 0.0
        self._fps_t = time.time(); self._fps_n = 0
        self.infer_ms = 0.0

    def close(self):
        try:
            self.backend.close()
        except Exception:
            pass

    def process(self, frame_bgr: np.ndarray, want_hand: str = "any", mirror: bool = False):
        if mirror:
            frame_bgr = cv2.flip(frame_bgr, 1)
        t_inf = time.time()
        dets = self.backend.detect(frame_bgr)
        self.infer_ms = 0.8 * self.infer_ms + 0.2 * (time.time() - t_inf) * 1000

        self._fps_n += 1
        if time.time() - self._fps_t >= 1.0:
            self.fps = self._fps_n / (time.time() - self._fps_t); self._fps_t = time.time(); self._fps_n = 0

        chosen = -1
        for i, d in enumerate(dets):
            label = (d.handedness or "unknown").lower()
            if want_hand == "any" or label == want_hand or d.handedness is None:
                chosen = i; break
        for i, d in enumerate(dets):
            pts2d = [(int(x), int(y)) for x, y in d.kp2d]
            color = (0, 200, 90) if i == chosen else (150, 150, 150)
            for a, b in CONNECTIONS:
                cv2.line(frame_bgr, pts2d[a], pts2d[b], color, 2)
            for p in pts2d:
                cv2.circle(frame_bgr, p, 3, (255, 255, 255), -1)
            cv2.putText(frame_bgr, d.handedness or f"{d.score:.2f}", (pts2d[0][0] - 10, pts2d[0][1] + 25),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2)

        out = None
        if chosen >= 0:
            d = dets[chosen]
            angles = finger_angles(d.kp3d, d.handedness or "", d.kp2d)
            self.last_angles = angles
            raw = np.array(self.calib.to_values(angles), dtype=float)
            self._hist.append(raw)
            if len(self._hist) > self.median_n:
                self._hist.pop(0)
            med = np.median(np.stack(self._hist), axis=0)
            mc = 0.5 + 5.5 * max(0.0, min(1.0, self.ema))
            now = time.time()
            vals = []
            for i, f in enumerate(self.filters):
                f.min_cutoff = mc; f.beta = 0.05
                vals.append(int(round(f(float(med[i]), now))))
            self._raw_hist.append(raw)
            if len(self._raw_hist) > 30:
                self._raw_hist.pop(0)
            sigma = float(np.mean(np.std(np.stack(self._raw_hist), axis=0))) if len(self._raw_hist) >= 5 else 0.0
            out = {"values": vals, "raw": [int(v) for v in raw], "angles": angles, "sigma": sigma,
                   "handedness": d.handedness or "?", "fps": self.fps, "infer_ms": self.infer_ms,
                   "backend": self.backend_name}
        else:
            self._hist.clear(); self._raw_hist.clear()
            for f in self.filters:
                f.reset()
        cv2.putText(frame_bgr, f"{self.backend_name}  {self.fps:.0f} fps  {self.infer_ms:.0f} ms", (8, 22),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2)
        return frame_bgr, out
